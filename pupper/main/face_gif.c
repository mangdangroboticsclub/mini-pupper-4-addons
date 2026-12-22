/*
 * face_gif -- see face_gif.h.
 *
 * Panel numbers are the main firmware's (mpx/main/robot/board_config.h and
 * mpx/main/display/display_hw.c), MP4 ESP32 CORE board:
 *
 *   SPI3, MOSI 40, SCK 41, CS 9, DC 39, no MISO (3-wire, sio_mode)
 *   spi_mode 2, pclk 80 MHz (drop to 40 MHz if the picture tears)
 *   240x320 native, driven 320x240 landscape:
 *     swap_xy = true, mirror_x = true, mirror_y = false, invert_color = true
 *   RST is the board RESET net (no GPIO: software reset over SPI)
 *   backlight GPIO 42 through a P-channel FET: LOW = on, HIGH = off
 *
 * SPI3, not SPI2: SPI2 carries the four servo boards (driver_board.c).
 *
 * How a frame gets to the glass: gif_decode hands over one line of the
 * frame at a time; lines are converted to big-endian RGB565 into one of two
 * DMA band buffers (FACE_BAND_LINES lines each) and sent with
 * esp_lcd_panel_draw_bitmap() while the other band is being filled. Only
 * the rectangle each frame changes is sent, and the panel's own memory keeps
 * the rest, so there is no frame buffer at all. Transparent pixels are
 * skipped (they keep what is on the glass); disposal 2 clears the frame's
 * rectangle to the background before the next frame. Disposal 3 ("restore
 * previous") would need a frame buffer and is drawn as 2 -- rare in practice,
 * and the face GIF does not use it.
 */
#include "face_gif.h"
#include "gif_decode.h"
#include "face_font.h"
#include "face_font_m14.h"

#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"

static const char *TAG = "face";

/* 2026-12-10: the face in firmware-dev's style (mpx cap_display_face.c, "classic" eyes): two yellow rounded
 * rectangles on black that blink, and the network line under them in dim grey. 1 = these eyes, 0 = loop face.gif. */
#define FACE_EYES 1

/* ── panel wiring (mpx board_config.h) ── */
#define FACE_SPI_HOST        SPI3_HOST
#define FACE_PIN_MOSI        40
#define FACE_PIN_SCK         41
#define FACE_PIN_CS          9
#define FACE_PIN_DC          39
#define FACE_PIN_BL          42      /* P-FET: 0 = backlight on */

#define FACE_H_RES           320
#define FACE_V_RES           240
#define FACE_PCLK_HZ         (80 * 1000 * 1000)
#define FACE_SPI_MODE        2

/* Orientation. The panel as wired reads upside down on the assembled robot,
 * so -- like the main firmware's default (CONFIG_APP_DISPLAY_FLIP180_DEFAULT)
 * -- it is turned 180 degrees. Set to 0 if your face is upside down. */
#define FACE_FLIP180         1
#define FACE_BASE_MIRROR_X   true
#define FACE_BASE_MIRROR_Y   false
/* If the flipped picture sits a few pixels off (a black strip on one edge),
 * shift it back here -- the same knob as mpx's gap_x / gap_y. */
#define FACE_GAP_X           0
#define FACE_GAP_Y           0

#define FACE_BAND_LINES      4       /* 2 x 320 x 4 x 2 B = 5 KB DMA RAM: the web page
                                      * needs one big block of internal RAM, keep this small */
#define FACE_TASK_STACK      4096
#define FACE_TASK_PRIO       3       /* below console (5) and telemetry (4) */
#define FACE_TASK_CORE       0       /* gait owns core 1 */

/* main/face.gif, via EMBED_FILES in main/CMakeLists.txt */
extern const uint8_t face_gif_start_bin[] asm("_binary_face_gif_start");
extern const uint8_t face_gif_end_bin[]   asm("_binary_face_gif_end");

static esp_lcd_panel_io_handle_t s_io;
static esp_lcd_panel_handle_t    s_panel;
static SemaphoreHandle_t         s_done;     /* one give per finished colour transfer */
static TaskHandle_t              s_task;
static volatile bool             s_paused;
static volatile int              s_evil;     /* face_gif_set_evil(): 0 normal, 1 evil, 2 evil and upside down */
static volatile int              s_evil_was_flipped;   /* keep the fade-out on the side it was on */
static volatile int64_t          s_prog_t0;            /* mode 10: when the progress bar started (us) */
static volatile float            s_imu_a[3] = { 0.0f, 0.0f, -1.0f };   /* face_gif_imu(): accelerometer, g (x left, z down) */
static volatile float            s_imu_gz;                              /* face_gif_imu(): yaw rate, deg/s (z down) */

/* Two band buffers, ping-pong. A band is a run of whole lines that share
 * x and width, so it goes out as one draw_bitmap. */
typedef struct {
    uint16_t *buf[2];
    int       cur;                    /* buffer being filled */
    int       pending;                /* transfers queued, not yet acknowledged */
    int       x, y, w, n;             /* what buf[cur] holds: n lines of w at (x, y) */
    int       ox, oy;                 /* where the GIF canvas sits on the panel */
} band_t;

static band_t s_band;

/* ── one line of text along the bottom of the screen (the robot's IP), 2026-12-02 ──
 * Drawn by the face task after every frame that touches the strip (and when the text changes), so the GIF
 * never covers it. "label: value": the part after ": " is yellow. */
#define BAN_H   26
#define BAN_Y   (FACE_V_RES - BAN_H)
static char         s_text[48];
static char         s_text_save[48];      /* face_gif_set_evil(9/10): the real line, put back afterwards */
static volatile int s_text_over;
static volatile int s_text_seq;
static portMUX_TYPE s_text_mux = portMUX_INITIALIZER_UNLOCKED;

static bool on_color_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *edata, void *ctx)
{
    BaseType_t woken = pdFALSE;
    (void)io; (void)edata; (void)ctx;
    xSemaphoreGiveFromISR(s_done, &woken);
    return woken == pdTRUE;
}

/* Wait until at most `keep` transfers are still in flight. Transfers finish
 * in the order they were queued, so the oldest buffer is free first. */
static void band_wait(band_t *b, int keep)
{
    while (b->pending > keep) {
        if (xSemaphoreTake(s_done, pdMS_TO_TICKS(500)) != pdTRUE) {
            ESP_LOGW(TAG, "panel transfer timed out");
        }
        b->pending--;
    }
}

/* Send what buf[cur] holds and switch to the other buffer, waiting for its
 * previous transfer if it is still going out. */
static void band_flush(band_t *b)
{
    if (b->n == 0) {
        return;
    }
    const esp_err_t err = esp_lcd_panel_draw_bitmap(s_panel, b->x, b->y, b->x + b->w, b->y + b->n, b->buf[b->cur]);
    if (err == ESP_OK) {
        b->pending++;
    } else {
        ESP_LOGW(TAG, "draw_bitmap: %s", esp_err_to_name(err));
    }
    b->n = 0;
    b->cur ^= 1;
    band_wait(b, 1);
}

/* Room for one more line of width w at panel (x, y) in the current band;
 * flushes first if it does not continue the band. Returns where it goes. */
static uint16_t *band_line(band_t *b, int x, int y, int w)
{
    if (b->n > 0 && (x != b->x || w != b->w || y != b->y + b->n || b->n * w + w > FACE_H_RES * FACE_BAND_LINES)) {
        band_flush(b);
    }
    if (b->n == 0) {
        b->x = x;
        b->y = y;
        b->w = w;
    }
    return b->buf[b->cur] + (size_t)b->n++ * w;
}

/* Fill a panel rectangle with one colour (already in panel byte order). */
static void band_fill(band_t *b, int x, int y, int w, int h, uint16_t c)
{
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > FACE_H_RES) { w = FACE_H_RES - x; }
    if (y + h > FACE_V_RES) { h = FACE_V_RES - y; }
    if (w <= 0 || h <= 0) {
        return;
    }
    band_flush(b);
    for (int r = 0; r < h; r++) {
        uint16_t *dst = band_line(b, x, y + r, w);
        for (int i = 0; i < w; i++) {
            dst[i] = c;
        }
    }
    band_flush(b);
}

static void band_flush(band_t *b);
static uint16_t *band_line(band_t *b, int x, int y, int w);
static void band_wait(band_t *b, int keep);

static void banner_draw(band_t *b)
{
    char t[sizeof s_text];
    taskENTER_CRITICAL(&s_text_mux);
    memcpy(t, s_text, sizeof t);
    taskEXIT_CRITICAL(&s_text_mux);
    if (!t[0]) {
        return;
    }
    int n = 0, w = 0;                                       /* how many characters fit, and their width */
    while (t[n]) {
        const int c = (unsigned char)t[n];
        const int cw = (c >= FF_FIRST && c <= FF_LAST) ? ff_w[c - FF_FIRST] + 1 : 0;
        if (w + cw > FACE_H_RES - 4) {
            break;
        }
        w += cw;
        n++;
    }
    const char *colon = strstr(t, ": ");
    const int split = colon ? (int)(colon - t) + 1 : n;     /* characters before this are white, after yellow */
    const int x0 = (FACE_H_RES - w) / 2;
#if FACE_EYES
    const uint16_t bg = 0x0000, white = 0x4D6B, yellow = 0x4D6B;   /* firmware-dev: #6B6B6B, dim on purpose */
#else
    const uint16_t bg = 0x0000, white = 0xFFFF, yellow = 0xE0FF;   /* panel byte order (RGB565 big endian) */
#endif
    band_flush(b);
    for (int r = 0; r < BAN_H; r++) {
        uint16_t *dst = band_line(b, 0, BAN_Y + r, FACE_H_RES);
        for (int i = 0; i < FACE_H_RES; i++) {
            dst[i] = bg;
        }
        const int gy = r + 2 - (BAN_H - FF_H) / 2;           /* the font's ink starts 2 rows down */
        if (gy < 0 || gy >= FF_H) {
            continue;
        }
        int x = x0;
        for (int k = 0; k < n; k++) {
            const int c = (unsigned char)t[k];
            if (c < FF_FIRST || c > FF_LAST) {
                continue;
            }
            const uint16_t bits = ff_bits[c - FF_FIRST][gy], col = k < split ? white : yellow;
            for (int i = 0; i < 16; i++) {
                if ((bits & (0x8000u >> i)) && x + i >= 0 && x + i < FACE_H_RES) {
                    dst[x + i] = col;
                }
            }
            x += ff_w[c - FF_FIRST] + 1;
        }
    }
    band_flush(b);
    band_wait(b, 0);
}

/* The network line as firmware-dev draws it: LVGL's default font (Montserrat Medium 14, 4 bpp, anti-aliased),
 * #6B6B6B, centred, the label's bottom 6 px above the screen's (lv_obj_align(BOTTOM_MID, 0, -6), 16 px line). */
#define M14_TOP  (FACE_V_RES - 6 - M14_LINE_H)
static void banner_draw_m14(band_t *b)
{
    char t[sizeof s_text];
    taskENTER_CRITICAL(&s_text_mux);
    memcpy(t, s_text, sizeof t);
    taskEXIT_CRITICAL(&s_text_mux);
    uint16_t lut[16];                                       /* alpha 0..15 -> grey on black, panel byte order */
    for (int a = 0; a < 16; a++) {
        const int v = 0x6B * a / 15;
        const uint16_t c = (uint16_t)(((v >> 3) << 11) | ((v >> 2) << 5) | (v >> 3));
        lut[a] = (uint16_t)((c >> 8) | (c << 8));
    }
    int n = 0, w16 = 0;                                     /* characters that fit (96 % of the width), in 1/16 px */
    while (t[n]) {
        const int c = (unsigned char)t[n];
        const int adv = (c >= M14_FIRST && c <= M14_LAST) ? m14_dsc[c - M14_FIRST].adv : 0;
        if ((w16 + adv) / 16 > FACE_H_RES * 96 / 100) break;
        w16 += adv;
        n++;
    }
    const int x0 = (FACE_H_RES - (w16 + 8) / 16) / 2;
    band_flush(b);
    for (int y = BAN_Y; y < FACE_V_RES; y++) {
        uint16_t *dst = band_line(b, 0, y, FACE_H_RES);
        for (int i = 0; i < FACE_H_RES; i++) dst[i] = 0x0000;
        int pen16 = x0 * 16;
        for (int k = 0; k < n; k++) {
            const int c = (unsigned char)t[k];
            if (c < M14_FIRST || c > M14_LAST) continue;
            const int g = c - M14_FIRST;
            const int top = M14_TOP + (M14_LINE_H - M14_BASE) - m14_dsc[g].h - m14_dsc[g].oy;
            const int gy = y - top;
            if (gy >= 0 && gy < m14_dsc[g].h) {
                const int gx0 = (pen16 + 8) / 16 + m14_dsc[g].ox;
                for (int gx = 0; gx < m14_dsc[g].w; gx++) {
                    const int bit = (gy * m14_dsc[g].w + gx) * 4;
                    const uint8_t byte = m14_bits[m14_dsc[g].off + bit / 8];
                    const int a = (bit & 4) ? (byte & 0x0F) : (byte >> 4);
                    const int x = gx0 + gx;
                    if (a && x >= 0 && x < FACE_H_RES) dst[x] = lut[a];
                }
            }
            pen16 += m14_dsc[g].adv;
        }
    }
    band_flush(b);
    band_wait(b, 0);
}

/* gif_decode callback: one line of the current frame. */
static void on_gif_line(void *user, const gifd_line_t *ln)
{
    band_t *b = (band_t *)user;
    const int y = ln->y + b->oy;
    int x0 = ln->x + b->ox, sx = 0, w = ln->w;

    /* clip to the panel */
    if (y < 0 || y >= FACE_V_RES) {
        return;
    }
    if (x0 < 0) { sx = -x0; w += x0; x0 = 0; }
    if (x0 + w > FACE_H_RES) { w = FACE_H_RES - x0; }
    if (w <= 0) {
        return;
    }
    const uint8_t *idx = ln->idx + sx;
    const uint16_t *lut = ln->lut;

    if (ln->transparent < 0) {
        uint16_t *dst = band_line(b, x0, y, w);
        for (int i = 0; i < w; i++) {
            dst[i] = lut[idx[i]];
        }
        return;
    }
    /* Transparent pixels keep what is on the glass: send the opaque runs. */
    const uint8_t t = (uint8_t)ln->transparent;
    int i = 0;
    while (i < w) {
        while (i < w && idx[i] == t) {
            i++;
        }
        const int start = i;
        while (i < w && idx[i] != t) {
            i++;
        }
        if (i > start) {
            if (i - start == w) {
                uint16_t *dst = band_line(b, x0, y, w);
                for (int k = 0; k < w; k++) {
                    dst[k] = lut[idx[k]];
                }
            } else {
                band_flush(b);   /* a part-line run is its own band */
                uint16_t *dst = band_line(b, x0 + start, y, i - start);
                for (int k = start; k < i; k++) {
                    dst[k - start] = lut[idx[k]];
                }
                band_flush(b);
            }
        }
    }
}

static void face_task(void *arg)
{
    gifd_t *g = (gifd_t *)arg;
    band_t *b = &s_band;
    gifd_frame_t f = { 0 }, prev = { 0 };
    bool have_prev = false, lit = false;
    int empty = 0;
    const uint16_t bg = 0x0000;          /* black, the face's own background */

    int text_seq = -1;

    b->ox = (FACE_H_RES - g->canvas_w) / 2;
    b->oy = (FACE_V_RES - g->canvas_h) / 2;
    band_fill(b, 0, 0, FACE_H_RES, FACE_V_RES, bg);
    band_wait(b, 0);

    for (;;) {
        if (s_paused) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        const int64_t t0 = esp_timer_get_time();

        /* dispose of the frame on the glass before drawing the next one */
        if (have_prev && (prev.disposal == 2 || prev.disposal == 3)) {
            band_fill(b, prev.x + b->ox, prev.y + b->oy, prev.w, prev.h, bg);
        }

        const int r = gifd_next_frame(g, on_gif_line, b, &f);
        band_flush(b);
        band_wait(b, 0);
        if (r < 0) {
            ESP_LOGE(TAG, "face.gif is damaged (%d) -- face stopped", r);
            break;
        }
        if (r == 0) {                     /* end of the loop: start over */
            if (++empty > 1) {
                ESP_LOGE(TAG, "face.gif has no frames -- face stopped");
                break;
            }
            have_prev = false;
            continue;
        }
        empty = 0;
        prev = f;
        have_prev = true;

        /* the text strip: redraw when the frame drew over it, or the text changed */
        if (text_seq != s_text_seq || f.y + b->oy + f.h > BAN_Y) {
            text_seq = s_text_seq;
            banner_draw(b);
        }

        if (!lit) {                       /* first frame is up: light it */
            gpio_set_level(FACE_PIN_BL, 0);
            lit = true;
        }

        int delay_ms = f.delay_ms < 20 ? 100 : f.delay_ms;   /* as browsers do */
        const int spent_ms = (int)((esp_timer_get_time() - t0) / 1000);
        int wait_ms = delay_ms - spent_ms;
        TickType_t ticks = pdMS_TO_TICKS(wait_ms > 0 ? wait_ms : 0);
        vTaskDelay(ticks > 0 ? ticks : 1);   /* always yield at least a tick */
    }
    s_task = NULL;
    vTaskDelete(NULL);
}

#if FACE_EYES
/* ── the eyes (firmware-dev cap_display_face.c, measured from its reference GIF) ──
 *   eye 59 x 114 px, corner radius 8, centres 77 px either side of the middle, #FFE631 on black
 *   blink 0.11 s down + 0.11 s up (smoothstep), every 2.2-5.2 s, one in five a double; the eye widens 15 % as it
 *   closes and never goes below a 5 px line; a 1.5 % height "breath" on a 4 s cycle.
 * Drawn straight to the glass: each tick only the rows of an eye that changed are sent (old box + new box). */
#define EYE_W        59
#define EYE_H        114
#define EYE_R        8
#define EYE_DX       77
#define EYE_MIN_H    5
#define EYE_BLINK_S  0.11f
#define EYE_SQUASH   0.15f
#define EYE_TICK_MS  33
#define EYE_COL      0x26FF          /* #FFE631 -> RGB565 0xFF26, panel byte order */
#define EYE_CY       (FACE_V_RES / 2)   /* firmware-dev: 120 on 240 (the eye ends at 178, the text strip starts at 214) */

typedef struct { int x, y, w, h, r, cut, flags, col, shape; } eye_box_t;   /* all int: no padding for memcmp */
#define EYE_INNER_LEFT 1             /* flags: the eye's inner side (towards the middle) is its left edge */
#define EYE_CUT_BOTTOM 2             /*        the angry slant is on the bottom edge (robot upside down)  */

/* evil mode (face_gif_set_evil): the eyes squint into angry slants that dip towards the middle, fade from yellow
 * to red, stop blinking and twitch now and then. Upside down the panel is upside down too, so the slant moves to
 * the bottom edge: to someone watching, the eyes still dip towards the middle. */
#define EVIL_H       78              /* squinted eye height, px            */
#define EVIL_CUT     40              /* slant: inner corner this much lower */
#define EVIL_FADE_S  0.4f            /* yellow -> red and the squint, s     */
/* happy eyes (face_gif_set_evil(3)): ^ ^ arcs, yellow, bobbing 3 px at 2 Hz, no blinks */
#define HAPPY_W      84
#define HAPPY_H      48
#define HAPPY_T      26              /* stroke width (horizontal), px      */
/* nervous (4): smaller eyes that dart sideways and tremble, a light-blue sweat drop sliding down by the right eye */
#define NERV_W       48
#define NERV_H       84
#define DROP_W       22
#define DROP_H       34
#define DROP_COL     0x7C5D          /* #5DADE2 -> RGB565 0x5D7C, panel byte order */
/* determined (5): a yellow squint, the evil shape but smaller; shut (6): > <  squeezed shut */
#define DET_H        80
#define DET_CUT      16
#define SHUT_W       58
#define SHUT_H       56
#define SHUT_T       20
/* the glitch and reboot gag: 7 glitch (rows of the eyes jump sideways, colour flicker), 8 off (black),
 * 9 loading spinner, 10 progress bar 0 -> 100 % in PROG_S (and "system: rebooting..." on the bottom line) */
#define GL_PAD       18
#define SPIN_D       96
#define BAR_W        220
#define BAR_H        28
#define PROG_S       2.3f
/* 11 googly eyes: white eyeballs, black pupils that slosh with the real accelerometer (face_gif_imu): a damped
 * spring that gravity pulls down, which bounces off the rim; the two eyes have different springs, so they wobble
 * out of step. */
#define GOO_RE       50              /* eyeball radius, px (the right one is a bit smaller) */
#define GOO_RP       21              /* pupil radius */
#define GOO_F        2.2f            /* spring, Hz */
#define GOO_ZETA     0.12f           /* damping: a lot of wobble */
#define GOO_REST     0.35f           /* bounce off the rim */
#define GOO_DOWN     0.6f            /* at rest the pupils hang this far down (x the travel): free to swing */
#define GOO_SIDE     2.0f            /* sideways: the travel per g sideways */
#define GOO_TURN     150.0f          /* turning: at this yaw rate (deg/s) the pupils lag a whole travel behind */
/* 12 cobra: the Mini Pupper eyes (same shape, same blinks), a bit narrower, slowly shifting lime <-> teal, and they
 * lean with the body: sideways by the accelerometer (face_gif_imu), smoothed. */
#define COB_W        46
#define COB_LEAN     150.0f          /* px per g sideways */
#define COB_MAXDX    26
#define COB_HUE_S    4.0f            /* one colour cycle, s */
static int rgb_panel(float r, float g, float b)
{
    const unsigned v = ((unsigned)lroundf(r * 31.0f / 255.0f) << 11) | ((unsigned)lroundf(g * 63.0f / 255.0f) << 5) | (unsigned)lroundf(b * 31.0f / 255.0f);
    return (int)(((v & 0xFF) << 8) | (v >> 8));
}
static unsigned gl_hash(unsigned a) { a ^= a >> 16; a *= 0x7feb352du; a ^= a >> 15; a *= 0x846ca68bu; a ^= a >> 16; return a; }

static int eye_rgb(float k)          /* yellow #FFE631 -> red #FF1010, k 0..1, RGB565 in panel byte order */
{
    const float g = 230.0f + (16.0f - 230.0f) * k, bl = 49.0f + (16.0f - 49.0f) * k;
    const unsigned v = (31u << 11) | ((unsigned)lroundf(g * 63.0f / 255.0f) << 5) | (unsigned)lroundf(bl * 31.0f / 255.0f);
    return (int)(((v & 0xFF) << 8) | (v >> 8));
}

static float eye_frand(float a, float b) { return a + (b - a) * (float)(esp_random() % 10000) / 10000.0f; }
static float eye_smooth(float x) { x = x < 0 ? 0 : x > 1 ? 1 : x; return x * x * (3.0f - 2.0f * x); }

/* left/right inset of a rounded rectangle on row yy (0..h-1) */
static int eye_inset(const eye_box_t *e, int yy)
{
    float d = -1.0f;
    if (yy < e->r) d = (float)(e->r - yy) - 0.5f;
    else if (yy >= e->h - e->r) d = (float)(yy - (e->h - e->r)) + 0.5f;
    if (d <= 0.0f) return 0;
    const float rr = (float)e->r;
    return (int)lroundf(rr - sqrtf(fmaxf(rr * rr - d * d, 0.0f)));
}

/* redraw the union of the old and the new box of one eye, row by row */
static void eye_draw(band_t *b, const eye_box_t *o, const eye_box_t *n)
{
    int x0 = n->x, y0 = n->y, x1 = n->x + n->w, y1 = n->y + n->h;
    if (o->w > 0) {
        if (o->x < x0) x0 = o->x;
        if (o->y < y0) y0 = o->y;
        if (o->x + o->w > x1) x1 = o->x + o->w;
        if (o->y + o->h > y1) y1 = o->y + o->h;
    }
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > FACE_H_RES) x1 = FACE_H_RES;
    if (y1 > BAN_Y) y1 = BAN_Y;
    const int w = x1 - x0;
    if (w <= 0 || y1 <= y0) return;
    band_flush(b);
    for (int y = y0; y < y1; y++) {
        uint16_t *dst = band_line(b, x0, y, w);
        for (int i = 0; i < w; i++) dst[i] = 0x0000;
        const int yy = y - n->y;
        if (n->shape == 4 && yy >= 0 && yy < n->h) {     /* glitch: the eye, each 6-row slice shifted / recoloured */
            const unsigned hsh = gl_hash((unsigned)n->cut * 977u + (unsigned)(yy / 6));
            const int sh = (hsh % 10) < 4 ? (int)(hsh >> 8) % (2 * GL_PAD + 1) - GL_PAD : 0;
            const int c = (hsh >> 20) % 9 == 0 ? 0xFF07 : (hsh >> 20) % 9 == 1 ? 0x1FF8 : n->col;   /* cyan, magenta */
            eye_box_t e = *n; e.x += GL_PAD; e.w -= 2 * GL_PAD;
            const int in = eye_inset(&e, yy);
            int a = e.x + in + sh - x0, z = e.x + e.w - in + sh - x0;
            if (a < 0) a = 0;
            if (z > w) z = w;
            for (int i = a; i < z; i++) dst[i] = (uint16_t)c;
        } else if (n->shape == 5 && yy >= 0 && yy < n->h) {   /* loading spinner: 8 dots, the bright one goes round */
            static const float lv[8] = { 1.0f, 0.15f, 0.15f, 0.15f, 0.15f, 0.28f, 0.45f, 0.7f };
            const float cx = (float)n->x + 0.5f * (float)n->w, cy = 0.5f * (float)n->h, rr = 0.36f * (float)n->w, rd = 7.0f;
            for (int d = 0; d < 8; d++) {
                const float an = (float)d * 0.7853982f, dy = (float)yy + 0.5f - (cy - rr * cosf(an));
                if (fabsf(dy) >= rd) continue;
                const float half = sqrtf(rd * rd - dy * dy), dx = cx + rr * sinf(an);
                const float f = lv[(d - n->cut + 16) % 8];
                const unsigned v = ((unsigned)lroundf(31.0f * f) << 11) | ((unsigned)lroundf(57.0f * f) << 5) | (unsigned)lroundf(6.0f * f);
                const uint16_t col = (uint16_t)(((v & 0xFF) << 8) | (v >> 8));
                int a = (int)lroundf(dx - half) - x0, z = (int)lroundf(dx + half) - x0;
                if (a < 0) a = 0;
                if (z > w) z = w;
                for (int i = a; i < z; i++) dst[i] = col;
            }
        } else if (n->shape == 6 && yy >= 0 && yy < n->h) {   /* progress bar: a frame, filled n->cut % */
            const int bx = n->x - x0, fillw = (n->w - 12) * n->cut / 100;
            if (yy < 3 || yy >= n->h - 3) { for (int i = bx; i < bx + n->w && i < w; i++) if (i >= 0) dst[i] = (uint16_t)n->col; }
            else {
                for (int i = 0; i < 3; i++) { if (bx + i >= 0 && bx + i < w) dst[bx + i] = (uint16_t)n->col;
                                              if (bx + n->w - 1 - i >= 0 && bx + n->w - 1 - i < w) dst[bx + n->w - 1 - i] = (uint16_t)n->col; }
                if (yy >= 6 && yy < n->h - 6)
                    for (int i = bx + 6; i < bx + 6 + fillw && i < w; i++) if (i >= 0) dst[i] = (uint16_t)n->col;
            }
        } else if (n->shape == 7 && yy >= 0 && yy < n->h) {   /* googly: white eyeball, black pupil at (r, cut) */
            const float re = 0.5f * (float)n->w, rp = (float)n->w * ((float)GOO_RP / (2.0f * GOO_RE));
            const float dy = (float)yy + 0.5f - re, half = sqrtf(fmaxf(re * re - dy * dy, 0.0f)), c = (float)n->x + re;
            int a = (int)lroundf(c - half) - x0, z = (int)lroundf(c + half) - x0;
            if (a < 0) a = 0;
            if (z > w) z = w;
            for (int i = a; i < z; i++) dst[i] = (uint16_t)n->col;
            const float py = dy - (float)n->cut;
            if (fabsf(py) < rp) {
                const float ph = sqrtf(rp * rp - py * py), pc = c + (float)n->r;
                int pa = (int)lroundf(pc - ph) - x0, pz = (int)lroundf(pc + ph) - x0;
                if (pa < a) pa = a;
                if (pz > z) pz = z;
                for (int i = pa; i < pz; i++) dst[i] = 0x0000;
            }
        } else if (n->shape == 9 && yy >= 0 && yy < n->h) {   /* a filled ellipse: round eyes, the big O */
            const float rx = 0.5f * (float)n->w, ry = 0.5f * (float)n->h, dy = ((float)yy + 0.5f - ry) / ry;
            const float half = rx * sqrtf(fmaxf(1.0f - dy * dy, 0.0f)), c = (float)n->x + rx;
            int a = (int)lroundf(c - half) - x0, z = (int)lroundf(c + half) - x0;
            if (a < 0) a = 0;
            if (z > w) z = w;
            for (int i = a; i < z; i++) dst[i] = (uint16_t)n->col;
        } else if (n->shape == 10 && yy >= 0 && yy < n->h) {  /* the letter E: a spine and three bars (the middle one shorter) */
            const int t = n->h / 5;                             /* rows from cut down are not written yet: black */
            const int bar = yy < t || yy >= n->h - t, mid = yy >= (n->h - t) / 2 && yy < (n->h + t) / 2;
            const int len = yy >= n->cut ? 0 : bar ? n->w : mid ? n->w * 4 / 5 : t;
            int a = n->x - x0, z = n->x + len - x0;
            if (a < 0) a = 0;
            if (z > w) z = w;
            for (int i = a; i < z; i++) dst[i] = (uint16_t)n->col;
        } else if (n->shape == 8 && yy >= 0 && yy < n->h) {   /* heart: two round lobes on top of a V */
            const float R = 0.25f * (float)n->w, fy = (float)yy + 0.5f, c = (float)n->x + 0.5f * (float)n->w;
            float a1 = c, z1 = c, a2 = c, z2 = c;                      /* the left and the right lobe's span */
            const float dyl = fy - R;
            if (fabsf(dyl) < R) { const float hh = sqrtf(R * R - dyl * dyl); a1 = c - R - hh; z1 = c - R + hh; a2 = c + R - hh; z2 = c + R + hh; }
            if (fy >= R) {                                             /* below the lobes' centres: the V, joined */
                const float half = 2.0f * R * ((float)n->h - fy) / ((float)n->h - R);
                a1 = fminf(a1, c - half); z2 = fmaxf(z2, c + half); z1 = c; a2 = c;
            }
            for (int s = 0; s < 2; s++) {
                int a = (int)lroundf(s ? a2 : a1) - x0, z = (int)lroundf(s ? z2 : z1) - x0;
                if (a < 0) a = 0;
                if (z > w) z = w;
                for (int i = a; i < z; i++) dst[i] = (uint16_t)n->col;
            }
        } else if (n->shape == 2 && yy >= 0 && yy < n->h) {     /* sweat drop: a point on top, round at the bottom */
            const float rr = 0.5f * (float)n->w, tip = (float)n->h - rr, c = (float)n->x + rr;   /* cone down to the widest row */
            float half;
            if ((float)yy < tip) half = rr * ((float)yy + 0.5f) / tip;
            else { const float dy = (float)yy + 0.5f - ((float)n->h - rr); half = sqrtf(fmaxf(rr * rr - dy * dy, 0.0f)); }
            int a = (int)lroundf(c - half) - x0, z = (int)lroundf(c + half) - x0;
            if (a < 0) a = 0;
            if (z > w) z = w;
            for (int i = a; i < z; i++) dst[i] = (uint16_t)n->col;
        } else if (n->shape == 3 && yy >= 0 && yy < n->h) {   /* > or < : the point towards the middle */
            const float u = 1.0f - fabsf(2.0f * ((float)yy + 0.5f) / (float)n->h - 1.0f), t2 = 0.5f * (float)SHUT_T;
            const float c = (n->flags & EYE_INNER_LEFT) ? (float)(n->x + n->w) - t2 - u * ((float)n->w - 2.0f * t2)
                                                        : (float)n->x + t2 + u * ((float)n->w - 2.0f * t2);
            int a = (int)lroundf(c - t2) - x0, z = (int)lroundf(c + t2) - x0;
            if (a < 0) a = 0;
            if (z > w) z = w;
            for (int i = a; i < z; i++) dst[i] = (uint16_t)n->col;
        } else if (n->shape == 1 && yy >= 0 && yy < n->h) {     /* happy: a ^ with two straight arms */
            /* the box includes the stroke (HAPPY_T): the arms' outer tips stay inside it, so redrawing it clears them */
            const float d = 0.5f * (float)(n->w - HAPPY_T) * (float)yy / (float)n->h, c = (float)n->x + 0.5f * (float)n->w;
            const float t = 0.5f * (float)HAPPY_T;
            int a1 = (int)lroundf(c - d - t) - x0, z1 = (int)lroundf(c - d + t) - x0;
            int a2 = (int)lroundf(c + d - t) - x0, z2 = (int)lroundf(c + d + t) - x0;
            if (a1 < 0) a1 = 0;
            if (z2 > w) z2 = w;
            if (z1 >= a2) { z1 = z2; a2 = z2; }               /* near the tip the arms overlap: one span */
            for (int i = a1; i < z1 && i < w; i++) dst[i] = (uint16_t)n->col;
            for (int i = a2 < 0 ? 0 : a2; i < z2; i++) dst[i] = (uint16_t)n->col;
        } else if (yy >= 0 && yy < n->h) {
            const int in = eye_inset(n, yy);
            int a = n->x + in - x0, z = n->x + n->w - in - x0;
            if (n->cut > 0) {        /* angry slant: keep the part below (above, upside down) the line */
                const float f = (n->flags & EYE_CUT_BOTTOM ? (float)(n->h - 1 - yy) : (float)yy) / (float)n->cut;
                const int lim = (int)lroundf((float)n->w * (f < 1.0f ? f : 1.0f));
                if (n->flags & EYE_INNER_LEFT) { if (n->x + n->w - lim - x0 > a) a = n->x + n->w - lim - x0; }
                else if (n->x + lim - x0 < z) z = n->x + lim - x0;
            }
            if (a < 0) a = 0;
            if (z > w) z = w;
            for (int i = a; i < z; i++) dst[i] = (uint16_t)n->col;
        }
    }
    band_flush(b);
    band_wait(b, 0);
}

/* ── Maneki-neko face (2026-12-16): face_gif_set_evil(13) shows a black lucky cat on cream (maneki_img.h: the
 * head, red ears, gold happy eyes and whiskers, pink nose, red mouth, collar and bell) swaying gently; 14 = the beckon: it sways left - right in time
 * with the robot's body (one way per beckon, MNK_BECKON_S each, from when 14 is set - the Maneki-neko move), lifts
 * a little on every beckon and flicks its whiskers. The face is a run-length sprite redrawn at whole-pixel offsets. */
#include "maneki_img.h"
#define MNK_BECKON_S 1.15f   /* one beckon, s - the same as the move */
#define CHASE_DX     46.0f   /* chase (15): px the eyes dart to the side (+ = the robot's left; flip the sign if it looks the wrong way) */
#define DIZZY_S      0.8f    /* dizzy (16): s per orbit */
#define DIZZY_RX     14.0f   /* px */
#define DIZZY_RY     10.0f
/* the cartoon gags (2026-12-16): 17 love-struck (two pink hearts beating lub-dub, swaying), 18 shifty (half-lidded,
 * sliding left ... right), 19 shock (the eyes pop 1.3x bigger and tremble), 20 drowsy (the lids droop slowly),
 * 21 asleep (shut to a line), 22 looking down. */
#define HEART_R      27.0f   /* px, a lobe's radius: the heart is 4 R wide, HEART_HK R tall */
#define HEART_HK     3.5f
#define HEART_BEAT_S 0.9f    /* one lub-dub, s */
#define HEART_SWAY   8.0f    /* px */
#define HEART_SWAY_S 2.2f
#define HEART_COL    0x8FF9  /* #FF3278 -> RGB565 0xF98F, panel byte order */
#define SHIFTY_DX    38.0f   /* px each way */
#define SHIFTY_S     0.8f    /* s per look */
#define SHOCK_POP    1.3f    /* 19: the eyes pop this much bigger */
#define LOOK_DY      30.0f   /* 22: px down */
/* the LOVE move (2026-12-18): 23 round eyes, 24 one big O (the backflip), 25 dizzy round eyes, 26 the letter E */
#define ROUND_D      92      /* round eye, px across */
#define BIG_O_D      176     /* the O, px across (y 28..212 even at its widest wobble: clear of the text strip) */
#define BIG_O_WOB_S  0.8f    /* the O's slow, confused wobble (squash and stretch 5 %), s */
#define LET_W        124     /* the letter E, px */
#define LET_H        172
#define E_BAR_S      0.33f   /* the E is written top to bottom, one bar every E_BAR_S (the robot stomps on each) */
#define MNK_SWAY     16.0f   /* px left / right while it beckons */
#define MNK_BOB      5.0f    /* px up on each beckon */
#define MNK_IDLE     6.0f    /* px, the gentle sway in mode 13 */
#define MNK_IDLE_S   3.0f    /* s, its period */
#define MNK_PAD      8       /* rows repainted above and below the face (the bob) */
static void mnk_draw(band_t *b, int dx, int dy, int fr)
{
    static uint16_t row[FACE_H_RES];
    const uint8_t  *rle  = fr ? MNK_IMG_RLE1 : MNK_IMG_RLE0;
    const uint16_t *offs = fr ? MNK_IMG_ROW1 : MNK_IMG_ROW0;
    band_flush(b);
    const int ya = MNK_IMG_Y - MNK_PAD < 0 ? 0 : MNK_IMG_Y - MNK_PAD;
    const int yb = MNK_IMG_Y + MNK_IMG_H + MNK_PAD > BAN_Y ? BAN_Y : MNK_IMG_Y + MNK_IMG_H + MNK_PAD;
    for (int y = ya; y < yb; y++) {                 /* never into the text strip */
        uint16_t *dst = band_line(b, 0, y, FACE_H_RES);
        const int sr = y - (MNK_IMG_Y + dy);
        if (sr < 0 || sr >= MNK_IMG_H) { for (int x = 0; x < FACE_H_RES; x++) dst[x] = MNK_IMG_BG; continue; }
        const uint8_t *p = rle + offs[sr];
        for (int x = 0; x < FACE_H_RES; ) {
            int n = p[0] + 1;
            const uint16_t c = MNK_IMG_PAL[p[1]];
            p += 2;
            while (n-- > 0 && x < FACE_H_RES) row[x++] = c;
        }
        for (int x = 0; x < FACE_H_RES; x++) {
            const int sx = x - dx;
            dst[x] = (sx >= 0 && sx < FACE_H_RES) ? row[sx] : MNK_IMG_BG;   /* what the sway uncovers */
        }
    }
    band_flush(b);
}

static void eyes_task(void *arg)
{
    (void)arg;
    band_t *b = &s_band;
    eye_box_t drawn[3] = { { 0 } }, now[3];
    bool lit = false;
    int text_seq = -1;
    float t = 0.0f, next_blink = eye_frand(1.0f, 3.0f), blink_t = -1.0f, double_at = 0.0f;
    bool dbl = false;
    float ev = 0.0f, twitch_at = 1.0f, twitch_end = 0.0f;   /* evil: 0..1 fade, the next twitch */
    int twitch_dx = 0;
    float dart_at = 0.0f;                                     /* nervous: when the eyes dart next */
    float goo_p[2][2] = { { 0.0f, 0.0f }, { 0.0f, 0.0f } }, goo_v[2][2] = { { 0.0f, 0.0f }, { 0.0f, 0.0f } };
    float cob_x = 0.0f;                                       /* cobra: the eyes' sideways lean, px */
    float ch_x[2] = { 0.0f, 0.0f }, ch_y[2] = { 0.0f, 0.0f }; /* chase (15) / dizzy (16): the eyes' offset, px */
    float lid = 0.0f;                                         /* shifty (18) / drowsy (20) / asleep (21): the lids, 0..1 down */
    float pop = 1.0f;                                         /* shock (19): the eyes' size, x normal */
    float osz = 1.0f; int osz_mode = -1;                      /* the O (24) / the E (26): size while it pops in */
    float e_t0 = 0.0f;                                        /* the E (26): when it started */
    int prev_mode = -1;                                       /* the O (24) -> round eyes (23): it splits */
    int dart_x = 0;
    int mnk_on = 0, mnk_beck = 0, mnk_last = -1;                 /* Maneki-neko face (modes 13, 14) */
    int64_t mnk_t0 = 0;
    float mnk_dx = 0.0f, mnk_dy = 0.0f;

    band_fill(b, 0, 0, FACE_H_RES, FACE_V_RES, 0x0000);
    band_wait(b, 0);
    for (;;) {
        if (s_paused) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        const int64_t t0 = esp_timer_get_time();
        const float dt = EYE_TICK_MS / 1000.0f;
        t += dt;

        /* blinks: a fresh random gap every time, one in five a double */
        float open = 1.0f;
        if (t > next_blink) {
            if (blink_t < 0.0f) { blink_t = 0.0f; dbl = (esp_random() % 100) < 20; }
            next_blink = t + eye_frand(2.2f, 5.2f);
        }
        if (double_at > 0.0f && t > double_at) { double_at = 0.0f; if (blink_t < 0.0f) blink_t = 0.0f; dbl = false; }
        if (blink_t >= 0.0f) {
            const float ph = (blink_t += dt) / EYE_BLINK_S;
            if (ph < 1.0f) open = 1.0f - eye_smooth(ph);
            else if (ph < 2.0f) open = eye_smooth(ph - 1.0f);
            else { blink_t = -1.0f; if (dbl) { dbl = false; double_at = t + 0.12f; } }
        }
        const int mode = s_evil;
        if (mode == 13 || mode == 14) {               /* the Maneki-neko face; in 14 it sways with the beckon */
            const int64_t now_us = esp_timer_get_time();
            if (!mnk_on) {
                band_fill(b, 0, 0, FACE_H_RES, BAN_Y, MNK_IMG_BG);
                mnk_on = 1; mnk_beck = 0; mnk_last = -1; mnk_dx = 0.0f; mnk_dy = 0.0f;
                for (int i = 0; i < 3; i++) drawn[i] = (eye_box_t){ 0 };   /* the eyes start from nothing after it */
            }
            float tx, ty = 0.0f, c = 0.0f;
            if (mode == 14) {
                if (!mnk_beck) { mnk_beck = 1; mnk_t0 = now_us; }
                const float ts = (float)(now_us - mnk_t0) / 1e6f;
                c  = 0.5f - 0.5f * cosf(6.2831853f * ts / MNK_BECKON_S);   /* 0 -> 1 -> 0 per beckon, as the paw */
                tx = MNK_SWAY * sinf(3.14159265f * ts / MNK_BECKON_S);     /* one way per beckon, as the body */
                ty = -MNK_BOB * c;
            } else {
                mnk_beck = 0;
                tx = MNK_IDLE * sinf(6.2831853f * (float)(now_us % 60000000) / 1e6f / MNK_IDLE_S);
            }
            mnk_dx += (tx - mnk_dx) * 0.35f;              /* smoothed: no jump when the mode changes */
            mnk_dy += (ty - mnk_dy) * 0.35f;
            const int ix = (int)lroundf(mnk_dx), iy = (int)lroundf(mnk_dy), fr = c > 0.6f;
            const int key = ((ix + 128) & 0xFF) | (((iy + 128) & 0xFF) << 8) | (fr << 16);
            if (key != mnk_last) { mnk_draw(b, ix, iy, fr); mnk_last = key; }
            if (text_seq != s_text_seq) { text_seq = s_text_seq; banner_draw_m14(b); }
            if (!lit) { gpio_set_level(FACE_PIN_BL, 0); lit = true; }
            vTaskDelay(pdMS_TO_TICKS(EYE_TICK_MS));
            continue;
        } else if (mnk_on) {                          /* back to the eyes: clear the picture */
            band_fill(b, 0, 0, FACE_H_RES, BAN_Y, 0x0000);
            mnk_on = 0;
        }
        const int happy = mode == 3, nervous = mode == 4, deter = mode == 5 || mode == 15, shut = mode == 6;   /* chase squints too */
        const int glitch = mode == 7, dark = mode == 8, spin = mode == 9, prog = mode == 10, goo = mode == 11;
        const int cobra = mode == 12;
        if (cobra) {
            float tx = -s_imu_a[0] * COB_LEAN;
            tx = tx > COB_MAXDX ? COB_MAXDX : tx < -COB_MAXDX ? -COB_MAXDX : tx;
            cob_x += (tx - cob_x) * 0.25f;             /* smooth, a little behind the body */
        } else cob_x = 0.0f;
        if (goo) {                                     /* the pupils' physics, 4 substeps per tick */
            const float ax = s_imu_a[0], az = s_imu_a[2], gz = s_imu_gz;
            for (int e = 0; e < 2; e++) {
                const float f = GOO_F * (e ? 1.25f : 1.0f), kk = 39.478f * f * f, cc = 2.0f * GOO_ZETA * 6.2832f * f;
                const float R = (float)(e ? GOO_RE - 4 : GOO_RE) - (float)GOO_RP - 3.0f;
                for (int sub = 0; sub < 4; sub++) {
                    const float h = dt / 4.0f;
                    /* gravity / tilt and sideways shoves (-a: the pupil is a weight), and the lag when it turns */
                    goo_v[e][0] += h * (kk * R * (GOO_SIDE * (-ax) + gz / GOO_TURN) - kk * goo_p[e][0] - cc * goo_v[e][0]);
                    goo_v[e][1] += h * (kk * R * GOO_DOWN * (-az) - kk * goo_p[e][1] - cc * goo_v[e][1]);
                    goo_p[e][0] += h * goo_v[e][0]; goo_p[e][1] += h * goo_v[e][1];
                    const float d = sqrtf(goo_p[e][0] * goo_p[e][0] + goo_p[e][1] * goo_p[e][1]);
                    if (d > R) {                       /* the rim: back inside, bounce the outward speed */
                        const float nx = goo_p[e][0] / d, ny = goo_p[e][1] / d, vn = goo_v[e][0] * nx + goo_v[e][1] * ny;
                        goo_p[e][0] = nx * R; goo_p[e][1] = ny * R;
                        if (vn > 0.0f) { goo_v[e][0] -= (1.0f + GOO_REST) * vn * nx; goo_v[e][1] -= (1.0f + GOO_REST) * vn * ny; }
                    }
                }
            }
        }
        const int evil = (mode == 1 || mode == 2) ? mode : 0;
        ev += ((evil || deter) ? dt : -dt) / EVIL_FADE_S;
        ev = ev < 0.0f ? 0.0f : ev > 1.0f ? 1.0f : ev;
        const float k = eye_smooth(ev);
        if (k > 0.0f || happy || shut || (mode >= 7 && mode != 23)) { open = 1.0f; blink_t = -1.0f; next_blink = t + 1.0f; }   /* a stare (the round eyes blink) */
        if (k > 0.0f && evil && t > twitch_at) {      /* evil: a sideways twitch every 0.6-2 s */
            twitch_dx = (esp_random() % 2 ? 5 : -5); twitch_end = t + 0.07f; twitch_at = t + eye_frand(0.6f, 2.0f);
        }
        const int dx = (evil && k > 0.5f && t < twitch_end) ? twitch_dx : 0;
        if (nervous && t > dart_at) { dart_x = ((int)(esp_random() % 3) - 1) * 16; dart_at = t + eye_frand(0.35f, 0.9f); }
        const int tr = nervous ? (((int)(t * 30.0f)) % 2 ? 2 : -2) : 0;   /* nervous: a fast tremble */
        {   /* chase (15): the Mini Pupper eyes, squinting, darted to the side it chases its tail to (+x = the robot's
             * left, the way the Chase-tail spin turns), quivering; dizzy (16): each eye orbits a small circle, the
             * two half a turn apart. Smoothed, so they glide there and back. */
            float tx[2] = { 0.0f, 0.0f }, ty[2] = { 0.0f, 0.0f };
            if (mode == 15) {
                tx[0] = tx[1] = CHASE_DX + 3.0f * sinf(t * 6.2831853f * 7.0f);
            } else if (mode == 16 || mode == 25) {
                const float ph = t * 6.2831853f / DIZZY_S;
                tx[0] = DIZZY_RX * cosf(ph); ty[0] = DIZZY_RY * sinf(ph);
                tx[1] = -tx[0];              ty[1] = -ty[0];
            } else if (mode == 17) {         /* the hearts sway with the dreamy body */
                tx[0] = tx[1] = HEART_SWAY * sinf(t * 6.2831853f / HEART_SWAY_S);
            } else if (mode == 18) {         /* shifty: slide over ... hold ... slide back ... hold */
                tx[0] = tx[1] = fmodf(t, 2.0f * SHIFTY_S) < SHIFTY_S ? SHIFTY_DX : -SHIFTY_DX;
            } else if (mode == 22) {
                ty[0] = ty[1] = LOOK_DY;
            }
            const float gl = mode == 18 ? 0.12f : 0.3f;   /* shifty glides slowly */
            for (int e = 0; e < 2; e++) { ch_x[e] += (tx[e] - ch_x[e]) * gl; ch_y[e] += (ty[e] - ch_y[e]) * gl; }
            const float lt = mode == 18 ? 0.45f : mode == 20 ? 0.6f : mode == 21 ? 0.93f : 0.0f;
            lid += (lt - lid) * (lt > lid ? (mode == 18 ? 0.3f : 0.045f) : 0.5f);   /* the lids droop slowly, pop open */
            pop += ((mode == 19 ? SHOCK_POP : 1.0f) - pop) * 0.45f;                  /* shock: pops big in ~0.1 s */
            if (mode == 24 || mode == 26) { if (osz_mode != mode) { osz = 0.35f; osz_mode = mode; e_t0 = t; } osz += (1.0f - osz) * 0.45f; }
            else osz_mode = -1;
            if (prev_mode == 24 && mode == 23) {   /* the O splits: two touching round eyes in the middle, gliding apart */
                ch_x[0] = (float)EYE_DX - 0.5f * (float)(ROUND_D + 2); ch_x[1] = -ch_x[0];
            }
            prev_mode = mode;
        }
        const float breath = 1.0f + 0.015f * sinf(t * 6.2831853f / 4.0f);
        /* the squint: evil = red slant dipping to the middle; determined = the same shape, smaller, yellow */
        const float sq_h = deter ? DET_H : EVIL_H, sq_cut = deter ? DET_CUT : EVIL_CUT;
        float h = (EYE_H + (sq_h - EYE_H) * k) * breath * open, w = EYE_W * (1.0f + EYE_SQUASH * (1.0f - open));
        if (h < EYE_MIN_H) h = EYE_MIN_H;
        const int hi = (int)lroundf(h), wi = (int)lroundf(w), r = EYE_R < hi / 2 ? EYE_R : hi / 2;
        const int cut = (int)lroundf(sq_cut * k), col = (k > 0.0f && !deter) ? eye_rgb(k) : EYE_COL;
        const int flip = (evil == 2 || (evil == 0 && s_evil_was_flipped)) ? EYE_CUT_BOTTOM : 0;
        for (int i = 0; i < 3; i++) {
            const int cx = FACE_H_RES / 2 + (i == 0 ? -EYE_DX : EYE_DX);
            const eye_box_t none = { drawn[i].x, drawn[i].y, 0, 0, 0, 0, 0, 0, 0 };
            if (mode == 23 || mode == 25) {            /* LOVE: round eyes (25: dizzy, each orbits a small circle) */
                const int rw = (int)lroundf(ROUND_D * (1.0f + EYE_SQUASH * (1.0f - open))), rh0 = (int)lroundf(ROUND_D * open);
                const int rh = rh0 < EYE_MIN_H ? EYE_MIN_H : rh0;
                if (i == 2) now[i] = none;
                else now[i] = (eye_box_t){ cx + (int)lroundf(ch_x[i]) - rw / 2, EYE_CY + (int)lroundf(ch_y[i]) - rh / 2, rw, rh, 0, 0, 0, EYE_COL, 9 };
            } else if (mode == 24 || mode == 26) {     /* LOVE: the big O (24) / the letter E (26), popping in */
                if (i != 0) now[i] = none;
                else if (mode == 24) {
                    const float wb = 0.05f * sinf(t * 6.2831853f / BIG_O_WOB_S);   /* a slow, confused wobble */
                    const int dw = (int)lroundf(BIG_O_D * osz * (1.0f + wb)), dh = (int)lroundf(BIG_O_D * osz * (1.0f - wb));
                    now[0] = (eye_box_t){ FACE_H_RES / 2 - dw / 2, EYE_CY - dh / 2, dw, dh, 0, 0, 0, EYE_COL, 9 };
                } else {
                    const int ew = (int)lroundf(LET_W * osz), eh = (int)lroundf(LET_H * osz);
                    int bars = 1 + (int)((t - e_t0) / E_BAR_S);              /* written top to bottom: 1, 2, 3 thirds */
                    if (bars > 3) bars = 3;
                    now[0] = (eye_box_t){ FACE_H_RES / 2 - ew / 2, EYE_CY - eh / 2, ew, eh, 0, eh * bars / 3, 0, EYE_COL, 10 };
                }
            } else if (mode == 19) {                   /* shock: the Mini Pupper eyes pop bigger and tremble */
                const unsigned q = gl_hash((unsigned)(t * 30.0f) * 7u + (unsigned)i);
                const int sw = (int)lroundf(EYE_W * pop), sh = (int)lroundf(EYE_H * pop);
                if (i == 2) now[i] = none;
                else now[i] = (eye_box_t){ cx - sw / 2 + (int)(q % 5u) - 2, EYE_CY - sh / 2 + (int)((q >> 8) % 3u) - 1, sw, sh,
                                           EYE_R + 2, 0, 0, EYE_COL, 0 };
            } else if (mode == 17) {                   /* love-struck: pink hearts beating lub-dub */
                if (i == 2) now[i] = none;
                else {
                    const float ph = fmodf(t, HEART_BEAT_S), d2 = (ph - 0.2f) * (ph - 0.2f);
                    const float beat = expf(-ph * ph / 0.006f) + 0.7f * expf(-d2 / 0.006f);
                    const float R = HEART_R * (1.0f + 0.13f * beat);
                    const int hw = (int)lroundf(4.0f * R), hh = (int)lroundf(HEART_HK * R);
                    now[i] = (eye_box_t){ cx + (int)lroundf(ch_x[i]) - hw / 2, EYE_CY - hh / 2 - 4, hw, hh, 0, 0, 0, HEART_COL, 8 };
                }
            } else if (goo) {
                const int re = i == 0 ? GOO_RE : GOO_RE - 4;
                if (i == 2) now[i] = none;
                else now[i] = (eye_box_t){ cx - re, EYE_CY - re, 2 * re, 2 * re, (int)lroundf(goo_p[i][0]),
                                           (int)lroundf(goo_p[i][1]), 0, 0xFFFF, 7 };
            } else if (dark || ((spin || prog) && i > 0)) now[i] = none;
            else if (spin) now[i] = (eye_box_t){ FACE_H_RES / 2 - SPIN_D / 2, EYE_CY - SPIN_D / 2, SPIN_D, SPIN_D, 0,
                                                 (int)(t / 0.09f) % 8, 0, EYE_COL, 5 };
            else if (prog) {
                float p = (float)(esp_timer_get_time() - s_prog_t0) / 1e6f / PROG_S;
                p = p < 0.0f ? 0.0f : p > 1.0f ? 1.0f : p;
                now[i] = (eye_box_t){ FACE_H_RES / 2 - BAR_W / 2, EYE_CY - BAR_H / 2, BAR_W, BAR_H, 0, (int)(p * 100.0f), 0, EYE_COL, 6 };
            } else if (glitch && i < 2) {              /* a fresh pattern every tick; now and then the eyes drop out */
                const unsigned hsh = gl_hash((unsigned)(t * 1000.0f) + 31u * (unsigned)i);
                if (hsh % 100 < 12) now[i] = none;
                else now[i] = (eye_box_t){ cx - EYE_W / 2 - GL_PAD, EYE_CY - EYE_H / 2, EYE_W + 2 * GL_PAD, EYE_H, EYE_R,
                                           (int)(hsh & 0x7FFFFFFF), 0, (hsh >> 9) % 5 == 0 ? 0xFFFF : EYE_COL, 4 };
            } else if (glitch) now[i] = none;
            else if (i == 2) {                         /* the sweat drop (nervous), sliding down, again and again */
                if (nervous) now[2] = (eye_box_t){ FACE_H_RES / 2 + EYE_DX + 36,
                                                   EYE_CY - 66 + (int)lroundf(fmodf(t * 15.0f, 24.0f)),
                                                   DROP_W, DROP_H, 0, 0, 0, DROP_COL, 2 };
                else now[2] = (eye_box_t){ drawn[2].x, drawn[2].y, 0, 0, 0, 0, 0, 0, 0 };
            } else if (happy) {                        /* ^ ^ bobbing */
                const int cy = EYE_CY - 8 + (int)lroundf(3.0f * sinf(t * 6.2831853f * 2.0f));
                now[i] = (eye_box_t){ cx - (HAPPY_W + HAPPY_T) / 2, cy - HAPPY_H / 2, HAPPY_W + HAPPY_T, HAPPY_H, 0, 0, 0, EYE_COL, 1 };
            } else if (shut) {                         /* > <  squeezed shut */
                now[i] = (eye_box_t){ cx - SHUT_W / 2, EYE_CY - SHUT_H / 2, SHUT_W, SHUT_H, 0, 0,
                                      i == 1 ? EYE_INNER_LEFT : 0, EYE_COL, 3 };
            } else if (nervous) {                      /* small, darting, trembling */
                const int nh = (int)lroundf(NERV_H * breath * open < EYE_MIN_H ? EYE_MIN_H : NERV_H * breath * open);
                now[i] = (eye_box_t){ cx + dart_x + tr - NERV_W / 2, EYE_CY - nh / 2, NERV_W, nh,
                                      EYE_R < nh / 2 ? EYE_R : nh / 2, 0, 0, EYE_COL, 0 };
            } else if (cobra) {
                const float f = 0.5f + 0.5f * sinf(t * 6.2831853f / COB_HUE_S);
                const int cw = (int)lroundf(COB_W * (1.0f + EYE_SQUASH * (1.0f - open)));
                now[i] = (eye_box_t){ cx + (int)lroundf(cob_x) - cw / 2, EYE_CY - hi / 2, cw, hi, r, 0, 0,
                                      rgb_panel(180.0f - 120.0f * f, 255.0f, 60.0f + 140.0f * f), 0 };
            } else {
                /* the squint keeps one edge where it was: the top edge upright, the bottom edge upside down */
                /* the lids (18, 20, 21) come down from the top: the bottom edge stays */
                int lh = (int)lroundf((float)hi * (1.0f - lid));
                if (lh < EYE_MIN_H) lh = EYE_MIN_H;
                const int lr = r < lh / 2 ? r : lh / 2;
                const int cy = EYE_CY + (flip ? 1 : -1) * (int)lroundf((EYE_H - sq_h) * 0.5f * k) + (hi - lh) / 2;
                now[i] = (eye_box_t){ cx + dx + (int)lroundf(ch_x[i]) - wi / 2, cy + (int)lroundf(ch_y[i]) - lh / 2, wi, lh, lr, cut,
                                      (i == 1 ? EYE_INNER_LEFT : 0) | flip, col, 0 };
            }
            if (memcmp(&now[i], &drawn[i], sizeof now[i]) != 0) {
                eye_draw(b, &drawn[i], &now[i]);
                drawn[i] = now[i];
            }
        }
        if (text_seq != s_text_seq) {
            text_seq = s_text_seq;
            banner_draw_m14(b);         /* clears the strip itself */
        }
        if (!lit) {
            gpio_set_level(FACE_PIN_BL, 0);
            lit = true;
        }
        const int spent_ms = (int)((esp_timer_get_time() - t0) / 1000);
        const int wait_ms = EYE_TICK_MS - spent_ms;
        const TickType_t tk = pdMS_TO_TICKS(wait_ms > 1 ? wait_ms : 1);
        vTaskDelay(tk ? tk : 1);       /* always yield at least a tick */
    }
}
#endif

static esp_err_t panel_init(void)
{
    const spi_bus_config_t bus = {
        .mosi_io_num     = FACE_PIN_MOSI,
        .miso_io_num     = -1,
        .sclk_io_num     = FACE_PIN_SCK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .data4_io_num    = -1,
        .data5_io_num    = -1,
        .data6_io_num    = -1,
        .data7_io_num    = -1,
        .max_transfer_sz = FACE_H_RES * FACE_BAND_LINES * (int)sizeof(uint16_t),
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(FACE_SPI_HOST, &bus, SPI_DMA_CH_AUTO), TAG, "spi bus");

    const esp_lcd_panel_io_spi_config_t io = {
        .cs_gpio_num       = FACE_PIN_CS,
        .dc_gpio_num       = FACE_PIN_DC,
        .spi_mode          = FACE_SPI_MODE,
        .pclk_hz           = FACE_PCLK_HZ,
        .trans_queue_depth = 10,
        .lcd_cmd_bits      = 8,
        .lcd_param_bits    = 8,
        .flags.sio_mode    = 1,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)FACE_SPI_HOST, &io, &s_io),
                        TAG, "panel io");
    const esp_lcd_panel_io_callbacks_t cbs = { .on_color_trans_done = on_color_done };
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_register_event_callbacks(s_io, &cbs, NULL), TAG, "io callbacks");

    const esp_lcd_panel_dev_config_t dev = {
        .reset_gpio_num = -1,
        .rgb_ele_order  = LCD_RGB_ELEMENT_ORDER_RGB,
        .data_endian    = LCD_RGB_DATA_ENDIAN_BIG,
        .bits_per_pixel = 16,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st7789(s_io, &dev, &s_panel), TAG, "st7789");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(s_panel), TAG, "reset");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_panel), TAG, "init");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_invert_color(s_panel, true), TAG, "invert");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_swap_xy(s_panel, true), TAG, "swap_xy");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_mirror(s_panel, FACE_BASE_MIRROR_X ^ FACE_FLIP180,
                                             FACE_BASE_MIRROR_Y ^ FACE_FLIP180), TAG, "mirror");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_set_gap(s_panel, FACE_GAP_X, FACE_GAP_Y), TAG, "gap");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_panel, true), TAG, "disp on");
    return ESP_OK;
}

esp_err_t face_gif_start(void)
{
    static bool started;
    gifd_t *g = NULL;
    esp_err_t err;
    const size_t len = (size_t)(face_gif_end_bin - face_gif_start_bin);

    if (started) {
        return ESP_OK;
    }
    started = true;

    /* Backlight off until the first frame is drawn: the panel comes out of
     * reset showing random RAM, and lighting it now is a white flash. */
    gpio_reset_pin(FACE_PIN_BL);
    gpio_set_direction(FACE_PIN_BL, GPIO_MODE_OUTPUT);
    gpio_set_level(FACE_PIN_BL, 1);

    g = heap_caps_malloc(sizeof(*g), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_band.buf[0] = heap_caps_malloc(FACE_H_RES * FACE_BAND_LINES * sizeof(uint16_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    s_band.buf[1] = heap_caps_malloc(FACE_H_RES * FACE_BAND_LINES * sizeof(uint16_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    s_done = xSemaphoreCreateCounting(4, 0);
    if (!g || !s_band.buf[0] || !s_band.buf[1] || !s_done) {
        ESP_LOGE(TAG, "not enough internal RAM for the face");
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

#if FACE_EYES
    (void)len;
    err = panel_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "panel did not come up: %s", esp_err_to_name(err));
        goto fail;
    }
    if (xTaskCreatePinnedToCore(eyes_task, "face", FACE_TASK_STACK, NULL, FACE_TASK_PRIO, &s_task, FACE_TASK_CORE) != pdPASS) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }
    heap_caps_free(g);              /* no GIF decoder in this style */
    ESP_LOGI(TAG, "eyes (firmware-dev style) on the ST7789 (SPI3)");
    return ESP_OK;
#endif
    if (gifd_open(g, face_gif_start_bin, len, true) != 0) {
        ESP_LOGE(TAG, "face.gif is not a GIF (%u bytes)", (unsigned)len);
        err = ESP_ERR_INVALID_ARG;
        goto fail;
    }

    err = panel_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "panel did not come up: %s", esp_err_to_name(err));
        goto fail;
    }

    if (xTaskCreatePinnedToCore(face_task, "face", FACE_TASK_STACK, g, FACE_TASK_PRIO, &s_task, FACE_TASK_CORE) != pdPASS) {
        err = ESP_ERR_NO_MEM;
        goto fail;
    }
    ESP_LOGI(TAG, "face.gif %dx%d (%u bytes) looping on the ST7789 (SPI3)",
             g->canvas_w, g->canvas_h, (unsigned)len);
    return ESP_OK;

fail:
    heap_caps_free(g);
    heap_caps_free(s_band.buf[0]);
    heap_caps_free(s_band.buf[1]);
    s_band.buf[0] = s_band.buf[1] = NULL;
    return err;
}

void face_gif_pause(bool pause)
{
    s_paused = pause;
}

void face_gif_imu(float ax, float ay, float az, float gz)
{
    s_imu_a[0] = ax; s_imu_a[1] = ay; s_imu_a[2] = az; s_imu_gz = gz;
}

void face_gif_set_evil(int mode)
{
    if (mode == 2) s_evil_was_flipped = 1;
    else if (mode == 1) s_evil_was_flipped = 0;
    mode = mode < 0 ? 0 : mode > 26 ? 26 : mode;
    taskENTER_CRITICAL(&s_text_mux);
    if ((mode == 9 || mode == 10) && !s_text_over) {         /* the reboot gag: its own bottom line */
        memcpy(s_text_save, s_text, sizeof s_text);
        strncpy(s_text, "system: rebooting...", sizeof s_text - 1);
        s_text_over = 1; s_text_seq++;
    } else if (mode < 9 && s_text_over) {
        memcpy(s_text, s_text_save, sizeof s_text);
        s_text_over = 0; s_text_seq++;
    }
    taskEXIT_CRITICAL(&s_text_mux);
    if (mode == 10 && s_evil != 10) s_prog_t0 = esp_timer_get_time();
    s_evil = mode;
}

void face_gif_set_text(const char *text)
{
    taskENTER_CRITICAL(&s_text_mux);
    char *dst = s_text_over ? s_text_save : s_text;      /* rebooting: keep it for afterwards */
    strncpy(dst, text ? text : "", sizeof s_text - 1);
    dst[sizeof s_text - 1] = 0;
    if (!s_text_over) s_text_seq++;
    taskEXIT_CRITICAL(&s_text_mux);
}
