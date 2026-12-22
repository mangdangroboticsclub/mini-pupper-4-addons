/* bus6.c - see bus6.h. From roboarm/main/arm_bus.c, for two modules. */
#include "bus6.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/task.h"
#include "nvs.h"

#define TAG "BUS"

#define BUS_HOST     SPI2_HOST
#define BUS_MOSI     6
#define BUS_MISO     17
#define BUS_CLK      16
#define BUS_CS_CN3   15
#define BUS_CS_CN4   7
#define BUS_CS_CN5   4
#define BUS_CS_CN6   5
/* 4 MHz with the softer output drive: the setting that stopped the frame damage on the quadruped */
#define BUS_HZ       (4 * 1000 * 1000)
#define BUS_DRIVE    GPIO_DRIVE_CAP_1

#define START_SERVO   0xA5A5
#define START_CONFIG  0xC0DE
#define START_REPLY   0xFEED

#pragma pack(push, 1)
typedef struct { uint16_t mode, pos; int16_t cur; uint16_t kp, kd; } cmd_sub_t;
typedef struct { uint16_t start, mode; cmd_sub_t s[3]; uint16_t check_sum; } cmd_t;
typedef struct { uint16_t status, pos; int16_t cur, temp; uint16_t res; } fb_sub_t;
typedef struct { uint16_t start, status; fb_sub_t s[3]; uint16_t check_sum; } fb_t;
typedef struct { uint16_t start, op, servo_index, param_id; float value; uint8_t padding[24]; } cfg_t;
#pragma pack(pop)
_Static_assert(sizeof(cmd_t) == 36 && sizeof(fb_t) == 36 && sizeof(cfg_t) == 36, "frames are 36 bytes");

static spi_device_handle_t s_all[4];        /* CN3, CN4, CN5, CN6 */
static spi_device_handle_t s_dev[2];        /* the base and the wrist module, whichever connectors they are on */
static int s_cn[2] = { BUS6_CN_BASE, BUS6_CN_WRIST };
static SemaphoreHandle_t   s_lock;
static const int CN_CS[4] = { BUS_CS_CN3, BUS_CS_CN4, BUS_CS_CN5, BUS_CS_CN6 };

static bool xfer36(int module, const void *tx, void *rx);
static bool xfer36_dev(spi_device_handle_t d, const void *tx, void *rx)
{
    spi_transaction_t t;
    memset(&t, 0, sizeof t);
    t.length = 36 * 8; t.tx_buffer = tx; t.rx_buffer = rx;
    return spi_device_transmit(d, &t) == ESP_OK;
}

/* a limp frame (motors off, the same as at power-on): does a module answer on this connector? */
static bool probe(int i)
{
    cmd_t c; fb_t f;
    memset(&c, 0, sizeof c); memset(&f, 0, sizeof f);
    c.start = START_SERVO; c.mode = 0x0001;
    return xfer36_dev(s_all[i], &c, &f) && f.start == START_REPLY && f.status != START_CONFIG;
}

void bus6_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    const spi_bus_config_t bus = {
        .mosi_io_num = BUS_MOSI, .miso_io_num = BUS_MISO, .sclk_io_num = BUS_CLK,
        .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = 128,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(BUS_HOST, &bus, SPI_DMA_CH_AUTO));
    for (int i = 0; i < 4; i++) {              /* all four connectors: chip select idles high */
        const spi_device_interface_config_t dev = {
            .mode = 0, .duty_cycle_pos = 128, .clock_speed_hz = BUS_HZ, .spics_io_num = CN_CS[i], .queue_size = 2,
        };
        ESP_ERROR_CHECK(spi_bus_add_device(BUS_HOST, &dev, &s_all[i]));
        gpio_set_drive_capability(CN_CS[i], BUS_DRIVE);
    }
    gpio_set_drive_capability(BUS_CLK, BUS_DRIVE);
    gpio_set_drive_capability(BUS_MOSI, BUS_DRIVE);

    /* find the two modules: the lower connector is the base, the higher the wrist (the map fixes it otherwise).
     * The motor boards need a moment after power-on, so try for up to 2 s.                                        */
    int found[4] = { 0 }, n = 0;
    for (int round = 0; round < 20 && n < 2; round++) {
        n = 0;
        for (int i = 0; i < 4; i++) { if (!found[i]) found[i] = probe(i); n += found[i]; }
        if (n < 2) vTaskDelay(pdMS_TO_TICKS(100));
    }
    nvs_handle_t h;
    if (n >= 2) {
        int k = 0, pair[2] = { 0, 0 };
        for (int i = 0; i < 4 && k < 2; i++) if (found[i]) pair[k++] = 3 + i;
        uint8_t pref = BUS6_CN_BASE_PREF;
        if (nvs_open("arm6bus", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "pref", &pref); nvs_close(h); }
        if (pair[1] == pref) { s_cn[0] = pair[1]; s_cn[1] = pair[0]; }      /* the base where it is meant to be */
        else { s_cn[0] = pair[0]; s_cn[1] = pair[1]; }
        if (nvs_open("arm6bus", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_u8(h, "base", (uint8_t)s_cn[0]); nvs_set_u8(h, "wrist", (uint8_t)s_cn[1]);
            nvs_commit(h); nvs_close(h);
        }
        if (n > 2) ESP_LOGW(TAG, "more than two modules answer: using CN%d and CN%d", s_cn[0], s_cn[1]);
    } else {                                   /* not both found: the last ones that were, or CN3 + CN4 */
        uint8_t a = 0, b = 0;
        if (nvs_open("arm6bus", NVS_READONLY, &h) == ESP_OK) {
            nvs_get_u8(h, "base", &a); nvs_get_u8(h, "wrist", &b); nvs_close(h);
        }
        if (a >= 3 && a <= 6 && b >= 3 && b <= 6 && a != b) { s_cn[0] = a; s_cn[1] = b; }
        ESP_LOGW(TAG, "only %d motor module(s) answer (%s%s%s%s) - using CN%d + CN%d", n, found[0] ? "CN3 " : "",
                 found[1] ? "CN4 " : "", found[2] ? "CN5 " : "", found[3] ? "CN6 " : "", s_cn[0], s_cn[1]);
    }
    s_dev[0] = s_all[s_cn[0] - 3];
    s_dev[1] = s_all[s_cn[1] - 3];
    ESP_LOGI(TAG, "base module on CN%d, wrist module on CN%d; SPI2 MOSI %d MISO %d CLK %d, %d kHz",
             s_cn[0], s_cn[1], BUS_MOSI, BUS_MISO, BUS_CLK, BUS_HZ / 1000);
}

int bus6_cn(int module) { return module >= 0 && module <= 1 ? s_cn[module] : 0; }

void bus6_swap(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const int c = s_cn[0]; s_cn[0] = s_cn[1]; s_cn[1] = c;
    spi_device_handle_t d = s_dev[0]; s_dev[0] = s_dev[1]; s_dev[1] = d;
    xSemaphoreGive(s_lock);
    nvs_handle_t h;
    if (nvs_open("arm6bus", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "pref", (uint8_t)s_cn[0]);
        nvs_set_u8(h, "base", (uint8_t)s_cn[0]); nvs_set_u8(h, "wrist", (uint8_t)s_cn[1]);
        nvs_commit(h); nvs_close(h);
    }
    ESP_LOGI(TAG, "swapped: base module on CN%d, wrist module on CN%d", s_cn[0], s_cn[1]);
}

static bool xfer36(int module, const void *tx, void *rx) { return xfer36_dev(s_dev[module], tx, rx); }

bool bus6_xfer(int module, int mode, const float goal_deg[3], const int cur_mA[3], bus6_fb_t *fb)
{
    if (module < 0 || module > 1) return false;
    cmd_t c; fb_t f;
    memset(&c, 0, sizeof c);
    memset(&f, 0, sizeof f);
    c.start = START_SERVO;
    c.mode  = 0x0001;
    for (int i = 0; i < 3; i++) {
        float d = goal_deg[i];
        if (d < 0.0f)   d = 0.0f;
        if (d > 360.0f) d = 360.0f;
        c.s[i].mode = (uint16_t)mode;
        c.s[i].pos  = (uint16_t)lrintf(d * 10.0f);
        c.s[i].cur  = mode == BUS6_POSITION ? (int16_t)cur_mA[i] : 0;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const bool ok = xfer36(module, &c, &f);
    xSemaphoreGive(s_lock);
    /* a frame right after a parameter request still carries that reply (0xC0DE): not feedback */
    if (!ok || f.start != START_REPLY || f.status == START_CONFIG) return false;
    for (int i = 0; i < 3; i++) if (f.s[i].pos > 3600) return false;
    if (fb) {
        for (int i = 0; i < 3; i++) {
            fb->deg[i]   = (float)f.s[i].pos / 10.0f;
            fb->mA[i]    = f.s[i].cur;
            fb->tempC[i] = (float)f.s[i].temp / 10.0f;
        }
    }
    return true;
}

#define CFG_OP_NOP  0
#define CFG_OP_SET  1
#define CFG_OP_GET  2
#define CFG_OP_SAVE 3

static bool cfg_request(int module, uint16_t op, uint16_t idx, uint16_t id, float value, float *out)
{
    cfg_t c; fb_t f;
    bool ok = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memset(&c, 0, sizeof c);
    c.start = START_CONFIG; c.op = op; c.servo_index = idx; c.param_id = id; c.value = value;
    if (xfer36(module, &c, &f)) {
        esp_rom_delay_us(500);                    /* the board prepares its reply in an interrupt */
        memset(&c, 0, sizeof c);
        c.start = START_CONFIG; c.op = CFG_OP_NOP;
        if (xfer36(module, &c, &f) && f.status == START_CONFIG && f.s[0].pos == id) {
            if (out) memcpy(out, &f.s[0].temp, sizeof(float));   /* the value sits in the last 4 bytes of slot 1 */
            ok = true;
        }
    }
    xSemaphoreGive(s_lock);
    return ok;
}

bool bus6_get_param(int motor, int id, float *out)
{
    if (motor < 1 || motor > 6 || id < 0 || id > 40) return false;
    return cfg_request((motor - 1) / 3, CFG_OP_GET, (uint16_t)((motor - 1) % 3), (uint16_t)id, 0.0f, out);
}

bool bus6_set_param(int motor, int id, float value)
{
    if (motor < 1 || motor > 6 || id < 0 || id > 40) return false;
    return cfg_request((motor - 1) / 3, CFG_OP_SET, (uint16_t)((motor - 1) % 3), (uint16_t)id, value, NULL);
}

bool bus6_save_params(int module) { return module >= 0 && module <= 1 && cfg_request(module, CFG_OP_SAVE, 0, 0, 0.0f, NULL); }
