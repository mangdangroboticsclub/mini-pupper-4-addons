/* solo.c - see solo.h. The arm board's own hotspot + page, for testing the arm without the dog. */
#include "solo.h"
#include "ctrl.h"
#include "link.h"
#include "arm6_kin.h"
#include "arm_link.h"
#include "bus6.h"
#include "arm_demos.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "nvs.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "SOLO"
#define SOLO_PASS "pupperarm"
#define ROUTER_SSID "Mangdang"     /* joined in arm-only mode too (same NVS "wifi_sta" as minipupperesp / the dog) */
#define ROUTER_PASS "mangdang"
#define STA_RETRIES 5
#define TABLE_FLOOR 13.9f            /* the arm on its base plate on a table: the table is at the plate (z 13.9) */

extern const char solo_html_start[] asm("_binary_solo_html_start");
extern const char solo_html_end[]   asm("_binary_solo_html_end");

static volatile int s_on;
static char s_ssid[32];
static int  s_on_dog;
static char s_sta_ssid[33], s_sta_pass[65], s_sta_ip[16];
static volatile int s_sta_tries, s_sta_state;    /* 0 none / gave up, 1 connecting, 2 connected */

static void nvs_str(const char *ns, const char *key, char *out, size_t n, const char *def)
{
    nvs_handle_t h; size_t sz = n;
    strncpy(out, def, n - 1); out[n - 1] = 0;
    if (nvs_open(ns, NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_str(h, key, out, &sz) != ESP_OK) { strncpy(out, def, n - 1); out[n - 1] = 0; }
    nvs_close(h);
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED && s_sta_state) {
        s_sta_ip[0] = 0;
        if (s_sta_tries < STA_RETRIES) { s_sta_tries++; s_sta_state = 1; esp_wifi_connect(); }
        else if (s_sta_state) {
            s_sta_state = 0;
            ESP_LOGW(TAG, "router \"%s\" not reachable - giving up (hotspot stays at 192.168.4.1)", s_sta_ssid);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = (const ip_event_got_ip_t *)data;
        snprintf(s_sta_ip, sizeof s_sta_ip, IPSTR, IP2STR(&e->ip_info.ip));
        s_sta_tries = 0; s_sta_state = 2;
        ESP_LOGI(TAG, "router \"%s\": arm page at http://%s", s_sta_ssid, s_sta_ip);
    }
}                 /* 0 = on a table, 1 = on the dog (floor at the dog's stand) */
static arm6_pose_t s_target = { 0.0f, 100.0f, 105.0f, 90.0f, 75.0f, 10.0f };

static float s_dog_h = ARM6_STAND_HEIGHT;   /* the dog's standing height (mm) when the arm is on it: where its floor is */
static float floor_z(void) { return s_on_dog ? arm6_floor_z(s_dog_h) : TABLE_FLOOR; }

/* ---- query helpers ---- */
static char s_q[384];
static void q_load(httpd_req_t *r) { s_q[0] = 0; httpd_req_get_url_query_str(r, s_q, sizeof s_q); }
static int q_str(const char *k, char *o, size_t n) { return httpd_query_key_value(s_q, k, o, n) == ESP_OK; }
static float q_f(const char *k, float d) { char v[24]; return q_str(k, v, sizeof v) ? strtof(v, NULL) : d; }
static int q_i(const char *k, int d) { char v[24]; return q_str(k, v, sizeof v) ? atoi(v) : d; }

static esp_err_t send_json(httpd_req_t *r, const char *s)
{
    httpd_resp_set_type(r, "application/json");
    httpd_resp_set_hdr(r, "Cache-Control", "no-store");
    return httpd_resp_sendstr(r, s);
}
static esp_err_t ok(httpd_req_t *r) { return send_json(r, "{\"ok\":true}"); }

static void cmd(uint8_t c, int i0, int i1, float f0)
{
    pa_cmd_t k = { 0 };
    k.h.magic = PA_MAGIC; k.h.version = PA_VERSION; k.h.type = PA_T_CMD; k.h.group = PA_GROUP;
    k.cmd = c; k.i0 = (int16_t)i0; k.i1 = (int16_t)i1; k.f0 = f0;
    ctrl_cmd(&k);
}

/* checked against the limits, the dog's keep-out and the floor, then sent to the control task */
static int go_f(const arm6_pose_t *p, int ms, uint8_t flags, int grip_mA, float fz)
{
    const int e = arm6_check(p, fz);
    if (e) return e;
    pa_pose_t k = { 0 };
    k.h.magic = PA_MAGIC; k.h.version = PA_VERSION; k.h.type = PA_T_POSE; k.h.group = PA_GROUP;
    const float *v = &p->yaw;
    for (int i = 0; i < 6; i++) k.pose[i] = pa_d100(v[i]);
    k.move_ms = (uint16_t)(ms < 0 ? 0 : ms > 20000 ? 20000 : ms);
    k.flags = flags;
    k.grip_mA = (uint8_t)(grip_mA <= 0 ? 0 : grip_mA / 10 > 255 ? 255 : grip_mA / 10);   /* 0 = the arm's default */
    ctrl_pose(&k);
    s_target = *p;
    return 0;
}
static int go3(const arm6_pose_t *p, int ms, uint8_t flags, int grip_mA) { return go_f(p, ms, flags, grip_mA, floor_z()); }
static int go2(const arm6_pose_t *p, int ms, uint8_t flags) { return go3(p, ms, flags, 0); }
static int go(const arm6_pose_t *p, int ms) { return go2(p, ms, 0); }

/* ---- the smooth demos (common/arm_demos.c), played here and streamed at 50 Hz like the dog does ----
 * first a slow move to the demo's start pose, then every 20 ms the next point of the curve; anything else the page
 * asks for (a pose, IK, a command) stops it. A refused point (limit, the dog, the floor) stops it where it is.  */
#define DEMO_LEAD_MS 1300
static volatile int s_demo = -1;                /* AD_* playing, -1 = none */
static volatile int s_demo_err;                 /* why the last one stopped early (arm6 error bits), 0 = fine */
static int64_t s_demo_t0;

static void rec_stop(void);
static void demo_stop(void) { s_demo = -1; rec_stop(); }

/* ---- right -> left: picks a thing up low on its right (as low as the arm reaches), shows it up high on its left and
 * sets it down there gently, or puts it straight down on its left (common/arm_demos.c ad_rl_pose).
 * Moves one step after the other; after closing it reads where the jaws stopped and from then on aims 14 deg
 * tighter, squeezing at the grip strength (750 mA by default, as the dog's pick) until it lets go on the left.   */
#define DEMO_RL 100
static int     s_rl_step, s_rl_mA = AD_RL_SQUEEZE_MA, s_rl_high = 1;
static float   s_rl_h = 30.0f, s_rl_hold = ARM6_GRIP_MIN, s_rl_meas, s_rl_clear;
static int64_t s_rl_next;

static int rl_send(int step)
{
    arm6_pose_t p;
    int e = ad_rl_pose(step, s_on_dog ? AD_RL_DOG : AD_RL_TABLE, s_rl_high, s_rl_h, s_rl_hold, floor_z(), &p);
    if (!e) e = go3(&p, AD_RL_MS[s_rl_high][step], 0, ad_rl_holding(step) ? s_rl_mA : 0);
    if (e) { ESP_LOGW(TAG, "right->left: %s refused: %s", AD_RL_TEXT[s_rl_high][step], arm6_err_text(e)); return e; }
    ESP_LOGI(TAG, "right->left: %s (%s, floor at z %.1f)", AD_RL_TEXT[s_rl_high][step], s_on_dog ? "on the dog" : "on a table", (double)floor_z());
    s_rl_next = esp_timer_get_time() + (int64_t)(AD_RL_MS[s_rl_high][step] + (step == RL_CLOSE_R ? 500 : step == RL_DOWN_L ? 450 : 150)) * 1000;   /* closing: let it squeeze; set down: let it settle, still, before letting go */
    return 0;
}

static void rl_start(float h, int mA, float dog_h, int high)
{
    s_demo = -1;
    s_rl_high = high ? 1 : 0;
    if (s_on_dog) s_dog_h = dog_h < 55.0f ? 55.0f : dog_h > 95.0f ? 95.0f : dog_h;   /* on the dog: its floor */
    s_rl_h = h < 5.0f ? 5.0f : h > 60.0f ? 60.0f : h;
    s_rl_mA = mA < 200 ? 200 : mA > 1200 ? 1200 : mA;
    s_rl_hold = ARM6_GRIP_MIN; s_rl_meas = 0.0f;
    s_rl_clear = ad_rl_pick_z(AD_RL_SPOT[s_on_dog ? AD_RL_DOG : AD_RL_TABLE], s_rl_h, floor_z()) - floor_z();
    ESP_LOGI(TAG, "right->left: it grasps %.0f mm above the floor (floor at z %.1f)", (double)s_rl_clear, (double)floor_z());
    cmd(PA_C_ENABLE, 0, 0, 0);
    s_rl_step = RL_CARRY0;
    s_demo_err = rl_send(s_rl_step);
    if (!s_demo_err) s_demo = DEMO_RL;
}

static void rl_tick(void)
{
    if (esp_timer_get_time() < s_rl_next) return;
    if (s_rl_step == RL_CLOSE_R) {               /* where did the jaws stop? from now on: that, 14 deg tighter */
        pa_state_t st = { 0 };
        ctrl_fill_state(&st);
        s_rl_meas = pa_f100(st.meas[5]);
        s_rl_hold = s_rl_meas - AD_RL_TIGHTER;
        if (s_rl_hold < ARM6_GRIP_MIN) s_rl_hold = ARM6_GRIP_MIN;
        ESP_LOGI(TAG, "right->left: the jaws stopped %.1f deg apart (%s) - holding at %.1f, %d mA", (double)s_rl_meas,
                 s_rl_meas > 10.0f ? "something in them" : "maybe nothing", (double)s_rl_hold, s_rl_mA);
    }
    if (++s_rl_step >= RL_N) { s_demo = -1; ESP_LOGI(TAG, "right->left done"); return; }
    const int e = rl_send(s_rl_step);
    if (e) { s_demo_err = e; s_demo = -1; }
}

/* ---- throw: picks a box up on its right (it may sit on something raised), turns to its left (the camera), winds up
 * and throws it overarm as hard as the arm goes (common/arm_demos.c ad_th_*). The pick is Right -> left's, with the
 * floor raised to the box's base; the wind-up, stroke and follow-through are streamed at 50 Hz, the stroke with
 * PA_P_FAST (ctrl.c: 600 / 800 deg/s, 18000 deg/s2, 1200 mA).                                                    */
#define DEMO_THROW 102
static int     s_th_step;
static float   s_th_raise = 40.0f, s_th_h = 30.0f, s_th_later;   /* mm, mm, s (+ later, - earlier) */
static int64_t s_th_t0;

static int th_send(int step)
{
    arm6_pose_t p;
    int e = ad_th_pose(step, s_on_dog ? AD_RL_DOG : AD_RL_TABLE, s_th_raise, s_th_h, s_rl_hold, floor_z(), &p);
    if (!e) e = go3(&p, AD_TH_MS[step], 0, (step >= TH_CLOSE && step < TH_HOME) ? s_rl_mA : 0);
    if (e) { ESP_LOGW(TAG, "throw: %s refused: %s", AD_TH_TEXT[step], arm6_err_text(e)); return e; }
    ESP_LOGI(TAG, "throw: %s", AD_TH_TEXT[step]);
    s_rl_next = esp_timer_get_time() + (int64_t)(AD_TH_MS[step] + (step == TH_CLOSE ? 500 : step == TH_FACE ? 250 : 150)) * 1000;
    return 0;
}

static void th_start(float raise, float h, int mA, float dog_h, int later_ms)
{
    s_demo = -1;
    if (s_on_dog) s_dog_h = dog_h < 55.0f ? 55.0f : dog_h > 95.0f ? 95.0f : dog_h;
    const float rmax = s_on_dog ? AD_TH_RAISE_DOG : AD_TH_RAISE_TABLE;
    s_th_raise = raise < 0.0f ? 0.0f : raise > rmax ? rmax : raise;
    s_th_h = h < 5.0f ? 5.0f : h > 60.0f ? 60.0f : h;
    s_th_later = (later_ms < -40 ? -40 : later_ms > 40 ? 40 : later_ms) / 1000.0f;
    s_rl_mA = mA < 200 ? 200 : mA > 1200 ? 1200 : mA;
    s_rl_hold = ARM6_GRIP_MIN; s_rl_meas = 0.0f;
    ESP_LOGI(TAG, "throw: the box (%.0f mm) sits %.0f mm above the floor, lets go %+.0f ms", (double)s_th_h, (double)s_th_raise, (double)(s_th_later * 1000.0f));
    cmd(PA_C_ENABLE, 0, 0, 0);
    s_th_step = TH_CARRY0;
    s_demo_err = th_send(s_th_step);
    if (!s_demo_err) s_demo = DEMO_THROW;
}

static void th_tick(void)
{
    const int64_t now = esp_timer_get_time();
    if (s_th_step == TH_THROW) {                 /* streamed: wind-up, THE stroke, follow-through */
        const float t = (float)(now - s_th_t0) / 1e6f;
        arm6_pose_t p;
        const int f = ad_th_eval(t, s_rl_hold, s_th_later, &p);
        /* the stroke: each pose blended over one stream period, not two (two would smooth away a quarter of its speed) */
        const int e = go3(&p, (f & AD_TH_FAST) ? PA_STREAM_MS : 2 * PA_STREAM_MS, PA_P_STREAM | ((f & AD_TH_FAST) ? PA_P_FAST : 0),
                          (f & AD_TH_HOLDING) ? s_rl_mA : 0);
        if (e) { s_demo_err = e; s_demo = -1; ESP_LOGW(TAG, "throw stopped at %.2f s: %s", (double)t, arm6_err_text(e)); return; }
        if (t < ad_th_length()) return;
        s_rl_next = now;
    }
    if (now < s_rl_next) return;
    if (s_th_step == TH_CLOSE) {                 /* where did the jaws stop? from now on: that, 14 deg tighter */
        pa_state_t st = { 0 };
        ctrl_fill_state(&st);
        s_rl_meas = pa_f100(st.meas[5]);
        s_rl_hold = s_rl_meas - AD_RL_TIGHTER;
        if (s_rl_hold < ARM6_GRIP_MIN) s_rl_hold = ARM6_GRIP_MIN;
        ESP_LOGI(TAG, "throw: the jaws stopped %.1f deg apart - holding at %.1f, %d mA", (double)s_rl_meas, (double)s_rl_hold, s_rl_mA);
    }
    if (++s_th_step >= TH_N) { s_demo = -1; ESP_LOGI(TAG, "throw done"); return; }
    if (s_th_step == TH_THROW) { s_th_t0 = now; ESP_LOGI(TAG, "throw: THROW! (%.2f s)", (double)ad_th_length()); return; }
    const int e = th_send(s_th_step);
    if (e) { s_demo_err = e; s_demo = -1; }
}

static void demo_start(int d)
{
    if (d < 0 || d >= AD_N) return;
    s_demo = -1;
    cmd(PA_C_ENABLE, 0, 0, 0);
    s_demo_err = go_f(ad_start(d), DEMO_LEAD_MS, 0, 0, ad_taught(d) ? NAN : floor_z());
    if (s_demo_err) { ESP_LOGW(TAG, "demo %s: start pose refused: %s", AD_NAMES[d], arm6_err_text(s_demo_err)); return; }
    s_demo_t0 = esp_timer_get_time() + (int64_t)(DEMO_LEAD_MS + 100) * 1000;
    s_demo = d;
    ESP_LOGI(TAG, "demo: %s (%.1f s)", AD_TITLES[d], (double)ad_length(d));
}

/* ---- teach by hand: the arm goes limp, you move it (and its jaws) by hand, it records 50 times a second; then it
 * plays it back SMOOTHED (no hand shake), as fast or slow as you like, squeezing what it holds. The recording can be
 * downloaded (CSV) and a smoothed / edited one uploaded back (the same CSV).                                      */
#define DEMO_PLAY 101
#define REC_MAX   3000                       /* 60 s at 50 Hz                                                     */
#define REC_DT    (PA_STREAM_MS / 1000.0f)   /* 20 ms                                                             */
static int16_t s_rec[REC_MAX][6];            /* the recording: user angles, deg x 10                              */
static int8_t  s_rec_sq[REC_MAX];            /* squeeze here: 1 / 0, or -1 = not said (then: after a bite, below)  */
static volatile int s_rec_n, s_rec_on;
static int16_t (*s_pl)[6];                   /* the smoothed copy being played                                     */
static int     s_pl_n, s_pl_sq = 1, s_pl_mA = 750, s_pl_bite;   /* s_pl_bite: it bit something (closed from wide open) */
static float   s_pl_i, s_pl_step;
static int64_t s_pl_t0;

static void rec_start(void)
{
    s_demo = -1;
    pa_state_t st = { 0 };
    ctrl_fill_state(&st);
    if (!st.calibrated) { s_demo_err = ARM6_E_REACH; ESP_LOGW(TAG, "teach: calibrate the arm first"); return; }
    cmd(PA_C_LIMP, 0, 0, 0);                  /* limp: you move it */
    s_rec_n = 0; s_rec_on = 1; s_demo_err = 0;
    ESP_LOGI(TAG, "teach: recording - the arm is limp, move it by hand");
}

/* cut the still bits at the start and the end (nothing moved more than 1 deg), keep 0.2 s of each */
static void rec_trim(void)
{
    const int n = s_rec_n;
    if (n < 2) return;
    int a = 0, b = n - 1;
    for (; a < n; a++) { int mv = 0; for (int j = 0; j < 6; j++) mv |= abs(s_rec[a][j] - s_rec[0][j]) > 10; if (mv) break; }
    for (; b > a; b--) { int mv = 0; for (int j = 0; j < 6; j++) mv |= abs(s_rec[b][j] - s_rec[n - 1][j]) > 10; if (mv) break; }
    a = a > 10 ? a - 10 : 0; b = b + 10 < n - 1 ? b + 10 : n - 1;
    if (a >= b) return;
    memmove(s_rec[0], s_rec[a], (size_t)(b - a + 1) * sizeof s_rec[0]);
    memmove(&s_rec_sq[0], &s_rec_sq[a], (size_t)(b - a + 1));
    s_rec_n = b - a + 1;
}

static void rec_stop(void)
{
    if (!s_rec_on) return;
    s_rec_on = 0;
    rec_trim();
    cmd(PA_C_HOLD, 0, 0, 0);                  /* stiff again, where you left it */
    ESP_LOGI(TAG, "teach: recorded %.1f s (%d samples)", (double)(s_rec_n * REC_DT), s_rec_n);
}

static void rec_tick(void)
{
    pa_state_t st = { 0 };
    ctrl_fill_state(&st);
    if (s_rec_n >= REC_MAX) { rec_stop(); return; }
    for (int j = 0; j < 6; j++) {
        int16_t v = (int16_t)lroundf(pa_f100(st.meas[j]) * 10.0f);
        /* a motor read past the end of its travel jumps by ~310 deg: no hand moves 60 deg in 20 ms - keep the last */
        if (s_rec_n > 0 && abs(v - s_rec[s_rec_n - 1][j]) > 600) v = s_rec[s_rec_n - 1][j];
        s_rec[s_rec_n][j] = v;
    }
    s_rec_sq[s_rec_n] = -1;
    s_rec_n++;
}

/* smoothing: three centred moving averages of 2r+1 samples (close to a Gaussian, no lag) per joint */
static void smooth_joint(int16_t (*src)[6], int16_t (*dst)[6], int n, int j, int r, float *a, float *b)
{
    for (int i = 0; i < n; i++) a[i] = src[i][j];
    for (int pass = 0; r > 0 && pass < 3; pass++) {
        float sum = 0.0f;
        for (int k = -r; k <= r; k++) sum += a[k < 0 ? 0 : k >= n ? n - 1 : k];
        for (int i = 0; i < n; i++) {
            b[i] = sum / (float)(2 * r + 1);
            const int out = i - r, in = i + r + 1;
            sum += a[in >= n ? n - 1 : in] - a[out < 0 ? 0 : out];
        }
        float *t = a; a = b; b = t;            /* the result of this pass is in a */
    }
    for (int i = 0; i < n; i++) dst[i][j] = (int16_t)lroundf(a[i]);
}

static void play_stop(void) { if (s_pl) { free(s_pl); s_pl = NULL; } }

/* speed: 1 = as recorded; smooth: 0 none, 1 light, 2 medium, 3 strong; sq: squeeze what it holds (jaws < 40 deg) */
static void play_start(float speed, int smooth, int sq, int mA)
{
    s_demo = -1;
    s_rec_on = 0;
    s_demo_err = 0;
    const int n = s_rec_n;
    if (n < 10) { s_demo_err = ARM6_E_REACH; ESP_LOGW(TAG, "teach: nothing recorded"); return; }
    play_stop();
    s_pl = malloc((size_t)n * sizeof s_pl[0]);
    float *a = malloc((size_t)n * sizeof(float)), *b = malloc((size_t)n * sizeof(float));
    if (!s_pl || !a || !b) { free(a); free(b); play_stop(); s_demo_err = ARM6_E_REACH; ESP_LOGE(TAG, "teach: no memory"); return; }
    static const int R[4] = { 0, 2, 5, 10 };  /* 2r+1 samples: 0, 0.1, 0.22, 0.42 s */
    const int r = R[smooth < 0 ? 0 : smooth > 3 ? 3 : smooth];
    for (int j = 0; j < 6; j++) smooth_joint(s_rec, s_pl, n, j, r, a, b);
    free(a); free(b);
    /* never faster than the arm likes (250 deg/s, the jaws: each half the grip) */
    float vmax = 1.0f;
    for (int i = 1; i < n; i++) for (int j = 0; j < 6; j++) {
        const float v = fabsf((float)(s_pl[i][j] - s_pl[i - 1][j])) / 10.0f / REC_DT * (j == 5 ? 0.5f : 1.0f);
        if (v > vmax) vmax = v;
    }
    speed = speed < 0.25f ? 0.25f : speed > 2.0f ? 2.0f : speed;
    s_pl_step = speed * vmax > 250.0f ? 250.0f / vmax : speed;
    s_pl_n = n; s_pl_i = 0.0f; s_pl_sq = sq; s_pl_bite = 0; s_pl_mA = mA < 200 ? 200 : mA > 1200 ? 1200 : mA;
    arm6_pose_t p0 = { s_pl[0][0] / 10.0f, s_pl[0][1] / 10.0f, s_pl[0][2] / 10.0f, s_pl[0][3] / 10.0f, s_pl[0][4] / 10.0f, s_pl[0][5] / 10.0f };
    cmd(PA_C_ENABLE, 0, 0, 0);
    /* you showed it these poses by hand: the floor model is not checked (the limits and the dog's keep-out are) */
    s_demo_err = go_f(&p0, 1500, 0, 0, NAN);
    if (s_demo_err) { ESP_LOGW(TAG, "teach: the start pose is refused: %s", arm6_err_text(s_demo_err)); play_stop(); return; }
    s_pl_t0 = esp_timer_get_time() + 1600 * 1000;
    s_demo = DEMO_PLAY;
    ESP_LOGI(TAG, "teach: playing %.1f s, smoothing %d, speed %.2f%s", (double)(n * REC_DT / s_pl_step), r, (double)s_pl_step,
             s_pl_step < speed ? " (slowed down: faster than the arm likes)" : "");
}

static void play_tick(void)
{
    if (esp_timer_get_time() < s_pl_t0 || !s_pl) return;
    const int i0 = (int)s_pl_i;
    if (i0 >= s_pl_n - 1) {
        s_demo = -1;
        if (s_pl_bite != 2) {                   /* not holding anything: no squeeze left on */
            arm6_pose_t e = s_target; go_f(&e, 2 * PA_STREAM_MS, PA_P_STREAM, 0, NAN);
        }
        ESP_LOGI(TAG, "teach: played - holding the last pose");
        return;
    }
    const float u = s_pl_i - (float)i0;
    arm6_pose_t p; float *q = &p.yaw;
    for (int j = 0; j < 6; j++) q[j] = ((1.0f - u) * s_pl[i0][j] + u * s_pl[i0 + 1][j]) / 10.0f;
    arm6_clamp(&p);                            /* a hand-taught pose a hair past a limit: onto the limit */
    int mA = 0;
    /* holding something? The file can say so (its 8th column, "squeeze"); a hand recording does not: then a bite = the
     * jaws close from wide open (>= 50) to under 44, and it holds until they open past 46 again. A mouth that was just
     * shut is left alone. Holding: aim 14 deg tighter and squeeze (as the pick).                                    */
    const int said = s_rec_sq[i0];
    if (said >= 0) s_pl_bite = said ? 2 : 0;
    else if (p.grip >= 50.0f) s_pl_bite = 1;
    else if (s_pl_bite == 1 && p.grip < 44.0f) s_pl_bite = 2;
    else if (s_pl_bite == 2 && p.grip > 46.0f) s_pl_bite = 0;
    if (s_pl_sq && s_pl_bite == 2 && p.grip < 44.0f) {
        const float k = p.grip < 36.0f ? 1.0f : (44.0f - p.grip) / 8.0f;
        p.grip -= 14.0f * k;
        if (p.grip < ARM6_GRIP_MIN) p.grip = ARM6_GRIP_MIN;
        mA = s_pl_mA;
    }
    const int e = go_f(&p, 2 * PA_STREAM_MS, PA_P_STREAM, mA, NAN);
    if (e) { s_demo_err = e; s_demo = -1; ESP_LOGW(TAG, "teach: stopped at %.1f s: %s", (double)(s_pl_i * REC_DT), arm6_err_text(e)); return; }
    s_pl_i += s_pl_step;
}

static void demo_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(PA_STREAM_MS));
        if (s_rec_on) { rec_tick(); continue; }
        const int d = s_demo;
        if (d < 0) continue;
        if (d == DEMO_RL) { rl_tick(); continue; }
        if (d == DEMO_THROW) { th_tick(); continue; }
        if (d == DEMO_PLAY) { play_tick(); continue; }
        const float t = (float)(esp_timer_get_time() - s_demo_t0) / 1e6f;
        if (t < 0.0f) continue;                                   /* still going to the start pose */
        arm6_pose_t p;
        ad_eval(d, t, &p);
        int mA = 0;
        if (ad_holding(d, t)) {                   /* it bit something: aim 14 deg tighter, squeeze (as the pick) */
            p.grip = p.grip - AD_RL_TIGHTER < ARM6_GRIP_MIN ? ARM6_GRIP_MIN : p.grip - AD_RL_TIGHTER;
            mA = s_rl_mA;
        }
        /* taught by hand (Chomp & toss): its poses go where you showed them - the floor model is not checked */
        const int e = go_f(&p, 2 * PA_STREAM_MS, PA_P_STREAM, mA, ad_taught(d) ? NAN : floor_z());
        if (e) { s_demo_err = e; s_demo = -1; ESP_LOGW(TAG, "demo %s stopped at %.2f s: %s", AD_NAMES[d], (double)t, arm6_err_text(e)); continue; }
        if (t > ad_length(d)) {
            s_demo = -1;
            go_f(&p, 2 * PA_STREAM_MS, PA_P_STREAM, 0, NAN);          /* no squeeze left on */
            if (d == AD_NOODLE) go(&ARM6_POSE_HOME, 1300);          /* the noodle ends where it started: fold away */
            ESP_LOGI(TAG, "demo %s done", AD_NAMES[d]);
        }
    }
}

static esp_err_t err_json(httpd_req_t *r, int e)
{
    char b[96];
    snprintf(b, sizeof b, "{\"ok\":%s,\"why\":\"%s\"}", e ? "false" : "true", arm6_err_text(e));
    return send_json(r, b);
}

static esp_err_t h_index(httpd_req_t *r)
{
    httpd_resp_set_type(r, "text/html");
    return httpd_resp_send(r, solo_html_start, solo_html_end - solo_html_start - 1);
}

static char s_js[2048];
static esp_err_t h_state(httpd_req_t *r)
{
    pa_state_t s = { 0 };
    pa_cal_t c = { 0 };
    ctrl_fill_state(&s);
    ctrl_fill_cal(&c);
    const arm6_pose_t *t = &s_target;
    char msg[64];
    snprintf(msg, sizeof msg, "%s", ctrl_msg());
    for (char *p = msg; *p; p++) if (*p == '"' || *p == '\\') *p = '\'';
    snprintf(s_js, sizeof s_js,
             "{\"ssid\":\"%s\",\"router\":\"%s\",\"router_ip\":\"%s\",\"cn\":[%d,%d],\"dog\":%d,\"on_dog\":%d,\"floor\":%.1f,\"mode\":%d,\"cal\":%d,\"fault\":%d,\"fault_motor\":%d,"
             "\"boards\":%d,\"limit\":\"%s\",\"msg\":\"%s\","
             "\"meas\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],\"motor\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],"
             "\"mA\":[%d,%d,%d,%d,%d,%d],\"temp\":[%d,%d,%d,%d,%d,%d],\"target\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],"
             "\"calib\":{\"map\":[%d,%d,%d,%d,%d,%d],\"sign\":[%d,%d,%d,%d,%d,%d],\"zero\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f],"
             "\"cur\":%d,\"grip\":%d,\"speed\":%d},\"demo\":\"%s\",\"demo_err\":\"%s\",\"demo_step\":\"%s\",\"rl_meas\":%.1f,\"rl_clear\":%.0f,\"rec\":%d,\"rec_s\":%.2f,\"play_s\":%.2f,\"grip_ma\":%d}",
             s_ssid, s_sta_ssid, s_sta_ip, bus6_cn(0), bus6_cn(1), link_paired(), s_on_dog, floor_z(), s.mode, s.calibrated, s.fault, s.fault_motor, s.boards_ok,
             s.limit_err ? arm6_err_text(s.limit_err) : "", msg,
             pa_f100(s.meas[0]), pa_f100(s.meas[1]), pa_f100(s.meas[2]), pa_f100(s.meas[3]), pa_f100(s.meas[4]), pa_f100(s.meas[5]),
             s.motor[0] / 10.0f, s.motor[1] / 10.0f, s.motor[2] / 10.0f, s.motor[3] / 10.0f, s.motor[4] / 10.0f, s.motor[5] / 10.0f,
             s.mA[0], s.mA[1], s.mA[2], s.mA[3], s.mA[4], s.mA[5],
             s.tempC[0], s.tempC[1], s.tempC[2], s.tempC[3], s.tempC[4], s.tempC[5],
             t->yaw, t->sh, t->flex, t->roll, t->pitch, t->grip,
             c.map[0], c.map[1], c.map[2], c.map[3], c.map[4], c.map[5], c.sign[0], c.sign[1], c.sign[2], c.sign[3], c.sign[4], c.sign[5],
             c.zero[0] / 10.0f, c.zero[1] / 10.0f, c.zero[2] / 10.0f, c.zero[3] / 10.0f, c.zero[4] / 10.0f, c.zero[5] / 10.0f,
             c.cur_mA, c.grip_mA, c.speed_pct, s_demo == DEMO_RL ? "rl" : s_demo == DEMO_THROW ? "throw" : s_demo == DEMO_PLAY ? "play" : s_demo >= 0 ? AD_NAMES[s_demo] : "",
             s_demo_err ? arm6_err_text(s_demo_err) : "", s_demo == DEMO_RL ? AD_RL_TEXT[s_rl_high][s_rl_step] : s_demo == DEMO_THROW ? AD_TH_TEXT[s_th_step] : "", (double)s_rl_meas, (double)s_rl_clear, s_rec_on, (double)(s_rec_n * REC_DT),
             s_demo == DEMO_PLAY ? (double)(s_pl_i * REC_DT) : 0.0, s_rl_mA);
    return send_json(r, s_js);
}

/* the recording as CSV (GET), or a new one (POST, the same CSV: t_ms,yaw,sh,flex,roll,pitch,grip; 20 ms apart) */
static esp_err_t h_rec_get(httpd_req_t *r)
{
    httpd_resp_set_type(r, "text/csv");
    httpd_resp_set_hdr(r, "Content-Disposition", "attachment; filename=\"pupperarm_teach.csv\"");
    char b[1024]; int k = snprintf(b, sizeof b, "# pupperarm arm2 teach recording: every 20 ms, user angles in deg (arm6_kin); squeeze (optional): 1 = holding something\nt_ms,yaw,sh,flex,roll,pitch,grip,squeeze\n");
    const int n = s_rec_n;
    for (int i = 0; i < n; i++) {
        if (k > (int)sizeof b - 80) { httpd_resp_send_chunk(r, b, k); k = 0; }
        k += snprintf(b + k, sizeof b - k, "%d,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f", i * PA_STREAM_MS, s_rec[i][0] / 10.0, s_rec[i][1] / 10.0,
                      s_rec[i][2] / 10.0, s_rec[i][3] / 10.0, s_rec[i][4] / 10.0, s_rec[i][5] / 10.0);
        k += s_rec_sq[i] >= 0 ? snprintf(b + k, sizeof b - k, ",%d\n", s_rec_sq[i]) : snprintf(b + k, sizeof b - k, ",\n");
    }
    if (k) httpd_resp_send_chunk(r, b, k);
    return httpd_resp_send_chunk(r, NULL, 0);
}

static esp_err_t h_rec_post(httpd_req_t *r)
{
    demo_stop(); play_stop();
    char buf[512], line[128]; int ll = 0, n = 0, left = r->content_len;
    while (left > 0) {
        const int got = httpd_req_recv(r, buf, left < (int)sizeof buf ? left : (int)sizeof buf);
        if (got <= 0) { if (got == HTTPD_SOCK_ERR_TIMEOUT) continue; return send_json(r, "{\"ok\":false,\"why\":\"upload broke off\"}"); }
        left -= got;
        for (int i = 0; i < got; i++) {
            const char ch = buf[i];
            if (ch != '\n' && ll < (int)sizeof line - 1) { line[ll++] = ch; continue; }
            line[ll] = 0; ll = 0;
            float v[8]; const int m = sscanf(line, "%f,%f,%f,%f,%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7]);
            if (m >= 7 && n < REC_MAX) {               /* t_ms,yaw,sh,flex,roll,pitch,grip[,squeeze] */
                for (int j = 0; j < 6; j++) s_rec[n][j] = (int16_t)lroundf(v[1 + j] * 10.0f);
                s_rec_sq[n] = m == 8 ? (v[7] > 0.5f ? 1 : 0) : -1;
                n++;
            }
        }
    }
    s_rec_n = n;
    ESP_LOGI(TAG, "teach: uploaded %d samples (%.1f s)", n, (double)(n * REC_DT));
    char b[96]; snprintf(b, sizeof b, "{\"ok\":%s,\"n\":%d,\"why\":\"%s\"}", n >= 10 ? "true" : "false", n, n >= 10 ? "" : "no lines like t_ms,yaw,sh,flex,roll,pitch,grip");
    return send_json(r, b);
}

static esp_err_t h_favicon(httpd_req_t *r)
{
    httpd_resp_set_status(r, "204 No Content");
    return httpd_resp_send(r, NULL, 0);
}

static esp_err_t h_pose(httpd_req_t *r)
{
    q_load(r);
    demo_stop();
    const arm6_pose_t *t = &s_target;
    arm6_pose_t p = { q_f("yaw", t->yaw), q_f("sh", t->sh), q_f("flex", t->flex), q_f("roll", t->roll),
                      q_f("pitch", t->pitch), q_f("grip", t->grip) };
    return err_json(r, go(&p, q_i("ms", 600)));
}

static esp_err_t h_xyz(httpd_req_t *r)
{
    q_load(r);
    demo_stop();
    arm6_pose_t p;
    int e = arm6_ik_auto(q_f("x", 150), q_f("y", -22), q_f("z", 60), q_f("down", 30), q_f("grip", 30), floor_z(), &p);
    if (!e) e = go(&p, q_i("ms", 600));
    char b[200];
    snprintf(b, sizeof b, "{\"ok\":%s,\"why\":\"%s\",\"pose\":[%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]}", e ? "false" : "true",
             arm6_err_text(e), p.yaw, p.sh, p.flex, p.roll, p.pitch, p.grip);
    return send_json(r, b);
}

static esp_err_t h_cmd(httpd_req_t *r)
{
    q_load(r);
    char c[16] = "", v[16] = "";
    q_str("c", c, sizeof c);
    if (!strcmp(c, "rec")) { rec_start(); return err_json(r, s_demo_err); }                  /* teach by hand */
    if (!strcmp(c, "recstop")) { rec_stop(); return ok(r); }
    if (!strcmp(c, "play")) { play_start(q_f("speed", 1.0f), q_i("smooth", 2), q_i("sq", 1), q_i("ma", 750)); return err_json(r, s_demo_err); }
    if (!strcmp(c, "demo")) {                   /* the smooth demos: c=demo&n=bite|noodle; right -> left: n=rl&h=30&ma=750 */
        q_str("n", v, sizeof v);
        if (!strcmp(v, "throw")) { th_start(q_f("raise", 40.0f), q_f("h", 30.0f), q_i("ma", AD_RL_SQUEEZE_MA), q_f("dh", ARM6_STAND_HEIGHT), q_i("later", 0)); return err_json(r, s_demo_err); }
        if (!strcmp(v, "rl")) { rl_start(q_f("h", 30.0f), q_i("ma", AD_RL_SQUEEZE_MA), q_f("dh", ARM6_STAND_HEIGHT), q_i("high", 1)); return err_json(r, s_demo_err); }
        for (int d = 0; d < AD_N; d++) if (!strcmp(v, AD_NAMES[d])) { demo_start(d); return err_json(r, s_demo_err); }
        return send_json(r, "{\"ok\":false,\"why\":\"unknown demo\"}");
    }
    if (!strcmp(c, "grip")) {                   /* grip strength while holding (mA), live: the demos, Right -> left, playback */
        const int ma = q_i("ma", AD_RL_SQUEEZE_MA);
        s_rl_mA = s_pl_mA = ma < 200 ? 200 : ma > 1200 ? 1200 : ma;
        ESP_LOGI(TAG, "grip strength %d mA", s_rl_mA);
        return ok(r);
    }
    if (strcmp(c, "mount") && strcmp(c, "current") && strcmp(c, "speed")) demo_stop();   /* anything else stops it */
    if (!strcmp(c, "demostop")) return ok(r);
    if (!strcmp(c, "enable")) cmd(PA_C_ENABLE, 0, 0, 0);
    else if (!strcmp(c, "limp")) cmd(PA_C_LIMP, 0, 0, 0);
    else if (!strcmp(c, "hold")) cmd(PA_C_HOLD, 0, 0, 0);
    else if (!strcmp(c, "stop")) cmd(PA_C_STOP, 0, 0, 0);
    else if (!strcmp(c, "home")) return err_json(r, go(&ARM6_POSE_HOME, 1200));
    else if (!strcmp(c, "carry")) return err_json(r, go(&ARM6_POSE_CARRY, 1200));
    else if (!strcmp(c, "ref")) return err_json(r, go(&ARM6_POSE_REF, 1500));
    else if (!strcmp(c, "step")) return err_json(r, go(&ARM6_POSE_STEP, 1200));
    else if (!strcmp(c, "mount")) s_on_dog = q_i("dog", 0) ? 1 : 0;
    else if (!strcmp(c, "jogm")) cmd(PA_C_JOG_MOTOR, q_i("m", 0), 0, q_f("d", 0));
    else if (!strcmp(c, "jogj")) cmd(PA_C_JOG_JOINT, q_i("j", 0), 0, q_f("d", 0));
    else if (!strcmp(c, "swap")) cmd(PA_C_SWAP_MODULES, 0, 0, 0);
    else if (!strcmp(c, "to")) cmd(PA_C_MOTOR_TO, q_i("m", 0), 0, q_f("v", 155));
    else if (!strcmp(c, "wiggle")) cmd(PA_C_WIGGLE, q_i("m", 0), 0, 0);
    else if (!strcmp(c, "flip")) cmd(PA_C_FLIP, q_i("j", 0), 0, 0);
    else if (!strcmp(c, "zero")) cmd(PA_C_SET_ZERO, 0, 0, 0);
    else if (!strcmp(c, "zeroone")) cmd(PA_C_SET_ZERO_ONE, q_i("j", 0), 0, 0);
    else if (!strcmp(c, "reset")) cmd(PA_C_RESET_CAL, 0, 0, 0);
    else if (!strcmp(c, "current")) cmd(PA_C_SET_CURRENT, q_i("a", 0), q_i("g", 0), 0);
    else if (!strcmp(c, "speed")) cmd(PA_C_SPEED, q_i("p", 100), 0, 0);
    else if (!strcmp(c, "map") && q_str("v", v, sizeof v) && strlen(v) == 6) {
        pa_cmd_t k = { 0 };
        k.h.magic = PA_MAGIC; k.h.version = PA_VERSION; k.h.type = PA_T_CMD; k.h.group = PA_GROUP;
        k.cmd = PA_C_SET_MAP;
        for (int i = 0; i < 6; i++) k.b[i] = (uint8_t)(v[i] - '0');
        ctrl_cmd(&k);
    } else return send_json(r, "{\"ok\":false,\"why\":\"unknown command\"}");
    return ok(r);
}

void solo_start(void)
{
    if (s_on) return;
    s_on = 1;
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(s_ssid, sizeof s_ssid, "pupperarm-arm-%02X%02X", mac[4], mac[5]);
    wifi_config_t ap = { 0 };
    strncpy((char *)ap.ap.ssid, s_ssid, sizeof ap.ap.ssid);
    ap.ap.ssid_len = (uint8_t)strlen(s_ssid);
    strncpy((char *)ap.ap.password, SOLO_PASS, sizeof ap.ap.password);
    ap.ap.channel = PA_WIFI_CHANNEL;           /* the dog's channel: it can still pair with us later */
    ap.ap.max_connection = 3;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
    esp_wifi_set_mode(WIFI_MODE_APSTA);
    esp_wifi_set_config(WIFI_IF_AP, &ap);
    esp_wifi_set_channel(PA_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_ps(WIFI_PS_NONE);

    /* the router too (Mangdang), like the dog: then everything moves to the router's channel */
    nvs_str("wifi_sta", "ssid", s_sta_ssid, sizeof s_sta_ssid, ROUTER_SSID);
    nvs_str("wifi_sta", "password", s_sta_pass, sizeof s_sta_pass, ROUTER_PASS);
    if (s_sta_ssid[0]) {
        esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, on_event, NULL);
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL);
        wifi_config_t sta = { 0 };
        strncpy((char *)sta.sta.ssid, s_sta_ssid, sizeof sta.sta.ssid - 1);
        strncpy((char *)sta.sta.password, s_sta_pass, sizeof sta.sta.password - 1);
        sta.sta.threshold.authmode = s_sta_pass[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
        esp_wifi_set_config(WIFI_IF_STA, &sta);
        s_sta_state = 1; s_sta_tries = 0;
        esp_wifi_connect();
    }

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.stack_size = 6144;
    cfg.max_uri_handlers = 12;
    cfg.lru_purge_enable = true;
    cfg.core_id = 0;
    httpd_handle_t srv = NULL;
    if (httpd_start(&srv, &cfg) != ESP_OK) { ESP_LOGE(TAG, "web server did not start"); return; }
    const struct { const char *uri; esp_err_t (*fn)(httpd_req_t *); } H[] = {
        { "/", h_index }, { "/api/state", h_state }, { "/api/pose", h_pose }, { "/api/xyz", h_xyz }, { "/api/cmd", h_cmd }, { "/favicon.ico", h_favicon },
        { "/api/rec", h_rec_get },
    };
    for (unsigned i = 0; i < sizeof H / sizeof H[0]; i++) {
        httpd_uri_t u = { .uri = H[i].uri, .method = HTTP_GET, .handler = H[i].fn };
        httpd_register_uri_handler(srv, &u);
    }
    { httpd_uri_t u = { .uri = "/api/rec", .method = HTTP_POST, .handler = h_rec_post }; httpd_register_uri_handler(srv, &u); }
    xTaskCreatePinnedToCore(demo_task, "demo", 3072, NULL, 10, NULL, 1);
    ESP_LOGI(TAG, "arm-only mode: join \"%s\" (password \"%s\"), open http://192.168.4.1 - or on router \"%s\" the address it prints",
             s_ssid, SOLO_PASS, s_sta_ssid[0] ? s_sta_ssid : "(none)");
}

int solo_on(void) { return s_on; }
int solo_router_busy(void) { return s_sta_state != 0; }
const char *solo_router_ip(void) { return s_sta_ip; }
int solo_clients(void)
{
    wifi_sta_list_t l;
    return s_on && esp_wifi_ap_get_sta_list(&l) == ESP_OK ? l.num : 0;
}
const char *solo_ssid(void) { return s_ssid; }
