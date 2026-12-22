/* arm.c - see arm.h */
#include "arm.h"
#include "net.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"

#define TAG "ARMLINK"
#define HEARTBEAT_MS 200            /* no new pose for this long: send the last one again (keeps the link alive) */

static const uint8_t BCAST[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };

typedef struct { uint8_t mac[6]; int8_t rssi; uint8_t len; uint8_t data[250]; } rx_t;

static QueueHandle_t s_q;
static portMUX_TYPE  s_mux = portMUX_INITIALIZER_UNLOCKED;
static arm_status_t  s_st;
static int64_t       s_last_state_us, s_last_tx_us;
static uint16_t      s_seq;
static arm6_pose_t   s_target = { 0.0f, 100.0f, 105.0f, 90.0f, 80.0f, 10.0f };
static int           s_target_valid;
static float         s_floor = ARM6_FLOOR_STAND;
static int           s_grip_mA;
static float         s_hold_grip;          /* holding something: "fully shut" poses are sent with this opening */

/* a pose that asks for the hand fully shut, while holding: just a little tighter than where the fingers stopped,
 * so they keep squeezing (current-capped) without being driven hard into a stall */
static arm6_pose_t holding(const arm6_pose_t *p)
{
    arm6_pose_t q = *p;
    if (s_hold_grip > 0.0f && q.grip <= ARM6_GRIP_MIN + 0.5f) q.grip = s_hold_grip;
    return q;
}

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void hdr(pa_hdr_t *h, uint8_t type)
{
    h->magic = PA_MAGIC; h->version = PA_VERSION; h->type = type; h->group = PA_GROUP; h->seq = ++s_seq; h->t_ms = now_ms();
}

static void send_arm(const void *p, size_t n)
{
    if (!s_st.paired) return;
    const esp_err_t e = esp_now_send(s_st.mac, (const uint8_t *)p, n);
    s_st.tx++;
    if (e != ESP_OK) s_st.tx_fail++;
    s_last_tx_us = esp_timer_get_time();
}

static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (len < (int)sizeof(pa_hdr_t) || len > 250) return;
    const pa_hdr_t *h = (const pa_hdr_t *)data;
    if (h->magic != PA_MAGIC || h->version != PA_VERSION || h->group != PA_GROUP) return;
    rx_t r;
    memcpy(r.mac, info->src_addr, 6);
    r.rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : 0;
    r.len = (uint8_t)len;
    memcpy(r.data, data, len);
    xQueueSend(s_q, &r, 0);
}

static void add_peer(const uint8_t mac[6])
{
    if (esp_now_is_peer_exist(mac)) return;
    esp_now_peer_info_t p = { 0 };
    memcpy(p.peer_addr, mac, 6);
    p.channel = 0;
    p.ifidx = WIFI_IF_AP;
    p.encrypt = false;
    esp_now_add_peer(&p);
}

static void handle(const rx_t *r)
{
    const pa_hdr_t *h = (const pa_hdr_t *)r->data;
    if (h->type == PA_T_HELLO_ACK) {
        if (s_st.paired && memcmp(r->mac, s_st.mac, 6)) return;      /* a second arm: ignore it */
        if (!s_st.paired) {
            add_peer(r->mac);
            taskENTER_CRITICAL(&s_mux); memcpy(s_st.mac, r->mac, 6); s_st.paired = 1; taskEXIT_CRITICAL(&s_mux);
            ESP_LOGI(TAG, "arm " MACSTR " paired", MAC2STR(r->mac));
            pa_cmd_t c = { 0 }; hdr(&c.h, PA_T_CMD); c.cmd = PA_C_GET_CAL; send_arm(&c, sizeof c);
        }
        return;
    }
    if (!s_st.paired || memcmp(r->mac, s_st.mac, 6)) return;
    if (h->type == PA_T_STATE && r->len >= sizeof(pa_state_t)) {
        const pa_state_t *st = (const pa_state_t *)r->data;
        taskENTER_CRITICAL(&s_mux);
        s_st.st = *st; s_st.states++; s_st.rssi_dog = r->rssi;
        s_st.arm_rx_ok = st->rx_ok; s_st.arm_rx_lost = st->rx_lost;
        taskEXIT_CRITICAL(&s_mux);
        s_last_state_us = esp_timer_get_time();
    } else if (h->type == PA_T_PONG && r->len >= sizeof(pa_ping_t)) {
        const float rtt = (float)(uint32_t)(now_ms() - ((const pa_ping_t *)r->data)->echo_t_ms);
        if (rtt >= 0.0f && rtt < 1000.0f) {
            taskENTER_CRITICAL(&s_mux);
            s_st.rtt_ms = s_st.rtt_ms > 0.0f ? 0.8f * s_st.rtt_ms + 0.2f * rtt : rtt;
            if (s_st.rtt_min_ms <= 0.0f || rtt < s_st.rtt_min_ms) s_st.rtt_min_ms = rtt;
            if (rtt > s_st.rtt_max_ms) s_st.rtt_max_ms = rtt;
            taskEXIT_CRITICAL(&s_mux);
        }
    } else if (h->type == PA_T_CAL && r->len >= sizeof(pa_cal_t)) {
        taskENTER_CRITICAL(&s_mux); s_st.cal = *(const pa_cal_t *)r->data; s_st.cal_valid = 1; taskEXIT_CRITICAL(&s_mux);
    }
}

static void send_pose(const arm6_pose_t *p, int move_ms, uint8_t flags)
{
    pa_pose_t m = { 0 };
    hdr(&m.h, PA_T_POSE);
    const float *v = &p->yaw;
    for (int k = 0; k < 6; k++) m.pose[k] = pa_d100(v[k]);
    m.move_ms = (uint16_t)(move_ms < 0 ? 0 : move_ms > 20000 ? 20000 : move_ms);
    m.flags = flags;
    m.grip_mA = (uint8_t)(s_grip_mA / 10 > 255 ? 255 : s_grip_mA / 10);
    send_arm(&m, sizeof m);
}

/* ---- animations ---- */
static const arm_key_t *s_an;
static int s_an_n, s_an_i, s_an_loop;
static int64_t s_an_next_us;

void arm_anim_play(const arm_key_t *keys, int n, int loop)
{
    s_an = keys; s_an_n = n; s_an_i = 0; s_an_loop = loop; s_an_next_us = 0;
}
void arm_anim_stop(void) { s_an = NULL; }
int  arm_anim_busy(void) { return s_an != NULL; }

void arm_tick(void)
{
    const int64_t t = esp_timer_get_time();
    if (s_an && t >= s_an_next_us) {
        if (s_an_i >= s_an_n) {
            if (s_an_loop) s_an_i = 0;
            else s_an = NULL;
        }
        if (s_an) {
            const arm_key_t *k = &s_an[s_an_i++];
            arm_go(&k->p, k->ms);
            s_an_next_us = t + (int64_t)k->ms * 1000;
        }
    }
    if (s_st.paired && s_target_valid && t - s_last_tx_us > HEARTBEAT_MS * 1000) send_pose(&s_target, 300, 0);
}

static void task(void *arg)
{
    (void)arg;
    int64_t t_hello = 0, t_ping = 0;
    rx_t r;
    for (;;) {
        if (xQueueReceive(s_q, &r, pdMS_TO_TICKS(10)) == pdTRUE) {
            handle(&r);
            while (xQueueReceive(s_q, &r, 0) == pdTRUE) handle(&r);
        }
        const int64_t t = esp_timer_get_time();
        const int online = s_last_state_us && t - s_last_state_us < 1000000;
        if (s_st.paired && s_last_state_us && t - s_last_state_us > 3000000) {     /* gone for 3 s: pair again */
            ESP_LOGW(TAG, "arm silent for 3 s - pairing again");
            if (esp_now_is_peer_exist(s_st.mac)) esp_now_del_peer(s_st.mac);
            taskENTER_CRITICAL(&s_mux); s_st.paired = 0; taskEXIT_CRITICAL(&s_mux);
            s_last_state_us = 0;
        }
        s_st.online = online;
        s_st.age_ms = s_last_state_us ? (uint32_t)((t - s_last_state_us) / 1000) : 0xFFFFFFFFu;
        if (s_st.paired && t - t_ping > 500000) {              /* round-trip time, twice a second */
            t_ping = t;
            pa_ping_t p = { 0 };
            hdr(&p.h, PA_T_PING);
            send_arm(&p, sizeof p);
        }
        if (t - t_hello > (int64_t)(online ? PA_HELLO_SLOW_MS : PA_HELLO_FAST_MS) * 1000) {
            t_hello = t;
            pa_hello_t h = { 0 };
            hdr(&h.h, PA_T_HELLO);
            h.channel = (uint8_t)net_channel();     /* the router's channel once the dog joined one */
            strncpy(h.name, "pupperarm dog", sizeof h.name - 1);
            esp_now_send(BCAST, (const uint8_t *)&h, sizeof h);
        }
    }
}

void arm_start(void)
{
    s_q = xQueueCreate(16, sizeof(rx_t));
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_recv));
    add_peer(BCAST);
    xTaskCreatePinnedToCore(task, "armlink", 5120, NULL, 18, NULL, 0);
    ESP_LOGI(TAG, "ESP-NOW up on channel %d, saying HELLO", net_channel());
}

void arm_status(arm_status_t *s) { taskENTER_CRITICAL(&s_mux); *s = s_st; taskEXIT_CRITICAL(&s_mux); }
void arm_set_floor(float z) { s_floor = z; }
void arm_grip_current(int mA) { s_grip_mA = mA < 0 ? 0 : mA > 1500 ? 1500 : mA; }
const arm6_pose_t *arm_target(void) { return &s_target; }

int arm_go(const arm6_pose_t *p0, int move_ms)
{
    const arm6_pose_t q = holding(p0), *p = &q;
    const int e = arm6_check(p, s_floor);
    if (e) return e;
    s_target = *p; s_target_valid = 1;
    send_pose(p, move_ms, 0);
    return 0;
}

void arm_hold_grip(float g) { s_hold_grip = g > ARM6_GRIP_MIN ? (g < ARM6_GRIP_MAX ? g : ARM6_GRIP_MAX) : (g > 0.0f ? ARM6_GRIP_MIN : 0.0f); }

int arm_go_xyz(float x, float y, float z, float down, float grip, int move_ms, arm6_pose_t *used)
{
    arm6_pose_t p;
    const int e = arm6_ik_auto(x, y, z, down, grip, s_floor, &p);
    if (used) *used = p;
    if (e) return e;
    return arm_go(&p, move_ms);
}

void arm_stream(const arm6_pose_t *p)
{
    arm6_pose_t q = holding(p);
    arm6_clamp(&q);
    if (arm6_check(&q, s_floor)) return;           /* a stream point that would hit something is skipped */
    s_target = q; s_target_valid = 1;
    send_pose(&q, 2 * PA_STREAM_MS, PA_P_STREAM);
}

void arm_cmd(uint8_t cmd, int i0, int i1, float f0)
{
    pa_cmd_t c = { 0 };
    hdr(&c.h, PA_T_CMD);
    c.cmd = cmd; c.i0 = (int16_t)i0; c.i1 = (int16_t)i1; c.f0 = f0;
    send_arm(&c, sizeof c);
    if (cmd == PA_C_ENABLE) s_target_valid = 0;    /* the arm holds where it is until the next pose */
}

void arm_cmd_map(const uint8_t map[6])
{
    pa_cmd_t c = { 0 };
    hdr(&c.h, PA_T_CMD);
    c.cmd = PA_C_SET_MAP;
    memcpy(c.b, map, 6);
    send_arm(&c, sizeof c);
}
