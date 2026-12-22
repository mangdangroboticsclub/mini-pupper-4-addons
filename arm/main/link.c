/* link.c - see link.h */
#include "link.h"
#include "ctrl.h"
#include "arm_link.h"

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "face_gif.h"
#include "solo.h"

#define TAG "LINK"
#define ARM_NAME "pupperarm-6"
#define SOLO_AFTER_MS 8000    /* no dog by then: arm-only mode (solo.h), own hotspot + page */
#define HOP_MS   260          /* per channel while searching (the dog says HELLO every 200 ms) */

typedef struct { uint8_t mac[6]; int8_t rssi; uint8_t len; uint8_t data[250]; } rx_t;

static QueueHandle_t s_q;
static uint8_t  s_dog[6];
static volatile int s_paired, s_channel = PA_WIFI_CHANNEL, s_rssi;
static uint16_t s_seq, s_last_seq;
static uint32_t s_last_t_ms, s_rx_ok, s_rx_lost;
static int64_t  s_last_rx_us;
static int      s_have_seq, s_ever_paired;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void hdr(pa_hdr_t *h, uint8_t type)
{
    h->magic = PA_MAGIC; h->version = PA_VERSION; h->type = type; h->group = PA_GROUP; h->seq = ++s_seq; h->t_ms = now_ms();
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

static void send_to_dog(const void *p, size_t n) { if (s_paired) esp_now_send(s_dog, (const uint8_t *)p, n); }

static void pair(const uint8_t mac[6], int channel)
{
    memcpy(s_dog, mac, 6);
    if (!esp_now_is_peer_exist(mac)) {
        esp_now_peer_info_t peer = { 0 };
        memcpy(peer.peer_addr, mac, 6);
        peer.channel = 0;                      /* the current channel */
        peer.ifidx = WIFI_IF_STA;
        peer.encrypt = false;
        esp_now_add_peer(&peer);
    }
    s_paired = 1; s_ever_paired = 1; s_channel = channel; s_have_seq = 0;
    ESP_LOGI(TAG, "paired with the dog " MACSTR " on channel %d", MAC2STR(mac), channel);
}

static void unpair(void)
{
    if (s_paired && esp_now_is_peer_exist(s_dog)) esp_now_del_peer(s_dog);
    s_paired = 0;
    ctrl_link_lost();
    ESP_LOGW(TAG, "lost the dog - holding the pose, searching");
}

static void handle(const rx_t *r)
{
    const pa_hdr_t *h = (const pa_hdr_t *)r->data;
    if (h->type == PA_T_HELLO && r->len >= sizeof(pa_hello_t)) {
        const pa_hello_t *hl = (const pa_hello_t *)r->data;
        if (s_paired && memcmp(r->mac, s_dog, 6)) return;          /* another dog: ours comes first */
        if (!s_paired) pair(r->mac, hl->channel ? hl->channel : s_channel);
        pa_hello_ack_t a = { 0 };
        hdr(&a.h, PA_T_HELLO_ACK);
        a.fw = 1; a.calibrated = 0;
        pa_state_t st; ctrl_fill_state(&st); a.calibrated = st.calibrated;
        strncpy(a.name, ARM_NAME, sizeof a.name - 1);
        send_to_dog(&a, sizeof a);
    }
    if (!s_paired || memcmp(r->mac, s_dog, 6)) return;
    /* link statistics: a gap in the dog's sequence numbers = lost packets */
    if (s_have_seq) {
        const uint16_t gap = (uint16_t)(h->seq - s_last_seq);
        if (gap > 1 && gap < 1000) s_rx_lost += gap - 1;
    }
    s_have_seq = 1; s_last_seq = h->seq; s_last_t_ms = h->t_ms; s_rx_ok++;
    s_last_rx_us = esp_timer_get_time(); s_rssi = r->rssi;
    if (h->type == PA_T_PING) {                    /* answer at once: the dog measures the round trip */
        pa_ping_t p = { 0 };
        hdr(&p.h, PA_T_PONG);
        p.echo_t_ms = h->t_ms;
        send_to_dog(&p, sizeof p);
        return;
    }
    if (h->type == PA_T_POSE && r->len >= sizeof(pa_pose_t)) ctrl_pose((const pa_pose_t *)r->data);
    else if (h->type == PA_T_CMD && r->len >= sizeof(pa_cmd_t)) ctrl_cmd((const pa_cmd_t *)r->data);
}

static void show(void)
{
    static const char *mode[] = { "limp", "hold", "follow", "STOP" };
    char b[64];
    const int m = ctrl_mode();
    if (s_paired) snprintf(b, sizeof b, "ARM ch%d %ddBm %s", s_channel, s_rssi, m >= 0 && m <= 3 ? mode[m] : "?");
    else if (solo_on() && solo_router_ip()[0]) snprintf(b, sizeof b, "%s  arm %s", solo_router_ip(), m >= 0 && m <= 3 ? mode[m] : "?");
    else if (solo_on()) snprintf(b, sizeof b, "%s  192.168.4.1  %s", solo_ssid(), m >= 0 && m <= 3 ? mode[m] : "?");
    else snprintf(b, sizeof b, "ARM: looking for the dog (ch %d)", s_channel);
    face_gif_set_text(b);
}

static void task(void *arg)
{
    (void)arg;
    static const int order[13] = { PA_WIFI_CHANNEL, 1, 11, 2, 3, 4, 5, 7, 8, 9, 10, 12, 13 };
    int hop = 0;
    int64_t t_hop = 0, t_state = 0, t_show = 0;
    rx_t r;
    for (;;) {
        if (xQueueReceive(s_q, &r, pdMS_TO_TICKS(5)) == pdTRUE) {
            handle(&r);
            while (xQueueReceive(s_q, &r, 0) == pdTRUE) handle(&r);
        }
        const int64_t t = esp_timer_get_time();
        if (!s_paired && !s_ever_paired && !solo_on() && t > (int64_t)SOLO_AFTER_MS * 1000) {
            s_channel = PA_WIFI_CHANNEL;                      /* stay on the dog's channel from now on */
            solo_start();
        }
        if (s_paired) {
            if (t - s_last_rx_us > (int64_t)PA_LINK_LOST_MS * 1000) unpair();
            else if (t - t_state >= (int64_t)PA_STATE_MS * 1000) {
                t_state = t;
                pa_state_t s = { 0 };
                hdr(&s.h, PA_T_STATE);
                ctrl_fill_state(&s);
                s.rssi = (int8_t)s_rssi; s.echo_seq = s_last_seq; s.echo_t_ms = s_last_t_ms;
                s.rx_ok = (uint16_t)s_rx_ok; s.rx_lost = (uint16_t)s_rx_lost;
                send_to_dog(&s, sizeof s);
                if (ctrl_take_cal_dirty()) {
                    pa_cal_t c = { 0 };
                    hdr(&c.h, PA_T_CAL);
                    ctrl_fill_cal(&c);
                    send_to_dog(&c, sizeof c);
                }
            }
        } else if (!solo_on() && t - t_hop > (int64_t)HOP_MS * 1000) {      /* searching: next channel */
            t_hop = t;
            hop = (hop + 1) % 13;
            s_channel = order[hop];
            esp_wifi_set_channel((uint8_t)s_channel, WIFI_SECOND_CHAN_NONE);
        } else if (solo_on() && !solo_router_busy() && solo_clients() == 0) {
            /* arm-only mode, nobody on our hotspot: the dog may be on its router's channel, not 6. Mostly stay on 6
             * (so a phone can join), now and then sweep the other channels for a HELLO.                            */
            const int64_t dwell = s_channel == PA_WIFI_CHANNEL ? 3000000 : (int64_t)HOP_MS * 1000;
            if (t - t_hop > dwell) {
                t_hop = t;
                hop = (hop + 1) % 13;
                s_channel = order[hop];
                esp_wifi_set_channel((uint8_t)s_channel, WIFI_SECOND_CHAN_NONE);
            }
        } else if (solo_on() && !solo_router_busy() && s_channel != PA_WIFI_CHANNEL) {   /* a phone joined: back to 6 */
            s_channel = PA_WIFI_CHANNEL; hop = 0;
            esp_wifi_set_channel(PA_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
        }
        if (t - t_show > 500000) { t_show = t; show(); }
    }
}

void link_start(void)
{
    s_q = xQueueCreate(16, sizeof(rx_t));
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();                      /* for arm-only mode (solo.c): DHCP for the phone */
    esp_netif_create_default_wifi_sta();                     /* arm-only mode joins the router too */
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));          /* lowest latency */
    ESP_ERROR_CHECK(esp_wifi_set_channel(PA_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_recv));
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    ESP_LOGI(TAG, "arm " MACSTR ": looking for the dog (group %08lx), channel %d first", MAC2STR(mac),
             (unsigned long)PA_GROUP, PA_WIFI_CHANNEL);
    xTaskCreatePinnedToCore(task, "link", 6144, NULL, 18, NULL, 0);
}

int link_paired(void) { return s_paired; }
int link_channel(void) { return s_channel; }
int link_rssi(void) { return s_rssi; }
