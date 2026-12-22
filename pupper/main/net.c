/* net.c - see net.h */
#include "net.h"
#include "arm_link.h"

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "nvs.h"

#define TAG "NET"
#define STA_RETRIES 5            /* then give up: every reconnect scans all channels, which interrupts ESP-NOW */

static char s_ssid[33];
static char s_sta_ssid[33], s_sta_pass[65], s_sta_ip[16];
static volatile int s_clients, s_retries;

/* same NVS layout as minipupperesp (and the MangDang firmware): "wifi_sta" / "ssid", "password" */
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
    if (base == WIFI_EVENT) {
        if (id == WIFI_EVENT_AP_STACONNECTED) s_clients++;
        else if (id == WIFI_EVENT_AP_STADISCONNECTED && s_clients > 0) s_clients--;
        else if (id == WIFI_EVENT_STA_START && s_sta_ssid[0]) esp_wifi_connect();
        else if (id == WIFI_EVENT_STA_DISCONNECTED) {
            s_sta_ip[0] = 0;
            if (s_sta_ssid[0] && s_retries < STA_RETRIES) {
                s_retries++;
                ESP_LOGW(TAG, "router \"%s\": retry %d/%d", s_sta_ssid, s_retries, STA_RETRIES);
                esp_wifi_connect();
            } else if (s_sta_ssid[0] && s_retries == STA_RETRIES) {
                s_retries++;
                ESP_LOGW(TAG, "router \"%s\" not reachable - giving up (hotspot stays at 192.168.4.1)", s_sta_ssid);
            }
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = (const ip_event_got_ip_t *)data;
        snprintf(s_sta_ip, sizeof s_sta_ip, IPSTR, IP2STR(&e->ip_info.ip));
        s_retries = 0;
        uint8_t ch = 0; wifi_second_chan_t sc;
        esp_wifi_get_channel(&ch, &sc);
        nvs_handle_t h;                           /* next boot: look on this channel first (faster, less ESP-NOW gap) */
        if (nvs_open("pupperarm", NVS_READWRITE, &h) == ESP_OK) { nvs_set_u8(h, "rch", ch); nvs_commit(h); nvs_close(h); }
        ESP_LOGI(TAG, "router \"%s\": http://%s (channel %d - the arm follows)", s_sta_ssid, s_sta_ip, ch);
    }
}

void net_start(void)
{
    nvs_str("wifi_sta", "ssid", s_sta_ssid, sizeof s_sta_ssid, NET_ROUTER_SSID);
    nvs_str("wifi_sta", "password", s_sta_pass, sizeof s_sta_pass, NET_ROUTER_PASS);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(s_ssid, sizeof s_ssid, "pupperarm-%02X%02X", mac[4], mac[5]);
    wifi_config_t ap = { 0 };
    strncpy((char *)ap.ap.ssid, s_ssid, sizeof ap.ap.ssid);
    ap.ap.ssid_len = (uint8_t)strlen(s_ssid);
    strncpy((char *)ap.ap.password, NET_PASS, sizeof ap.ap.password);
    ap.ap.channel = PA_WIFI_CHANNEL;            /* with the router joined, everything moves to the router's channel */
    ap.ap.max_connection = 4;
    ap.ap.authmode = strlen(NET_PASS) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    ap.ap.pmf_cfg.required = false;

    wifi_config_t sta = { 0 };
    strncpy((char *)sta.sta.ssid, s_sta_ssid, sizeof sta.sta.ssid - 1);
    strncpy((char *)sta.sta.password, s_sta_pass, sizeof sta.sta.password - 1);
    sta.sta.threshold.authmode = s_sta_pass[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    nvs_handle_t h; uint8_t rch = 0;
    if (nvs_open("pupperarm", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "rch", &rch); nvs_close(h); }
    if (rch >= 1 && rch <= 13) sta.sta.channel = rch;   /* a hint; it still finds the router elsewhere */

    ESP_ERROR_CHECK(esp_wifi_set_mode(s_sta_ssid[0] ? WIFI_MODE_APSTA : WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap));
    if (s_sta_ssid[0]) ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));          /* lowest latency for ESP-NOW */
    ESP_LOGI(TAG, "hotspot \"%s\" (password \"%s\") at http://192.168.4.1; router \"%s\"", s_ssid, NET_PASS,
             s_sta_ssid[0] ? s_sta_ssid : "(none)");
}

const char *net_ssid(void) { return s_ssid; }
int net_clients(void) { return s_clients; }
const char *net_router_ssid(void) { return s_sta_ssid; }
const char *net_router_ip(void) { return s_sta_ip; }
int net_channel(void)
{
    uint8_t ch = PA_WIFI_CHANNEL; wifi_second_chan_t sc;
    if (esp_wifi_get_channel(&ch, &sc) != ESP_OK) ch = PA_WIFI_CHANNEL;
    return ch;
}

void net_set_router(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    if (nvs_open("wifi_sta", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_str(h, "ssid", ssid);
        if (pass) nvs_set_str(h, "password", pass);
        nvs_commit(h); nvs_close(h);
    }
    if (nvs_open("pupperarm", NVS_READWRITE, &h) == ESP_OK) { nvs_erase_key(h, "rch"); nvs_commit(h); nvs_close(h); }
    ESP_LOGI(TAG, "router set to \"%s\" - restarting", ssid);
    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_restart();
}
