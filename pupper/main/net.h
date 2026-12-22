/* net.h - the dog's Wi-Fi.
 *
 *   hotspot  "pupperarm-XXXX", password "pupperarm", always at http://192.168.4.1
 *   router   joins "Mangdang" too (like minipupperesp: same NVS "wifi_sta" ssid/password, so a router saved there is
 *            used here), page at the router address shown on the screen. Change it on the page (Link tab).
 *
 * ESP-NOW and the hotspot share the radio's one channel: channel 6 without a router, the router's channel with one.
 * The arm searches all channels for the dog, so it follows. While the dog looks for a missing router the radio scans
 * and the arm link drops for a moment: after STA_RETRIES failures the dog stops trying (until the next restart).     */
#ifndef NET_H
#define NET_H
#ifdef __cplusplus
extern "C" {
#endif
#define NET_PASS        "pupperarm"   /* hotspot: 8+ characters (WPA2); "" = an open hotspot */
#define NET_ROUTER_SSID "Mangdang"    /* the router joined when none is saved; "" = hotspot only */
#define NET_ROUTER_PASS "mangdang"
void net_start(void);             /* after nvs_flash_init(); Wi-Fi ready for ESP-NOW when it returns */
const char *net_ssid(void);       /* the hotspot's name */
int  net_clients(void);
const char *net_router_ssid(void);
const char *net_router_ip(void);  /* "" until the router gave an address */
int  net_channel(void);           /* the radio's channel now (ESP-NOW is on it) */
void net_set_router(const char *ssid, const char *pass);   /* saves, restarts. pass NULL = keep the old one */
#ifdef __cplusplus
}
#endif
#endif
