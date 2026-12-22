/* solo.h - arm-only mode: test the arm without the dog.
 *
 * If the arm hears no dog for SOLO_AFTER_MS after power-on (link.c), it makes its own hotspot
 * "pupperarm-arm-XXXX" (password "pupperarm", channel 6) with a page at http://192.168.4.1: enable / limp, joint
 * sliders, IK, demo moves and the whole calibration. It stays on the dog's channel, so a dog switched on later still
 * pairs with it (then both can command the arm: use one page at a time). With no phone on its hotspot it also sweeps
 * the other channels now and then, so it finds a dog that sits on its router's channel.                                          */
#ifndef SOLO_H
#define SOLO_H
#ifdef __cplusplus
extern "C" {
#endif
void solo_start(void);            /* from the link task; once */
int  solo_on(void);
int  solo_clients(void);
int  solo_router_busy(void);      /* joining / joined the router: the radio stays on the router's channel */
const char *solo_router_ip(void);  /* "" until the router gave one */          /* phones on the arm's hotspot */
const char *solo_ssid(void);
#ifdef __cplusplus
}
#endif
#endif
