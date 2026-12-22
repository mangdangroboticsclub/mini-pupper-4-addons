/* link.h - the arm board's side of the ESP-NOW link (protocol: common/arm_link.h).
 * Wi-Fi station that never connects; hops channels until it hears the dog's HELLO, pairs, then follows.          */
#ifndef LINK_H
#define LINK_H
#ifdef __cplusplus
extern "C" {
#endif
void link_start(void);            /* after ctrl_start() */
int  link_paired(void);
int  link_channel(void);
int  link_rssi(void);
#ifdef __cplusplus
}
#endif
#endif
