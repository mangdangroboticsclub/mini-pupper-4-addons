/* arm.h - the dog's side of the arm: the ESP-NOW link (master) and the arm's motion.
 *
 * The dog decides every pose (it knows its own body, height and the floor); the arm board only follows, through
 * its own limits. arm_go() checks a pose against the arm's limits, the dog's keep-out and the floor first.          */
#ifndef ARM_H
#define ARM_H
#include <stdbool.h>
#include <stdint.h>
#include "arm6_kin.h"
#include "arm_link.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int      online;          /* a STATE came in the last second                         */
    int      paired;          /* the arm answered our HELLO                              */
    uint8_t  mac[6];
    float    rtt_ms;          /* round trip dog -> arm -> dog, smoothed                   */
    float    rtt_min_ms, rtt_max_ms;
    uint32_t tx, tx_fail;     /* packets sent / esp_now_send failed                       */
    uint32_t states;          /* STATE packets received                                   */
    uint16_t arm_rx_ok, arm_rx_lost;   /* as the arm counts our packets                   */
    int      rssi_dog;        /* the arm's packets, as the dog hears them                  */
    pa_state_t st;            /* the arm's last STATE                                     */
    pa_cal_t   cal;           /* its calibration (valid once cal_valid)                   */
    int      cal_valid;
    uint32_t age_ms;          /* since the last STATE                                     */
} arm_status_t;

void arm_start(void);                     /* after the Wi-Fi is up */
void arm_status(arm_status_t *s);

/* motion. floor_z: the floor in the body frame now (arm6_floor_z(height)) - every target is checked against it */
void arm_set_floor(float floor_z);
int  arm_go(const arm6_pose_t *p, int move_ms);          /* 0 = sent, else ARM6_E_* (not sent)               */
int  arm_go_xyz(float x, float y, float z, float down, float grip, int move_ms, arm6_pose_t *used);
void arm_stream(const arm6_pose_t *p);                   /* 50 Hz streaming (no check beyond the joint limits) */
void arm_grip_current(int mA);                           /* finger squeeze for the next poses, 0 = the arm's own */
void arm_hold_grip(float grip);                          /* holding: "shut" poses use this opening instead, 0 = off */
const arm6_pose_t *arm_target(void);                     /* the last pose sent                               */

/* keyframe animations on the arm alone (show-off while walking); they loop until arm_anim_stop() */
typedef struct { uint16_t ms; arm6_pose_t p; } arm_key_t;
void arm_anim_play(const arm_key_t *keys, int n, int loop);
void arm_anim_stop(void);
int  arm_anim_busy(void);
void arm_tick(void);                                     /* from the motion task, every tick                  */

/* commands (pa_cmd_t) */
void arm_cmd(uint8_t cmd, int i0, int i1, float f0);
void arm_cmd_map(const uint8_t map[6]);

#ifdef __cplusplus
}
#endif
#endif
