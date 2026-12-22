/* ctrl.h - the arm's 200 Hz control task.
 *
 * Modes (pa_state_t.mode):
 *   LIMP    motors off; they report their angle. At power-on the arm is limp.
 *   HOLD    motors hold their raw angles. Calibration jogs happen here. Not calibrated yet -> ENABLE lands here.
 *   FOLLOW  follows the POSE packets from the dog, through the limits, minimum-jerk / streamed, speed limited.
 *   STOP    like HOLD, but POSE is ignored until the next ENABLE (emergency stop from the page).
 *
 * Calibration (NVS namespace "arm6", saved on every change):
 *   map[j]   motor 1..6 driving joint J1..J6          default 1 2 3 4 5 6 (base module 1-3, wrist module 4-6)
 *   sign[j]  +1 / -1                                    default +1
 *   zero[j]  the motor's raw angle where the joint angle J = 0                         default 155
 *            Set by holding the arm in the reference pose ARM6_POSE_REF (arm6_kin.h): turned straight forward, upper
 *            arm straight up, forearm level, wrist roll 90 (finger pivot horizontal), fingers straight forward and
 *            closed - then zero = raw - sign * J(reference)
 *   raw motor angle = zero + sign * J
 * Everything here is safe to call from any task: calls only leave a request for the control task.                 */
#ifndef CTRL_H
#define CTRL_H
#include <stdint.h>
#include "arm_link.h"
#ifdef __cplusplus
extern "C" {
#endif

void ctrl_start(void);                    /* after bus6_init() and nvs_flash_init() */
void ctrl_pose(const pa_pose_t *p);       /* a target from the dog */
void ctrl_cmd(const pa_cmd_t *c);         /* a command from the dog */
void ctrl_link_lost(void);                /* the dog went quiet: finish the move, then hold the pose */
void ctrl_fill_state(pa_state_t *s);      /* everything but the header and the link fields */
void ctrl_fill_cal(pa_cal_t *c);
int  ctrl_take_cal_dirty(void);           /* 1 once after a calibration change (the link then sends PA_T_CAL) */
int  ctrl_mode(void);
const char *ctrl_msg(void);               /* the last event, in words (for the log and the screen) */

#ifdef __cplusplus
}
#endif
#endif
