/* servos.h - the dog's 12 servos: calibration, output, feedback, servo studio.
 *
 * Same conventions as minipupperesp (so the calibration you already saved there is used as is):
 *   NVS namespace "parameter": offset1..offset12 (float blobs, deg), fullrng, guard
 *   servo_write(id, deg): deg is the IK angle + offset[id]; 511 + deg * 10240 / scale on the SCS 0..1023 scale
 *   servo ids: FR 1 2 3, FL 4 5 6, RR 7 8 9, RL 10 11 12 (abduction, hip, knee)                                    */
#ifndef SERVOS_H
#define SERVOS_H
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif

#define SV_CUR_MA      1500     /* current cap while moving (minipupperesp CUR_MAX_MA)          */
#define SV_LIMP_MA     50       /* "limp": so low the legs can be posed by hand (teach mode)     */

void  servos_init(void);                /* nvs_flash_init() first. Loads the calibration, starts the boards. */
void  servos_set_deg(const float ik_deg[13]);   /* IK angles (before offset), index 1..12; held until flushed */
void  servos_flush(void);               /* send (at most every 5 ms) */
void  servos_set_cur(int mA);           /* current cap for all 12 (SV_CUR_MA normally, SV_LIMP_MA = limp) */

float servos_offset(int id);
void  servos_set_offset(int id, float deg);     /* live; not saved */
bool  servos_save_offsets(void);
void  servos_reload_offsets(void);

/* feedback, refreshed by every flush */
float servos_meas_ik_deg(int id);       /* measured angle in IK terms (offset removed) */
float servos_meas_raw_deg(int id);      /* the AT32's raw angle */
int   servos_meas_mA(int id);
float servos_meas_tempC(int id);
float servos_cmd_ik_deg(int id);        /* last commanded IK angle */
float servos_scale_deg(void);           /* the servos' full travel, deg */

#ifdef __cplusplus
}
#endif
#endif
