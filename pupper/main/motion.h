/* motion.h - the dog's motion task (15 ms, the Stanford gait's tick) and everything that moves.
 *
 *   STAND   the four paws planted; the body can be posed (x y z roll pitch yaw)
 *   WALK    the Stanford trot from the joystick (vx, vy mm/s, turn rad/s); stops stepping when the stick is idle
 *   DANCE   a dance: body keyframes + arm keyframes (or the arm locked in space - "chicken head")
 *   PICK    tap-to-pick: turn, walk, crouch, reach, grab, lift (auto, or "assist": you nudge, then Grab)
 *   STUDIO  servo studio: the stand, plus a test angle per servo; offsets can be changed live and saved
 *   LIMP    all 12 servos limp (so low a current they can be posed by hand)
 * The arm moves in every mode (arm.h): show-off animations while walking, IK targets from the page, the dances.     */
#ifndef MOTION_H
#define MOTION_H
#include <stdbool.h>
#include "arm6_kin.h"
#ifdef __cplusplus
extern "C" {
#endif

enum { MO_STAND = 0, MO_WALK, MO_DANCE, MO_PICK, MO_STUDIO, MO_LIMP, MO_SHOW };
typedef struct { float x, y, z, roll, pitch, yaw; } body_pose_t;   /* mm (z = from the stand height), deg; pitch + = nose up */

enum { PK_IDLE = 0, PK_TURN, PK_WALK, PK_SETTLE, PK_CROUCH, PK_ABOVE, PK_ASSIST, PK_DOWN, PK_CLOSE, PK_LIFT,
       PK_HOLDING, PK_EMPTY, PK_DROP_DOWN, PK_DROP_OPEN, PK_DROP_UP, PK_FAIL };

typedef struct {
    int   mode;
    const char *mode_name;
    float vx, vy, wz;            /* walk command now                     */
    int   stepping;              /* the gait is stepping                 */
    float height;                /* stand height, mm (70 = normal)       */
    body_pose_t body;
    int   dance;                 /* -1 = none                            */
    float dance_t, dance_len;
    int   arm_anim;              /* -1 = none                            */
    int   pick;                  /* PK_*                                 */
    const char *pick_text;
    float obj_x, obj_y;          /* the object, dog frame, mm (estimated) */
    float spot_x, spot_y, spot_z;/* where the arm grabs (dog frame)       */
    float grip_meas;             /* measured finger opening at the grab  */
    int   holding;
    float odo_x, odo_y, odo_th;  /* odometry (commanded motion x calibration), mm, rad */
    float fwd_k, turn_k;         /* odometry calibration                  */
    int   pick_err;              /* ARM6_E_* of the last refused pick pose */
    int   show;                  /* show-off demo stage, 0 = not running */
    const char *show_text;
    int   show_idx;              /* which show, -1 = none */
} motion_state_t;

void motion_start(void);
void motion_get(motion_state_t *s);

void motion_stand(void);                            /* stop whatever runs, stand                                  */
void motion_walk(int on);
void motion_joy(float vx, float vy, float wz);      /* mm/s, mm/s, rad/s; times out after 0.5 s                    */
void motion_set_height(float h);                    /* 45 .. 85 mm                                                 */
void motion_set_body(const body_pose_t *b);         /* stand posing                                                */
void motion_dance(int idx);                         /* moves.h                                                     */
void motion_limp(void);
void motion_studio(int on);
void motion_studio_delta(int id, float deg);        /* test angle on top of the stand, servo 1..12                 */
void motion_arm_anim(int idx);                      /* show-off animation (moves.h), -1 = stop                     */

/* tap-to-pick: the object at (ox, oy) mm in the dog's frame now (x forward, y left), obj_h its height */
void motion_pick(float ox, float oy, float obj_h, int assist);
/* one button: hello, walk up to the object (dist mm in front of the face) with the arm flowing, pick it up, show
 * it, walk back to the start carrying it, ta-da. Stand stops it.                                                   */
void motion_show(int idx, float dist_from_face, float obj_h);   /* idx: moves.h SHOWS[] */
void motion_pick_nudge(float dx, float dy, float dz);
void motion_pick_grab(void);
void motion_pick_drop(void);
void motion_pick_cancel(void);
void motion_set_squeeze(int mA);                    /* grip strength while holding, 200 .. 1200 mA, saved      */
int  motion_squeeze(void);
void motion_set_odo(float fwd_k, float turn_k);     /* 0.3 .. 2.0 each, saved                                      */
void motion_reset_odo(void);

#ifdef __cplusplus
}
#endif
#endif
