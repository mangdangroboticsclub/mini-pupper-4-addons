/* arm6_kin.h - kinematics of PUPPER ARM 6, UNO Q version (v10), shared by the dog and the arm firmware.
 *
 * v10 (2026-12-20): only constants and limits changed from v4 (same joints, axes, fk / ik_floor and servo mapping):
 * AX x 3.0 -> 8.0, Z0 45.8 -> 42.3, L1 75 -> 66, L2 60 -> 52, FINGER 76 -> 68, GRASP 60 -> 52; yaw: left free to +180,
 * right limited by a post behind the base (arm6_yaw_min); grip closes at 4 (meshing teeth); pointing forward the
 * shoulder must stay >= 5 (the display); pitch at most 100 (flex <= 90) / 75 (flex > 90): the horns hit the arm's
 * board; flex > 90 with sh < 30: yaw only -30 .. +55 (the head hangs by the cover); over the body the jaw pivot stays
 * above z 64 and the jaws (pivot -> nose) above z 28 (the 68 mm jaws could reach down into it).
 * The gripper is a dragon head: ring servo = LOWER jaw ("finger A", J5), inner shaft = UPPER jaw with the horns (J6);
 * with roll +90 the horns point up.
 *
 * A C port of arm6_kin.py (same numbers as the CAD, PUPPER_ARM_6DOF_v4_arm_only.step) plus joint limits, a keep-out
 * box around the dog and an IK that searches for a finger angle the joints can reach.
 *
 * Frame: the Mini Pupper body frame, mm: x forward, y left, z up. The top of the yellow cover is z = 13.9; with the dog
 * standing at its normal height the floor is z = -78.7 (arm6_floor_z() for other heights).
 *
 * The pose ("user angles", degrees):
 *   yaw    turn, + = to the left                            J1  base module
 *   sh     upper arm above level (0 = level forward, 90 up)  J2  base module ring
 *   flex   elbow bend, 15..105 (0 would be straight)         J3 = flex - sh (the horn; a parallelogram, 1:1)
 *   roll   wrist roll, +90 = the finger pivot horizontal      J4  wrist module
 *   pitch  both fingers together; at roll +90, + = down       J5 = pitch + grip/2  (finger A)
 *   grip   angle between the fingers, 8 = tips touch          J6 = pitch - grip/2  (finger B)
 * The six motor angles are J1..J6 (arm6_joints); the arm board turns them into raw motor angles with its calibration
 * (map, sign, zero). Nothing here has run on the real arm: the signs and zeros come from calibration.               */
#ifndef ARM6_KIN_H
#define ARM6_KIN_H
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif

/* ---- geometry (arm6_kin.py) ---- */
#define ARM6_AX_X      8.0f     /* turn axis on the body                                     */
#define ARM6_AX_Y      0.9f
#define ARM6_Z0       42.3f     /* shoulder axis height                                      */
#define ARM6_L1       66.0f     /* upper arm, shoulder to elbow                              */
#define ARM6_L2       52.0f     /* elbow to the jaw pivot                                    */
#define ARM6_YR       23.3f     /* the arm's plane runs this far to the RIGHT of the turn axis */
#define ARM6_FINGER   68.0f     /* jaw pivot to the tip of the upper jaw                     */
#define ARM6_GRASP    52.0f     /* a good grasp point, from the jaw pivot                    */
#define ARM6_FLOOR_STAND (-78.7f) /* floor z with the dog at its normal stand (height 70)    */
#define ARM6_STAND_HEIGHT 70.0f

/* ---- limits (deg) ---- */
#define ARM6_YAW_MIN  (-60.0f)  /* the most to the right (sh 0); arm6_yaw_min(sh) for the rest: a post behind the base */
#define ARM6_YAW_MAX  180.0f     /* left is free                                                                  */
#define ARM6_SH_MIN   (-8.0f)
#define ARM6_SH_MAX   110.0f
#define ARM6_FLEX_MIN  15.0f
#define ARM6_FLEX_MAX 105.0f
#define ARM6_ROLL_MIN (-90.0f)
#define ARM6_ROLL_MAX  90.0f
#define ARM6_GRIP_MIN   4.0f   /* the jaws' teeth mesh: shut at ~4 */
/* v10 extra rules (arm6_check, reported as ARM6_E_BODY), from the CAD checks of 2026-12-20:                       */
#define ARM6_PITCH_MAX       100.0f  /* jaws + horns against the arm's own ESP32 board / upper arm, flex <= 90    */
#define ARM6_PITCH_MAX_BENT   75.0f  /* the same with flex > 90                                                    */
#define ARM6_BENT_YAW_MIN    -30.0f  /* flex > 90 and sh < 30: the head hangs next to the cover - yaw only        */
#define ARM6_BENT_YAW_MAX     55.0f  /*   -30 .. +55                                                               */
#define ARM6_OVER_X           95.0f  /* the jaw pivot over the body (|x| < 95, |y| < 55):                          */
#define ARM6_OVER_Y           55.0f
#define ARM6_OVER_PIVOT_Z     64.0f  /*   the pivot above z 64                                                     */
#define ARM6_OVER_NOSE_Z      28.0f  /*   and pivot -> nose (between the jaws, 68 mm out) above z 28 over the body */
#define ARM6_GRIP_MAX  80.0f
#define ARM6_FING_MIN (-70.0f)  /* each finger, J5 and J6 */
#define ARM6_FING_MAX 140.0f

typedef struct { float yaw, sh, flex, roll, pitch, grip; } arm6_pose_t;

/* reasons a pose is refused (arm6_check), OR-ed */
enum {
    ARM6_OK          = 0,
    ARM6_E_YAW       = 1 << 0,
    ARM6_E_SH        = 1 << 1,
    ARM6_E_FLEX      = 1 << 2,
    ARM6_E_ROLL      = 1 << 3,
    ARM6_E_GRIP      = 1 << 4,
    ARM6_E_FINGER    = 1 << 5,   /* J5 or J6 past its travel                             */
    ARM6_E_FLOOR     = 1 << 6,   /* a finger tip or the elbow below the floor             */
    ARM6_E_BODY      = 1 << 7,   /* inside the dog's keep-out box (body, head, legs)      */
    ARM6_E_REACH     = 1 << 8,   /* IK: no solution                                       */
};

/* the floor in the body frame, for the dog at stand height h mm (the firmware's `height`, 70 = normal) */
float arm6_floor_z(float stand_height_mm);
/* how far right the yaw may go for this shoulder angle (a post behind the base; CAD sweep with a 5 deg margin):
 * -55 at sh -8, -60 at 0, -55 at 15 and 30, -45 at 45, -30 at 60, -20 at 75, -10 at 90, -5 at 110, lines in between */
float arm6_yaw_min(float sh);

/* J1..J6 (the motors' joint angles, before calibration) and back */
void arm6_joints(const arm6_pose_t *p, float j[6]);
void arm6_from_joints(const float j[6], arm6_pose_t *p);

/* elbow, finger pivot and the point r mm out between the fingers, each {x, y, z} in the body frame */
void arm6_fk(const arm6_pose_t *p, float r, float elbow[3], float pivot[3], float point[3]);

/* 0 = fine, else ARM6_E_* bits. floor_z: the floor in the body frame (arm6_floor_z); NAN = do not check the floor. */
int  arm6_check(const arm6_pose_t *p, float floor_z);
/* clamp into the joint limits (not the floor / body: those need a different pose, not a clamp) */
void arm6_clamp(arm6_pose_t *p);

/* IK like ik_floor(): the grasp point (r = ARM6_GRASP) at (x, y, z), the fingers 'down' deg below level, roll +90.
 * Returns 0 and fills out, or ARM6_E_REACH. Does not check limits.                                                  */
int  arm6_ik(float x, float y, float z, float down, float grip, arm6_pose_t *out);
/* IK that also checks everything: tries 'down' first, then angles further from it (0..90 and on to -30, steps of 5),
 * and returns the first pose arm6_check() accepts. 0 = found (out filled), else the bits of the closest try.          */
int  arm6_ik_auto(float x, float y, float z, float down_pref, float grip, float floor_z, arm6_pose_t *out);

/* named poses */
extern const arm6_pose_t ARM6_POSE_REF;    /* calibration reference: yaw 0, upper arm straight up, forearm level,
                                            * wrist roll 90, fingers straight forward and closed                      */
extern const arm6_pose_t ARM6_POSE_HOME;   /* folded up over the back, out of the way while walking                 */
extern const arm6_pose_t ARM6_POSE_CARRY;  /* holding something up in front of the face                             */
extern const arm6_pose_t ARM6_POSE_STEP;   /* the pose of the STEP file                                              */

const char *arm6_err_text(int err);       /* first reason, in words */

#ifdef __cplusplus
}
#endif
#endif
