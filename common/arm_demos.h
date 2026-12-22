/* arm_demos.h - smooth demo moves the arm board plays by itself in arm-only mode (solo page), streamed at 50 Hz.
 * Shared with the host tests (tools/test_solo.c checks every 10 ms of them: limits, the dog, both floors, speed).
 *
 *   AD_BITE    "Dragon bite": wakes, sniffs, stalks, REARS UP roaring with its jaws wide, lunges and SNAPS,
 *              shakes its catch like a puppy with a sock, spits it out ("ptooey"), a confused head tilt, a cheeky
 *              teeth-chatter grin, a hiccup of a roar, folds away.
 *   AD_NOODLE  "Noodle dance": every joint flows at once on its own slow beat (turn, shoulder, elbow, wrist roll,
 *              head pitch, jaws), the head trailing the elbow like a wave; a big lazy yawn, a "huh?" head tilt,
 *              a happy jaw shimmy. No stops anywhere: it is one continuous smooth curve.
 *   AD_CHOMP   "Chomp & toss": your hand-taught recording of 21 Dec (42.8 s), goofy, slow and smooth (14 s: gentle
 *              on the standing dog), same pick (the floor, front right) and release (high on its left) points:
 *              squash-pop, sniff, double take, mouth WIDE open with a hungry tremble, pounce, CHOMP, nom-nom shake,
 *              proud bobs, up and far over to its left, back, one wiggle, jaws WIDE open (lets go),
 *              then straight back home in one smooth move. You showed it these poses, so the floor
 *              model is not checked for it (the limits and the dog's keep-out are).
 *   AD_CHOMP_M "Chomp & toss (mirrored)": the same move on the other side - picks at its front LEFT, lets go high on
 *              its RIGHT (each key's head mirrored across the body; the far swing only as far right as the post lets it).                          */
#ifndef ARM_DEMOS_H
#define ARM_DEMOS_H
#include "arm6_kin.h"
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

enum { AD_BITE = 0, AD_NOODLE, AD_CHOMP, AD_CHOMP_M, AD_N };
extern const char *const AD_NAMES[AD_N];      /* "bite", "noodle", "chomp", "chompm" (the page's names) */
extern const char *const AD_TITLES[AD_N];

/* where a demo starts (the arm first goes there on its own, slowly) */
const arm6_pose_t *ad_start(int d);
/* its length, s */
float ad_length(int d);
/* the pose at time t (s, from 0 = the start pose); t past the end gives the last pose */
void  ad_eval(int d, float t, arm6_pose_t *o);
/* 1 while the demo holds something (it bit it): squeeze it - aim 14 deg tighter, at the grip strength */
int   ad_holding(int d, float t);
/* 1 if the demo's poses are taught by hand: the floor model is not checked */
int   ad_taught(int d);

/* ---- right -> left: picks a thing up on its RIGHT and puts it down on its LEFT ----
 * Two places it can stand (the page's "standing on"), each with its own two spots, body frame mm (x ahead, y left;
 * the turn axis is at 8, 0.9). tools/test_solo.c checks every object height 5..60 mm and every holding opening:
 *   on a table (floor = the base plate, z 13.9): pick 102, -77 -> place 40, 105
 *   on the dog, standing (floor = arm6_floor_z(height)): pick 65, -85 (front right) -> place 10, 105 or let go high
 * The right side is small for the v10 arm (the post behind the base), so the pick spot is the one place where every
 * object height works.                                                                                           */
enum { AD_RL_TABLE = 0, AD_RL_DOG };
extern const float AD_RL_SPOT[2][4];          /* [where] = { pick x, pick y, place x, place y } */
#define AD_RL_OPEN       70.0f   /* jaws open over it                                                             */
#define AD_RL_LOW        10.0f   /* the grasp point at least this far above the floor (as low as the jaws allow)   */
#define AD_RL_DOG_PX     65.0f   /* on the dog: pick spot, front right (in front of the right front leg)           */
#define AD_RL_DOG_PY    -85.0f
/* "let go high": it lifts it as high as it goes on its LEFT (AD_RL_TOP), holds still a moment, then opens: it drops to
 * the floor 9.5 cm to its left, clear of the legs. Else it sets it down on the left spot. */
extern const arm6_pose_t AD_RL_TOP;
#define AD_RL_SQUEEZE_MA 750     /* grip strength while holding (as the dog's pick)                               */
#define AD_RL_TIGHTER    14.0f   /* holding: aim this much tighter than where the jaws stopped on it (as the dog) */
enum { RL_CARRY0 = 0, RL_ABOVE_R, RL_DOWN_R, RL_CLOSE_R, RL_UP_R, RL_MID, RL_ABOVE_L, RL_DOWN_L, RL_OPEN_L, RL_UP_L,
       RL_CARRY1, RL_HOME, RL_N };
extern const char *const AD_RL_TEXT[2][RL_N];   /* [high] */
extern const uint16_t    AD_RL_MS[2][RL_N];     /* [high] how long each move takes                           */
/* the pose of a step for an object obj_h mm tall; where = AD_RL_TABLE / AD_RL_DOG; hold = the holding opening (from
 * the measured one); floor_z = where the floor is; high = 1: let go high on the left (it drops), 0: put it down. Returns 0, or arm6 error bits when it cannot get there (the page
 * then says why). The grip of the closing step is ARM6_GRIP_MIN: the jaws stop on the thing and squeeze. */
int ad_rl_pose(int step, int where, int high, float obj_h, float hold, float floor_z, arm6_pose_t *o);
/* the same at any spots { pick x, y, place x, y } (the host tests search with it) */
int ad_rl_pose_at(const float sp[4], int step, int high, float obj_h, float hold, float floor_z, arm6_pose_t *o);
/* where it will grasp (z): as low as the arm reaches there, from the floor + max(half its height, AD_RL_LOW) up */
float ad_rl_pick_z(const float sp[4], float obj_h, float floor_z);
/* 1 for the steps that hold it (they are sent with the squeeze current) */
int ad_rl_holding(int step);

/* ---- throw: picks a box up on its RIGHT - on the floor or on something raised - turns to its LEFT (the camera),
 * winds up (arm up, head cocked back) and throws it overarm as hard as the arm goes: shoulder, elbow and head all
 * reach their top speed at the same moment and the jaws open just then (arm 600 deg/s, head 700 deg/s; ~2.2 m/s at
 * the jaws, about level from ~29 cm up on the dog: it lands ~0.5 m out). Smooth everywhere else.        */
enum { TH_CARRY0 = 0, TH_ABOVE, TH_DOWN, TH_CLOSE, TH_UP, TH_MID, TH_FACE, TH_THROW, TH_HOME, TH_N };
extern const char *const AD_TH_TEXT[TH_N];
extern const uint16_t    AD_TH_MS[TH_N];      /* how long each move takes (TH_THROW: streamed, ad_th_length)   */
#define AD_TH_RAISE_DOG   65.0f  /* how high the box may sit above the floor: on the dog / on a table (mm)        */
#define AD_TH_RAISE_TABLE 25.0f
#define AD_TH_HOLDING 1          /* ad_th_eval: still holding it (squeeze)                                         */
#define AD_TH_FAST    2          /*             the stroke: send with PA_P_FAST                                   */
/* the pose of a step (not TH_THROW): the box box_h mm tall sits 'raise' mm above the floor (its base) */
int   ad_th_pose(int step, int where, float raise, float box_h, float hold, float floor_z, arm6_pose_t *o);
float ad_th_length(void);
/* the throw, t s after it faces the camera (TH_FACE): wind-up, stroke, follow-through. later_s moves the moment the
 * jaws open (+ later, - earlier). Returns AD_TH_* bits. */
int   ad_th_eval(float t, float hold, float later_s, arm6_pose_t *o);

#ifdef __cplusplus
}
#endif
#endif
