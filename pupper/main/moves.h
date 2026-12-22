/* moves.h - the dances (body + arm) and the arm's show-off animations, as data.
 *
 * A dance is a list of keys. Between key i and key i+1 the body glides (minimum-jerk) from key i's pose to key i+1's,
 * and the arm is sent key i+1's pose with the time between the keys (the arm board glides too). A key with
 * DK_LOCK starts "chicken head": from there to the next key without DK_LOCK the arm's grasp point stays still in
 * space (the dog's IK, streamed at 66 Hz) while the body moves under it.                                            */
#ifndef MOVES_H
#define MOVES_H
#include <stdint.h>
#include "arm6_kin.h"
#include "arm.h"
#include "motion.h"
#ifdef __cplusplus
extern "C" {
#endif

enum { DK_ARM = 1 << 0,    /* this key has an arm pose          */
       DK_LOCK = 1 << 1 }; /* chicken head from this key on      */

typedef struct {
    uint16_t   t_ms;
    body_pose_t b;
    arm6_pose_t a;
    int8_t     face;       /* face_gif_set_evil mode, -1 = keep */
    uint8_t    flags;
} dance_key_t;

typedef struct {
    const char *name, *desc;
    const dance_key_t *k;
    int n;
    float lock_x, lock_y, lock_z, lock_down;   /* chicken head: the point (stand body frame) and finger angle */
} dance_t;

extern const dance_t DANCES[];
extern const int     N_DANCES;

typedef struct { const char *name, *desc; const arm_key_t *k; int n; } arm_anim_t;
extern const arm_anim_t ARM_ANIMS[];
extern const int        N_ARM_ANIMS;

/* ---- the one-button shows (motion_show) ----
 * flows: a base pose + slow sines x amp (0 = the still base pose). FK_* = empty hand, FH_* = holding (grip untouched) */
enum { FK_WAVE = 0, FK_SCAN, FK_CALM, FK_RHYTHM, FK_SNEAK, FK_SCURRY, FK_TWIRL, FH_SWAY, FH_PRESENT, FH_HIGH, FH_TWIST, FH_DANCE, FH_SHOWALL,
       FH_OFFER, FH_SWING, FH_TWIRL, N_FLOWS };
extern const arm6_pose_t SHOW_BASE[N_FLOWS];
extern const char *const SHOW_FLOW_NAMES[N_FLOWS];
void show_flow(int kind, float amp, float t, arm6_pose_t *o);

enum { BODY_NONE = 0, BODY_SWAY, BODY_BOUNCE, BODY_ALL };   /* BODY_ALL: all six body axes at once */          /* the body while it presents what it picked up   */
enum { RET_BACK = 0, RET_TURN };                         /* walk back backwards / turn round, walk, turn back */
enum { END_BOW = 0, END_SPIN, END_OFFER, END_SWEEP, END_NOD };
typedef struct {
    const char *name, *desc;
    uint8_t walk;          /* flow from hello until it reaches the object                      */
    uint8_t present;       /* holding flow right after the pick                                */
    uint8_t body;          /* BODY_* while presenting                                          */
    uint8_t ret;           /* RET_*                                                            */
    uint8_t carry;         /* holding flow on the way back                                     */
    float   carry_amp;     /* how big that flow is while walking                               */
    uint8_t end;           /* END_*                                                            */
    uint8_t cartoon;       /* 1 = the Disney cartoon show: its gags replace hello / pick-up / ending */
    float   walk_v;        /* walking speed, mm/s                                                  */
    uint8_t side;          /* SIDE_FRONT: the object in front of the face (it walks up, then turns so the object is on
                            * its left); SIDE_LEFT: the object on its left (it crab-walks to it)                    */
    float   spot_x, spot_y;/* where the object must end up (dog frame, mm) to be picked            */
    uint8_t drop_back;     /* 1 = it ends by putting it on the floor behind its tail: the cartoon tosses it (G_TOSS),
                            *     the others place it gently (G_PLACE) after presenting it */
    float   pick_k;        /* the pick's timing: 1 = normal, less = snappier                       */
} show_t;
enum { SIDE_FRONT = 0, SIDE_LEFT };

/* v10 arm: the floor in front of the dog is out of reach - it picks beside its left front foot (tools/test_pick.c:
 * the best spot of the left-side band at crouch 50). Shared by motion.c and the host tests. */
#define PICK_HEIGHT    50.0f
#define PICK_SPOT_X    10.0f
#define PICK_SPOT_Y   115.0f
/* how far round to its left the arm goes to put things behind it (the toss, the place): the turn motor's own travel
 * is +-150 around its middle (minus a margin), so 145 is the most it does with the horn fitted at the middle */
#define BEHIND_YAW    144.0f
extern const show_t SHOWS[];
extern const int    N_SHOWS;

/* ---- cartoon gags (Disney's principles: anticipation, squash & stretch, overshoot, follow-through, slow in / out)
 * A gag is a timeline of keys; between keys both the body and the arm go with the key's ease:
 *   E_SMOOTH  slow in, slow out          E_BACK_OUT  overshoots a little, then settles (a "pop")
 *   E_BACK_IN dips back first (anticipation), then goes      E_SPRING  overshoots and wobbles to rest
 * The arm is streamed along the eased curve (so it CAN overshoot, which the arm's own moves never do).             */
enum { E_SMOOTH = 0, E_BACK_OUT, E_BACK_IN, E_SPRING, E_LINEAR };
float show_ease(int e, float u);
enum { ACT_NONE = 0, ACT_RELEASE };                      /* at the start of a key: ACT_RELEASE = let go of it */
typedef struct { uint16_t ms; uint8_t ease; int8_t face; body_pose_t b; arm6_pose_t a; uint8_t act; } gag_key_t;
typedef struct { const char *name; const gag_key_t *k; int n; const arm6_pose_t *start; } gag_t;
enum { G_HELLO = 0, G_DOUBLETAKE, G_WINDUP, G_LIFT, G_PROUD, G_TOSS, G_PLACE, N_GAGS };
extern const gag_t GAGS[N_GAGS];

#ifdef __cplusplus
}
#endif
#endif
