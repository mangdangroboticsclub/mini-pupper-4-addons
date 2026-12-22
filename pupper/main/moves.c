/* moves.c - see moves.h. Every arm pose here passes arm6_check() (tools/test_moves.c checks them all).
 * v10 arm (UNO Q): to its right the turn is limited by a post behind the base (arm6_yaw_min: -7.5 with the arm up,
 * -60 with it low), to its left it is free - so the right-side poses are smaller, the big ones moved to its left,
 * the object is picked beside its left front foot and things go behind it on its left. */
#include "moves.h"
#include <math.h>

#define B(x, y, z, r, p, w)      { x, y, z, r, p, w }
#define A(yw, sh, fl, ro, pi, g) { yw, sh, fl, ro, pi, g }
#define B0                        B(0, 0, 0, 0, 0, 0)

/* arm poses: yaw sh flex roll pitch grip */
#define A_HOME     A(  0, 100, 105, 90,  75, 10)   /* folded up, jaws hanging: the walking pose (v10: 75)  */
#define A_UP       A(  0, 100,  15, 90,   0, 20)   /* straight up                                           */
#define A_UP_L     A( 30, 100,  15, 90,   0, 20)
#define A_UP_R     A( -6, 100,  15, 90,   0, 20)   /* v10: arm up, the post allows only -7.5 to the right   */
#define A_UP_OPEN  A(  0, 100,  15, 90,   0, 60)
#define A_FWD      A(  0,  20,  20, 90,   0, 20)   /* pointing ahead                                        */
#define A_FWD_OPEN A(  0,  20,  20, 90,   0, 60)
#define A_SHAKE_UP A(  0,  35,  35, 90, -10, 30)   /* handshake, up / down                                   */
#define A_SHAKE_DN A(  0,  22,  40, 90,  10, 30)
#define A_DIAG_R   A(-30,  55,  20, 90,   0, 20)   /* disco: up and to the right (v10: lower, so it may turn) */
#define A_DIAG_L   A( 45,  70,  20, 90,   0, 20)
#define A_LOW_R    A(-52,  15,  40, 90,  10, 30)   /* down and to the right                                 */
#define A_L        A(  0,  90,  90, 90,   0,  8)   /* the calibration pose: an "L"                          */
#define A_L_TWIST  A(  0,  90,  90,  0,   0,  8)
#define A_FLEX     A( 90, 100, 100, 90, -60, 10)   /* "biceps": upper arm up, forearm across, fist up (v10: to its left) */
#define A_CARRY    A(  0,  60,  70, 90,  10, 20)
#define A_LOCK     A(  0,  20,  55, 90, -35, 20)   /* chicken head: fingers level, room to reach every way   */
#define A_MID      A(  0,  70,  60, 90,   0, 20)   /* v10: on the way between folded and the chicken head    */
#define A_PERI_C   A(  0, 100, 100, 90,   0, 16)   /* periscope: up, then level                             */
#define A_PERI_L   A( 60, 100, 100, 90,   0, 16)
#define A_PERI_R   A( -6, 100, 100, 90,   0, 16)   /* v10: the post */
#define A_SIDE_R   A(-20,  60,  60,  0,   0, 40)
#define A_SIDE_L   A( 20,  60,  60,-60,  10, 40)

#define F_KEEP (-1)

/* ---------------- 1. Robot: pop and lock ---------------- */
static const dance_key_t K_ROBOT[] = {
    {    0, B0,                        A_HOME,    23, DK_ARM },
    {  600, B0,                        A_L,        5, DK_ARM },
    { 1500, B(0, 0, 0, 0, 0, 0),       A_L,   F_KEEP, DK_ARM },
    { 1650, B(0, 0, 6, 0, 0, 12),      A_L_TWIST, F_KEEP, DK_ARM },
    { 2300, B(0, 0, 6, 0, 0, 12),      A_L_TWIST, F_KEEP, DK_ARM },
    { 2450, B(0, 0, 6, 0, 0, -12),     A_DIAG_R,  F_KEEP, DK_ARM },
    { 3100, B(0, 0, 6, 0, 0, -12),     A_DIAG_R,  F_KEEP, DK_ARM },
    { 3250, B(0, 0, -8, 0, 8, 0),      A_FWD,     F_KEEP, DK_ARM },
    { 3900, B(0, 0, -8, 0, 8, 0),      A_FWD,     F_KEEP, DK_ARM },
    { 4050, B(0, -10, 0, 8, 0, 0),     A_LOW_R,   F_KEEP, DK_ARM },
    { 4700, B(0, -10, 0, 8, 0, 0),     A_LOW_R,   F_KEEP, DK_ARM },
    { 4850, B(0, 10, 0, -8, 0, 0),     A_UP,      F_KEEP, DK_ARM },
    { 5500, B(0, 10, 0, -8, 0, 0),     A_UP,      F_KEEP, DK_ARM },
    { 5650, B(0, 0, -12, 0, 0, 0),     A_L,        6, DK_ARM },
    { 5800, B(0, 0, 4, 0, 0, 0),       A_L,       F_KEEP, DK_ARM },
    { 5950, B(0, 0, -12, 0, 0, 0),     A_L,       F_KEEP, DK_ARM },
    { 6100, B(0, 0, 4, 0, 0, 0),       A_L,        5, DK_ARM },
    { 6800, B(0, 0, 0, 0, 0, 10),      A_PERI_L,  F_KEEP, DK_ARM },
    { 7500, B(0, 0, 0, 0, 0, -10),     A_PERI_R,  F_KEEP, DK_ARM },
    { 8200, B(0, 0, 0, 0, 0, 0),       A_PERI_C,  F_KEEP, DK_ARM },
    { 8350, B(0, 0, 8, 0, -6, 0),      A_FLEX,     3, DK_ARM },
    { 9600, B(0, 0, 8, 0, -6, 0),      A_FLEX,    F_KEEP, DK_ARM },
    {10600, B0,                        A_HOME,    23, DK_ARM },
};

/* ---------------- 2. Wave party ---------------- */
static const dance_key_t K_WAVE[] = {
    {    0, B0,                        A_HOME,    23, DK_ARM },
    {  900, B(0, 0, 4, 0, 4, 0),       A_UP,       3, DK_ARM },
    { 1500, B(0, 12, 0, -8, 0, 6),     A_UP_L,    F_KEEP, DK_ARM },
    { 2100, B(0, -12, 0, 8, 0, -6),    A_UP_R,    F_KEEP, DK_ARM },
    { 2700, B(0, 12, -6, -8, 0, 6),    A_UP_L,    F_KEEP, DK_ARM },
    { 3300, B(0, -12, -6, 8, 0, -6),   A_UP_R,    F_KEEP, DK_ARM },
    { 3700, B(0, 0, 6, 0, 6, 0),       A_UP_OPEN, 17, DK_ARM },
    { 4100, B(0, 0, -4, 0, -4, 0),     A_UP,      F_KEEP, DK_ARM },
    { 4500, B(0, 0, 6, 0, 6, 0),       A_UP_OPEN, F_KEEP, DK_ARM },
    { 4900, B(0, 0, -4, 0, -4, 0),     A_UP,      F_KEEP, DK_ARM },
    { 5500, B(0, 12, 0, -8, 0, 6),     A_UP_L,     3, DK_ARM },
    { 6100, B(0, -12, 0, 8, 0, -6),    A_UP_R,    F_KEEP, DK_ARM },
    { 6700, B(0, 12, 0, -8, 0, 6),     A_UP_L,    F_KEEP, DK_ARM },
    { 7300, B(0, -12, 0, 8, 0, -6),    A_UP_R,    F_KEEP, DK_ARM },
    { 8300, B0,                        A_HOME,    23, DK_ARM },
};

/* ---------------- 3. Chicken head: the grasp point stays still while the body dances under it ---------------- */
static const dance_key_t K_CHICKEN[] = {
    {    0, B0,                        A_HOME,    23, DK_ARM },
    {  600, B0,                        A_MID,  F_KEEP, DK_ARM },   /* v10: straight from folded it would brush the display */
    { 1200, B0,                        A_LOCK,     18, DK_ARM },
    { 1800, B0,                        A_LOCK,     F_KEEP, DK_LOCK },
    { 2800, B(12, 0, 0, 0, 0, 0),      A_LOCK,     F_KEEP, DK_LOCK },
    { 3800, B(-12, 0, 0, 0, 0, 0),     A_LOCK,     F_KEEP, DK_LOCK },
    { 4800, B(0, 10, 0, -6, 0, 0),     A_LOCK,     F_KEEP, DK_LOCK },
    { 5800, B(0, -10, 0, 6, 0, 0),     A_LOCK,     F_KEEP, DK_LOCK },
    { 6800, B(0, 0, 10, 0, 6, 0),      A_LOCK,     F_KEEP, DK_LOCK },
    { 7800, B(0, 0, -10, 0, -6, 0),    A_LOCK,     F_KEEP, DK_LOCK },
    { 8800, B(0, 0, 0, 0, 0, 10),      A_LOCK,     F_KEEP, DK_LOCK },
    { 9800, B(0, 0, 0, 0, 0, -10),     A_LOCK,     F_KEEP, DK_LOCK },
    {10800, B(8, 8, 6, -5, 5, 6),      A_LOCK,     F_KEEP, DK_LOCK },
    {11800, B(-8, -8, -6, 5, -5, -6),  A_LOCK,     F_KEEP, DK_LOCK },
    {12600, B0,                        A_LOCK,      3, DK_LOCK },
    {13000, B0,                        A_LOCK,     F_KEEP, DK_ARM },
    {13600, B0,                        A_MID,  F_KEEP, DK_ARM },
    {14200, B0,                        A_HOME,    23, DK_ARM },
};

/* ---------------- 4. Disco: point up right, point down right, hips ---------------- */
static const dance_key_t K_DISCO[] = {
    {    0, B0,                        A_HOME,    23, DK_ARM },
    {  900, B(0, 0, 0, 0, 0, 0),       A_DIAG_R,   5, DK_ARM },
    { 1350, B(0, -8, -6, 6, 0, -8),    A_LOW_R,   F_KEEP, DK_ARM },
    { 1800, B(0, 8, 4, -6, 0, 8),      A_DIAG_R,  F_KEEP, DK_ARM },
    { 2250, B(0, -8, -6, 6, 0, -8),    A_LOW_R,   F_KEEP, DK_ARM },
    { 2700, B(0, 8, 4, -6, 0, 8),      A_DIAG_R,  F_KEEP, DK_ARM },
    { 3300, B(0, 0, 0, 0, 0, 0),       A_DIAG_L,   3, DK_ARM },
    { 3750, B(0, 8, -6, -6, 0, 8),     A_SIDE_L,  F_KEEP, DK_ARM },
    { 4200, B(0, -8, 4, 6, 0, -8),     A_DIAG_L,  F_KEEP, DK_ARM },
    { 4650, B(0, 8, -6, -6, 0, 8),     A_SIDE_L,  F_KEEP, DK_ARM },
    { 5100, B(0, -8, 4, 6, 0, -8),     A_DIAG_L,  F_KEEP, DK_ARM },
    { 5700, B(0, 0, 6, 0, 5, 0),       A_UP,      17, DK_ARM },
    { 6300, B(0, 0, -6, 0, -5, 0),     A_UP_OPEN, F_KEEP, DK_ARM },
    { 6900, B(0, 0, 6, 0, 5, 0),       A_UP,      F_KEEP, DK_ARM },
    { 7900, B0,                        A_HOME,    23, DK_ARM },
};

/* ---------------- 5. Hello human: bow, wave, handshake ---------------- */
static const dance_key_t K_HELLO[] = {
    {    0, B0,                        A_HOME,    23, DK_ARM },
    {  900, B(0, 0, -6, 0, -8, 0),     A_HOME,     6, DK_ARM },        /* a little bow */
    { 1600, B0,                        A_UP,       3, DK_ARM },
    { 2100, B(0, 0, 0, 0, 0, 0),       A_UP_L,    F_KEEP, DK_ARM },
    { 2600, B(0, 0, 0, 0, 0, 0),       A_UP_R,    F_KEEP, DK_ARM },
    { 3100, B(0, 0, 0, 0, 0, 0),       A_UP_L,    F_KEEP, DK_ARM },
    { 3600, B(0, 0, 0, 0, 0, 0),       A_UP_R,    F_KEEP, DK_ARM },
    { 4400, B(-6, 0, 0, 0, 4, 0),      A_FWD_OPEN, 23, DK_ARM },       /* offers a handshake */
    { 5400, B(-6, 0, 0, 0, 4, 0),      A_SHAKE_UP, 17, DK_ARM },
    { 5750, B(-6, 0, 0, 0, 4, 0),      A_SHAKE_DN, F_KEEP, DK_ARM },
    { 6100, B(-6, 0, 0, 0, 4, 0),      A_SHAKE_UP, F_KEEP, DK_ARM },
    { 6450, B(-6, 0, 0, 0, 4, 0),      A_SHAKE_DN, F_KEEP, DK_ARM },
    { 6800, B(-6, 0, 0, 0, 4, 0),      A_SHAKE_UP, F_KEEP, DK_ARM },
    { 7800, B0,                        A_HOME,     3, DK_ARM },
};

#define N(k) ((int)(sizeof(k) / sizeof((k)[0])))
const dance_t DANCES[] = {
    { "Robot",        "pop and lock: snaps between robot poses, the arm in right angles, a twist, a flex", K_ROBOT,   N(K_ROBOT),   0, 0, 0, 0 },
    { "Wave party",   "sways side to side, the arm up waving, open-close hands",                            K_WAVE,    N(K_WAVE),    0, 0, 0, 0 },
    { "Chicken head", "the hand stays still in the air while the body dances under it",                    K_CHICKEN, N(K_CHICKEN), 165.0f, -22.0f, 35.0f, 0.0f },
    { "Disco",        "Saturday-night point: up right, down right, the other side, hips",                  K_DISCO,   N(K_DISCO),   0, 0, 0, 0 },
    { "Hello human",  "a little bow, waves, offers you a handshake",                                        K_HELLO,   N(K_HELLO),   0, 0, 0, 0 },
};
const int N_DANCES = N(DANCES);

/* ---------------- show-off while walking (loops) ---------------- */
static const arm_key_t AN_WAVE[]   = { { 600, A_UP }, { 450, A_UP_L }, { 450, A_UP_R }, { 450, A_UP_L }, { 450, A_UP_R } };
static const arm_key_t AN_POINT[]  = { { 900, A_FWD }, { 1500, A_FWD }, { 400, A_FWD_OPEN }, { 400, A_FWD } };
static const arm_key_t AN_PERI[]   = { { 900, A_PERI_C }, { 1200, A_PERI_L }, { 1800, A_PERI_R }, { 1200, A_PERI_C } };
static const arm_key_t AN_ROBOT[]  = { { 500, A_L }, { 400, A_L_TWIST }, { 400, A_DIAG_R }, { 400, A_FWD }, { 400, A_UP }, { 400, A_L } };
static const arm_key_t AN_CARRY[]  = { { 900, A_CARRY }, { 2000, A_CARRY } };
static const arm_key_t AN_FLEX[]   = { { 900, A_FLEX }, { 700, A_UP }, { 700, A_FLEX } };
static const arm_key_t AN_HOME[]   = { { 900, A_HOME } };
const arm_anim_t ARM_ANIMS[] = {
    { "Wave",        "waves at everyone it passes",         AN_WAVE,  N(AN_WAVE)  },
    { "Point ahead", "points the way, opens its hand",      AN_POINT, N(AN_POINT) },
    { "Periscope",   "up, and scans left and right",        AN_PERI,  N(AN_PERI)  },
    { "Robot arm",   "snaps through robot poses",           AN_ROBOT, N(AN_ROBOT) },
    { "Flex",        "shows its muscles",                   AN_FLEX,  N(AN_FLEX)  },
    { "Carry",       "holds its hand up in front",          AN_CARRY, N(AN_CARRY) },
    { "Fold away",   "folds back to the walking pose",      AN_HOME,  N(AN_HOME)  },
};
const int N_ARM_ANIMS = N(ARM_ANIMS);

/* ---- the one-button shows (motion_show): arm flows + five scripts ----
 * A flow = a base pose + slow overlapping sines, scaled by amp (0 = exactly the base pose, 1 = the full flow), so a
 * flow always fades in and out of a still pose. Holding flows (FH_*) never change the grip: the hand stays shut on
 * the object. tools/test_show.c checks every point of every flow and every move between them.                     */
const arm6_pose_t SHOW_BASE[N_FLOWS] = {
    [FK_WAVE]    = {   0.0f,  88.0f,  62.0f, 90.0f,   5.0f, 24.0f },
    [FK_SCAN]    = {   0.0f,  95.0f,  80.0f, 90.0f,   0.0f, 15.0f },
    [FK_CALM]    = {   0.0f,  98.0f, 100.0f, 90.0f,  65.0f, 12.0f },   /* v10: bent, pitch at most 75 */
    [FK_RHYTHM]  = {   0.0f,  80.0f,  65.0f, 90.0f,   0.0f, 22.0f },
    [FK_SNEAK]   = {   0.0f,  85.0f,  80.0f, 90.0f,  25.0f, 20.0f },
    [FK_SCURRY]  = {  45.0f,  85.0f,  75.0f, 90.0f,  25.0f, 20.0f },   /* v10: looking left, at the object */
    [FK_TWIRL]   = {   0.0f,  88.0f,  62.0f, 60.0f,   5.0f, 24.0f },
    [FH_SWAY]    = {   0.0f,  60.0f,  70.0f, 90.0f,  10.0f, ARM6_GRIP_MIN },
    [FH_PRESENT] = {   0.0f,  95.0f,  70.0f, 90.0f, -20.0f, ARM6_GRIP_MIN },
    [FH_HIGH]    = {   0.0f, 105.0f,  60.0f, 90.0f, -30.0f, ARM6_GRIP_MIN },
    [FH_TWIST]   = {   0.0f,  80.0f,  90.0f, 90.0f,  15.0f, ARM6_GRIP_MIN },
    [FH_DANCE]   = {   0.0f,  75.0f,  70.0f, 90.0f,   0.0f, ARM6_GRIP_MIN },
    [FH_SHOWALL] = {   0.0f,  95.0f,  70.0f, 90.0f, -20.0f, ARM6_GRIP_MIN },
    [FH_OFFER]   = {   0.0f,  55.0f,  40.0f, 90.0f,   5.0f, ARM6_GRIP_MIN },
    [FH_SWING]   = {   0.0f,  65.0f,  70.0f, 90.0f,   5.0f, ARM6_GRIP_MIN },
    [FH_TWIRL]   = {   0.0f,  92.0f,  68.0f, 60.0f, -15.0f, ARM6_GRIP_MIN },
};
const char *const SHOW_FLOW_NAMES[N_FLOWS] = { "wave", "scan", "calm", "rhythm", "sneak", "scurry", "twirl hand", "sway", "present", "high",
                                               "twist", "dance", "show everyone", "offer", "swing", "twirl" };

/* a quick dart, then a long hold (sneaky glances): tanh(3 sin) */
static float dart(float u) { return tanhf(3.0f * sinf(6.2831853f * u)) / tanhf(3.0f); }

/* v10: to its right the turn ends at arm6_yaw_min(sh) (a post behind the base). Flows swing both ways, so their
 * right half is squeezed softly in front of that limit (tanh: unchanged near 0, never reaching it, no corner) */
static float soft_right(float yaw, float sh)
{
    const float m = arm6_yaw_min(sh) + 2.0f;
    return yaw >= 0.0f ? yaw : m * tanhf(yaw / m);
}

static void show_flow1(int k, float a, float t, arm6_pose_t *o);
void show_flow(int k, float a, float t, arm6_pose_t *o)
{
    show_flow1(k, a, t, o);
    o->yaw = soft_right(o->yaw, o->sh);
}

static void show_flow1(int k, float a, float t, arm6_pose_t *o)
{
    const float w = 6.2831853f;
    *o = SHOW_BASE[k];
    switch (k) {
    case FK_WAVE:                                      /* a big lazy wave: everything moves, nothing in sync */
        o->yaw += a * 28.0f * sinf(w * t / 3.2f);  o->sh += a * 6.0f * sinf(w * t / 1.6f);
        o->flex += a * 8.0f * sinf(w * t / 1.6f + 1.2f); o->pitch += a * 15.0f * sinf(w * t / 2.4f);
        o->grip += a * 16.0f * (0.5f + 0.5f * sinf(w * t / 1.2f)); break;
    case FK_SCAN:                                      /* periscope: high, slowly looking left and right */
        o->yaw += a * 45.0f * sinf(w * t / 5.0f);  o->pitch += a * 10.0f * sinf(w * t / 2.5f);
        o->sh += a * 3.0f * sinf(w * t / 2.5f + 0.7f); break;
    case FK_CALM:                                      /* folded, breathing: polite */
        o->sh += a * 3.0f * sinf(w * t / 2.2f);    o->pitch += a * 8.0f * sinf(w * t / 2.2f + 1.0f);
        o->grip += a * 8.0f * (0.5f + 0.5f * sinf(w * t / 2.2f)); break;
    case FK_RHYTHM:                                    /* on a beat (0.9 s): bounce, sway, snap the fingers */
        o->sh += a * 7.0f * sinf(w * t / 0.9f);    o->flex += a * 7.0f * sinf(w * t / 0.9f + 0.8f);
        o->yaw += a * 18.0f * sinf(w * t / 1.8f);  o->grip += a * 16.0f * (0.5f + 0.5f * sinf(w * t / 0.9f)); break;
    case FK_SNEAK:                                     /* sneaking up: quick glances left and right, tiptoeing fingers */
        o->yaw += a * 30.0f * dart(t / 3.0f);      o->pitch += a * 10.0f * dart(t / 3.0f + 0.25f);
        o->grip += a * 14.0f * (0.5f + 0.5f * sinf(w * t / 0.6f)); o->sh += a * 4.0f * sinf(w * t / 1.2f); break;
    case FK_SCURRY:                                    /* scurrying sideways: quick little pumps, chattering fingers */
        o->sh += a * 5.0f * sinf(w * t / 0.5f);    o->pitch += a * 12.0f * sinf(w * t / 0.5f + 1.0f);
        o->yaw += a * 10.0f * sinf(w * t / 1.0f);  o->grip += a * 12.0f * (0.5f + 0.5f * sinf(w * t / 0.25f)); break;
    case FK_TWIRL:                                     /* every joint at once, none in step: turn, shoulder, elbow,
                                                        * wrist roll, finger pitch, grip */
        o->yaw += a * 25.0f * sinf(w * t / 3.2f);  o->sh += a * 6.0f * sinf(w * t / 1.6f);
        o->flex += a * 8.0f * sinf(w * t / 1.6f + 1.2f); o->roll += a * 30.0f * sinf(w * t / 2.0f);
        o->pitch += a * 15.0f * sinf(w * t / 2.4f); o->grip += a * 16.0f * (0.5f + 0.5f * sinf(w * t / 1.2f)); break;
    case FH_TWIRL:                                     /* holding it: turns it round in the hand with every joint */
        o->yaw += a * 30.0f * sinf(w * t / 3.0f);  o->sh += a * 5.0f * sinf(w * t / 1.5f);
        o->flex += a * 6.0f * sinf(w * t / 1.5f + 1.0f); o->roll += a * 30.0f * sinf(w * t / 2.2f);
        o->pitch += a * 10.0f * sinf(w * t / 1.8f); break;
    case FH_SWING:                                     /* swinging it happily; the wrist lags the swing (follow-through) */
        o->yaw += a * 22.0f * sinf(w * t / 1.4f);  o->pitch += a * 12.0f * sinf(w * t / 1.4f - 1.3f);
        o->sh += a * 3.0f * sinf(w * t / 0.7f); break;
    case FH_SWAY: case FH_PRESENT:                     /* holding it: a small proud sway */
        o->yaw += a * 18.0f * sinf(w * t / 3.4f);  o->sh += a * 4.0f * sinf(w * t / 1.7f);
        o->pitch += a * 6.0f * sinf(w * t / 1.7f + 1.0f); break;
    case FH_HIGH:                                      /* a waiter's tray, held high */
        o->yaw += a * 12.0f * sinf(w * t / 3.0f);  o->sh += a * 2.0f * sinf(w * t / 1.5f);
        o->pitch += a * 5.0f * sinf(w * t / 1.5f + 1.0f); break;
    case FH_TWIST:                                     /* inspecting it: turns it in the hand */
        o->roll -= a * 30.0f * (0.5f - 0.5f * cosf(w * t / 2.0f));
        o->pitch += a * 8.0f * sinf(w * t / 2.0f); o->yaw += a * 10.0f * sinf(w * t / 4.0f); break;
    case FH_DANCE:                                     /* dancing with it */
        o->yaw += a * 25.0f * sinf(w * t / 1.6f);  o->sh += a * 6.0f * sinf(w * t / 0.8f);
        o->pitch += a * 8.0f * sinf(w * t / 0.8f + 1.0f); break;
    case FH_SHOWALL:                                   /* shows it to everyone: one wide slow sweep */
        o->yaw += a * 55.0f * sinf(w * t / 4.5f); break;
    case FH_OFFER:                                     /* holding it out, steady */
        o->sh += a * 2.0f * sinf(w * t / 2.0f); break;
    default: break;
    }
}

const show_t SHOWS[] = {
    { "Classic",  "waves, walks up, turns, picks it (on its left), shows it, walks back, bows",
      FK_WAVE,   FH_PRESENT, BODY_NONE,   RET_BACK, FH_SWAY,  1.0f, END_BOW  , 0, 80.0f, SIDE_FRONT, PICK_SPOT_X, PICK_SPOT_Y, 0, 1.0f },
    { "Waiter",   "polite and calm, carries it high like a tray, turns around, serves it",
      FK_CALM,   FH_HIGH,    BODY_SWAY,   RET_TURN, FH_HIGH,  0.8f, END_OFFER, 0, 80.0f, SIDE_FRONT, PICK_SPOT_X, PICK_SPOT_Y, 0, 1.0f },
    { "Explorer", "looks around, inspects what it found, shows it to everyone",
      FK_SCAN,   FH_TWIST,   BODY_NONE,   RET_BACK, FH_SWAY,  0.7f, END_SWEEP, 0, 80.0f, SIDE_FRONT, PICK_SPOT_X, PICK_SPOT_Y, 0, 1.0f },
    { "Party",    "walks up on the beat, dances with it, victory spin",
      FK_RHYTHM, FH_DANCE,   BODY_BOUNCE, RET_BACK, FH_DANCE, 0.6f, END_SPIN , 0, 80.0f, SIDE_FRONT, PICK_SPOT_X, PICK_SPOT_Y, 0, 1.0f },
    { "Delivery", "fetches it, turns around, brings it back home, nods",
      FK_WAVE,   FH_SWAY,    BODY_SWAY,   RET_TURN, FH_SWAY,  0.8f, END_NOD,   0, 80.0f, SIDE_FRONT, PICK_SPOT_X, PICK_SPOT_Y, 0, 1.0f },
    { "Cartoon",  "fast Disney goofball: put it on its LEFT side - pop hello, double-take, crab-scurry, wind-up, grab, ta-da!, tosses it behind it",
      FK_SCURRY, FH_PRESENT, BODY_NONE,   RET_BACK, FH_SWING, 0.9f, END_BOW,   1, 100.0f, SIDE_LEFT, PICK_SPOT_X, PICK_SPOT_Y, 1, 0.65f },
    { "Front to back", "picks it up beside its left front foot, twirls it with every joint (and the body), then puts it down gently behind it, on its left",
      FK_TWIRL,  FH_TWIRL,   BODY_ALL,    RET_BACK, FH_SWAY,  1.0f, END_BOW,   0, 80.0f,  SIDE_FRONT, PICK_SPOT_X, PICK_SPOT_Y, 1, 0.85f },
};
const int N_SHOWS = N(SHOWS);

/* ---- cartoon gags ---- */
float show_ease(int e, float u)
{
    u = u < 0.0f ? 0.0f : u > 1.0f ? 1.0f : u;
    /* every ease starts and ends at rest (zero speed): built on the minimum-jerk curve s(u) */
    const float s = u * u * u * (10.0f - 15.0f * u + 6.0f * u * u), pi = 3.14159265f;
    switch (e) {
    case E_BACK_OUT: return s + 0.5f * sinf(pi * s);              /* a pop: 10 % past it, back           */
    case E_BACK_IN:  return s - 0.5f * sinf(pi * s);              /* anticipation: 10 % back first       */
    case E_SPRING:   return (1.0f - expf(-6.0f * s) * cosf(3.0f * pi * s)) / (1.0f + expf(-6.0f));   /* 13 % past, wobbles */
    case E_LINEAR:   return u;
    default:         return s;
    }
}

#define GB(x, y, z, r, p, w)  { x, y, z, r, p, w }
#define GA(y, s, f, r, p, g)  { y, s, f, r, p, g }
static const arm6_pose_t GAG_START_CARRY = GA(0, 60, 70, 90, 10, 20);
#define GM ARM6_GRIP_MIN                    /* "shut": while holding, the dog sends its holding grip instead */
/* hello (fast): squash, POP up with the hand open, a quick wave, a springy settle */
static const gag_key_t GK_HELLO[] = {
    { 280, E_SMOOTH,   6, GB(0, 0, -6,  0, -3, 0), GA(  0,  52, 78, 90,  25, 12), ACT_NONE },
    { 470, E_BACK_OUT, 3, GB(0, 0,  4,  0,  4, 0), GA(  0,  92, 55, 90, -15, 55), ACT_NONE },
    { 240, E_SMOOTH,  -1, GB(0, 0,  2,  4,  2, 0), GA( 20,  92, 55, 90,  -5, 55), ACT_NONE },
    { 290, E_SMOOTH,  -1, GB(0, 0,  2, -4,  2, 0), GA( -7,  92, 55, 90, -25, 55), ACT_NONE },   /* v10: the post */
    { 540, E_SPRING,  -1, GB(0, 0,  0,  0,  0, 0), GA(  0,  90, 60, 90, -10, 40), ACT_NONE },
};
static const arm6_pose_t GAG_START_HELLO_END = GA(0, 90, 60, 90, -10, 40);
/* the double-take (fast): glances the other way ... SNAPS round to the thing on its left (shock), jumps back,
 * then a springy "huh!" that ends on the scurry pose (looking left). v10: mirrored (the object is on its left) */
static const gag_key_t GK_DOUBLETAKE[] = {
    { 380, E_SMOOTH,   0, GB(0, 0,  0,  0,  0, -5), GA( -8,  88, 68, 90,   0, 30), ACT_NONE },
    { 220, E_LINEAR,  -1, GB(0, 0,  0,  0,  0, -5), GA( -8,  88, 68, 90,   0, 30), ACT_NONE },
    { 640, E_BACK_OUT,19, GB(3, 0,  0,  3, -4,  5), GA( 45,  85, 72, 90,  20, 30), ACT_NONE },
    { 280, E_SMOOTH,  -1, GB(-5, 0, 5,  0,  5,  0), GA( 45,  92, 65, 90,   5, 50), ACT_NONE },
    { 600, E_SPRING,  18, GB(0, 0,  0,  0,  0,  0), GA( 45,  85, 75, 90,  25, 20), ACT_NONE },   /* = the scurry flow's pose */
};
/* the wind-up (fast), turned to its left: rears up, hand high and wide open (then it swoops down and grabs) */
static const gag_key_t GK_WINDUP[] = {
    { 450, E_BACK_IN, 22, GB(-2, -2, 3,  3,  3,  0), GA( 75,  95, 60, 90,  60, 70), ACT_NONE },
    { 200, E_LINEAR,  -1, GB(-2, -2, 3,  3,  3,  0), GA( 75,  95, 60, 90,  60, 70), ACT_NONE },
};
static const arm6_pose_t GAG_START_LIFTED = GA(0, 60, 70, 90, 10, GM);
/* the lift (fast): squash, TA-DA up, springy settle (holding: the grip never changes) */
static const gag_key_t GK_LIFT[] = {
    { 250, E_SMOOTH,  -1, GB(0, 0, -5,  0, -3, 0), GA(0,  55, 75, 90,  15, GM), ACT_NONE },
    { 420, E_BACK_OUT,17, GB(0, 0,  4,  0,  4, 0), GA(0,  92, 65, 90, -20, GM), ACT_NONE },
    { 500, E_SPRING,  -1, GB(0, 0,  0,  0,  0, 0), GA(0,  95, 70, 90, -20, GM), ACT_NONE },
};
static const arm6_pose_t GAG_START_PRESENT = GA(0, 95, 70, 90, -20, GM);
/* the toss (the cartoon's ending): swings it out to its left, low, round behind it (the body leans the other way),
 * lets go just above the floor, dusts its hands off, swings back and folds, a happy bounce.
 * v10: mirrored to its left (to the right a post stops the turn at -65). The shorter arm reaches the floor back there
 * only with the upper arm about level: out to the side high, down to level, round to BEHIND_YAW (the turn motor's
 * travel), let go ~4 cm above the floor, and the same way back.                                                      */
#define BY BEHIND_YAW
static const gag_key_t GK_TOSS[] = {
    { 1000, E_SMOOTH,  5, GB(3, 0,  0, -3, -3,  0), GA(  85,  95, 70, 90, -20, GM), ACT_NONE },   /* out to its left (v10: no dip back to the right - the post) */
    { 700, E_SMOOTH, -1,  GB(4, 0,  0,  3, -3,  0), GA(  85,   0, 15, 90,   0, GM), ACT_NONE },   /* down to level      */
    { 650, E_SMOOTH, 22,  GB(6, 0,  0,  4, -5,  0), GA(  BY,   0, 15, 90,   0, GM), ACT_NONE },   /* round, over the legs */
    { 450, E_SMOOTH, -1,  GB(6, 0,  0,  4, -5,  0), GA(  BY,  -4, 34, 90,  22, GM), ACT_NONE },   /* down behind it     */
    { 300, E_SMOOTH,  6,  GB(6, 0,  0,  4, -5,  0), GA(  BY,  -4, 34, 90,  22, 45), ACT_RELEASE },/* let go             */
    { 300, E_SMOOTH,  3,  GB(4, 0,  0,  2, -3,  0), GA(  BY,  -2, 30, 90,   5, 30), ACT_NONE },
    { 150, E_SMOOTH, -1,  GB(4, 0,  0,  2, -3,  0), GA(  BY,  -2, 30, 90,   5, 10), ACT_NONE },   /* dusts its hands off */
    { 150, E_SMOOTH, -1,  GB(4, 0,  0,  2, -3,  0), GA(  BY,  -2, 30, 90,   5, 40), ACT_NONE },
    { 150, E_SMOOTH, -1,  GB(4, 0,  0,  2, -3,  0), GA(  BY,  -2, 30, 90,   5, 10), ACT_NONE },
    { 300, E_SMOOTH, -1,  GB(2, 0,  0,  0, -1,  0), GA(  BY,   0, 15, 90,   0, 20), ACT_NONE },   /* up to level        */
    { 650, E_SMOOTH, -1,  GB(0, 0,  0,  0,  0,  0), GA(  85,   0, 15, 90,   0, 20), ACT_NONE },   /* round to the left  */
    { 650, E_SMOOTH, -1,  GB(0, 0,  0,  0,  0,  0), GA(  85,  95, 70, 90,   0, 20), ACT_NONE },   /* up                 */
    { 650, E_SMOOTH,  3,  GB(0, 0,  0,  0,  0,  0), GA(   0, 100,105, 90,  75, 10), ACT_NONE },   /* folds away         */
    { 250, E_SMOOTH, -1,  GB(0, 0, -5,  0,  0,  0), GA(   0, 100,105, 90,  75, 10), ACT_NONE },   /* a happy bounce     */
    { 300, E_BACK_OUT,-1, GB(0, 0,  4,  0,  3,  0), GA(   0, 100,105, 90,  75, 10), ACT_NONE },
    { 400, E_SPRING, -1,  GB(0, 0,  0,  0,  0,  0), GA(   0, 100,105, 90,  75, 10), ACT_NONE },
};
static const arm6_pose_t GAG_START_SWING = GA(0, 65, 70, 90, 5, GM);
/* proud ending (the slower shows could use it): dip, thrust it up, a goofy shake, dizzy, happy */
static const gag_key_t GK_PROUD[] = {
    { 500, E_BACK_IN, -1, GB(0, 0, -5,  0,  0,  0), GA(  0,  55, 75, 90,  15, GM), ACT_NONE },
    { 580, E_BACK_OUT, 3, GB(0, 0,  4,  0,  6,  0), GA(  0, 100, 60, 90, -30, GM), ACT_NONE },
    { 800, E_LINEAR,  -1, GB(0, 0,  4,  0,  6,  0), GA(  0, 100, 60, 90, -30, GM), ACT_NONE },
    { 300, E_SMOOTH,  -1, GB(0, 0,  2,  6,  2,  0), GA( -6, 100, 60, 90, -30, GM), ACT_NONE },   /* v10: the post */
    { 300, E_SMOOTH,  -1, GB(0, 0,  2, -6,  2,  0), GA( 12, 100, 60, 90, -30, GM), ACT_NONE },
    { 250, E_SMOOTH,  -1, GB(0, 0,  1,  4,  1,  0), GA( -4, 100, 60, 90, -30, GM), ACT_NONE },
    { 250, E_SMOOTH,  16, GB(0, 0,  1, -2,  1,  0), GA(  4, 100, 60, 90, -30, GM), ACT_NONE },
    { 700, E_SPRING,  -1, GB(0, 0,  0,  0,  0,  0), GA(  0,  95, 70, 90, -20, GM), ACT_NONE },
    { 900, E_SMOOTH,   3, GB(0, 0,  0,  0,  0,  0), GA(  0,  95, 70, 90, -20, GM), ACT_NONE },
};
/* putting it down behind (Front to back): out to its left high, down to level, round over the legs while the body
 * crouches (so the floor comes up to the hand), jaws down, a gentle let-go 2 cm above the floor (the place pose behind
 * it at crouch 50, tools/test_show), jaws up and away, the body rises, back round, folds, a bow with a wrist
 * flourish. Every joint and every body axis moves somewhere in it. v10: mirrored to its left, as the toss.          */
static const arm6_pose_t GAG_START_TWIRL = GA(0, 92, 68, 60, -15, GM);
static const gag_key_t GK_PLACE[] = {
    { 900, E_SMOOTH,  5,  GB(2, 0,   0, -3, -2, -3), GA(  85,  95, 70, 90, -10, GM), ACT_NONE },   /* out to its left   */
    { 750, E_SMOOTH, -1,  GB(3, -2, -8,  3, -2,  0), GA(  85,   0, 15, 90,   0, GM), ACT_NONE },   /* down to level, crouching */
    { 750, E_SMOOTH, 22,  GB(5, -3,-20,  4, -3,  3), GA(  BY,   0, 15, 90,   0, GM), ACT_NONE },   /* round behind (level, over the legs) */
    { 550, E_SMOOTH, -1,  GB(5, -3,-20,  4, -3,  3), GA(  BY,  -3, 29, 90,  38, GM), ACT_NONE },   /* jaws down: on the floor */
    { 400, E_SMOOTH,  3,  GB(5, -3,-20,  4, -3,  3), GA(  BY,  -3, 29, 90,  38, 62), ACT_RELEASE },/* let go gently     */
    { 400, E_SMOOTH, -1,  GB(5, -3,-20,  4, -3,  3), GA(  BY,  -3, 29, 90,   5, 40), ACT_NONE },   /* jaws up, away     */
    { 350, E_SMOOTH, -1,  GB(4, -2,-14,  2, -2,  2), GA(  BY,   0, 15, 90,   0, 30), ACT_NONE },   /* up to level       */
    { 700, E_SMOOTH, -1,  GB(2, 0,  -6,  0,  0,  0), GA(  85,   0, 15, 90,   0, 30), ACT_NONE },   /* round, rising     */
    { 650, E_SMOOTH, -1,  GB(0, 0,   0,  0,  0,  0), GA(  85,  95, 70, 90,   0, 20), ACT_NONE },   /* up                */
    { 700, E_SMOOTH,  3,  GB(0, 0,   0,  0,  0,  0), GA(   0, 100,105, 90,  75, 10), ACT_NONE },   /* folds away        */
    { 700, E_SMOOTH, -1,  GB(-3, 0,  0,  0, -6,  0), GA(   0, 100,105, 50,  75, 10), ACT_NONE },   /* a bow, wrist twirl */
    { 800, E_SMOOTH,  -1, GB(0, 0,   0,  0,  0,  0), GA(   0, 100,105, 90,  75, 10), ACT_NONE },   /* (no overshoot: roll 90 is its end) */
};
const gag_t GAGS[N_GAGS] = {
    [G_HELLO]      = { "hello",       GK_HELLO,      N(GK_HELLO),      &GAG_START_CARRY },
    [G_DOUBLETAKE] = { "double-take", GK_DOUBLETAKE, N(GK_DOUBLETAKE), &GAG_START_HELLO_END },
    [G_WINDUP]     = { "wind-up",     GK_WINDUP,     N(GK_WINDUP),     &SHOW_BASE[FK_SCURRY] },
    [G_LIFT]       = { "ta-da lift",  GK_LIFT,       N(GK_LIFT),       &GAG_START_LIFTED },
    [G_PROUD]      = { "proud",       GK_PROUD,      N(GK_PROUD),      &GAG_START_SWING },
    [G_TOSS]       = { "toss behind", GK_TOSS,       N(GK_TOSS),       &GAG_START_PRESENT },
    [G_PLACE]      = { "place behind",GK_PLACE,      N(GK_PLACE),      &GAG_START_TWIRL },
};
