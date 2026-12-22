/* arm_demos.c - see arm_demos.h */
#include "arm_demos.h"
#include <math.h>
#include <stdint.h>

const char *const AD_NAMES[AD_N]  = { "bite", "noodle", "chomp", "chompm" };
const char *const AD_TITLES[AD_N] = { "Dragon bite", "Noodle dance", "Chomp & toss", "Chomp & toss (mirrored)" };

#define PI 3.14159265f
#define TWO_PI 6.2831853f

/* ---- eases: all start and end at rest, built on the minimum-jerk curve (as the dog's cartoon gags) ---- */
enum { E_SMOOTH = 0, E_BACK_OUT, E_SPRING };
static float mj(float u) { u = u < 0.0f ? 0.0f : u > 1.0f ? 1.0f : u; return u * u * u * (10.0f - 15.0f * u + 6.0f * u * u); }
static float ease(int e, float u)
{
    const float s = mj(u);
    switch (e) {
    case E_BACK_OUT: return s + 0.5f * sinf(PI * s);                                              /* 10 % past, back */
    case E_SPRING:   return (1.0f - expf(-6.0f * s) * cosf(3.0f * PI * s)) / (1.0f + expf(-6.0f));  /* 13 % past, wobble */
    default:         return s;
    }
}

/* ===================== the dragon bite: keys (ms from the previous key, ease, pose) ===================== */
typedef struct { uint16_t ms; uint8_t ease; arm6_pose_t a; } bite_key_t;
#define K(ms, e, yw, sh, fl, ro, pi, g) { ms, e, { yw, sh, fl, ro, pi, g } }
static const arm6_pose_t BITE_START = { 0.0f, 100.0f, 105.0f, 90.0f, 75.0f, 10.0f };   /* folded (Fold away) */
static const bite_key_t BITE[] = {
    K( 900, E_SMOOTH,     0,  85,  85, 90,  20,  4),   /* wakes up: head up, jaws shut              */
    K( 600, E_SMOOTH,    20,  80,  80, 90,  10, 10),   /* sniff to the left ...                     */
    K( 450, E_SMOOTH,    -8,  80,  80, 90,  10, 10),   /* ... and to the right                      */
    K( 550, E_SMOOTH,     0,  74,  86, 90,  28,  4),   /* crouches, stalking (the wind-up)          */
    K( 250, E_SMOOTH,     0,  72,  88, 90,  32,  4),   /* holds its breath                          */
    K( 650, E_SMOOTH,     0, 105,  55, 90, -28, 76),   /* REARS UP: head back, jaws wide - ROAR     */
    K( 150, E_SMOOTH,     0, 105,  55, 78, -31, 76),   /* trembling with rage (the upper jaw is near */
    K( 150, E_SMOOTH,     0, 105,  55, 90, -26, 72),   /* its end: pitch - grip/2 >= -70)            */
    K( 150, E_SMOOTH,     0, 105,  55, 78, -31, 76),
    K( 150, E_SMOOTH,     0, 105,  55, 90, -28, 76),
    K( 420, E_SMOOTH,     0,  45,  70, 90,  15,  4),   /* LUNGE + SNAP                              */
    K( 230, E_SMOOTH,    12,  52,  74, 70,  10, 30),   /* shakes the catch like a puppy with a sock */
    K( 230, E_SMOOTH,   -10,  56,  70, 90,   4,  4),
    K( 230, E_SMOOTH,    12,  52,  74, 70,  10, 30),
    K( 230, E_SMOOTH,   -10,  56,  70, 90,   4,  4),
    K( 300, E_SMOOTH,     0,  56,  72, 90,   6,  4),
    K( 450, E_BACK_OUT,   0,  70,  75, 90, -10, 70),   /* PTOOEY: spits it out, jaws pop open       */
    K( 600, E_SMOOTH,    15,  75,  80, 50,   0, 40),   /* "huh?" - head tilted, looking at it       */
    K( 350, E_BACK_OUT,   0,  78,  80, 50,   5, 40),   /* double-take at you                        */
    K( 500, E_SMOOTH,     0,  80,  80, 90,   5, 16),   /* a cheeky grin ...                         */
    K( 130, E_SMOOTH,     0,  82,  80, 90,   3,  4),   /* ... chattering its teeth                  */
    K( 130, E_SMOOTH,     0,  80,  80, 90,   5, 16),
    K( 130, E_SMOOTH,     0,  82,  80, 90,   3,  4),
    K( 130, E_SMOOTH,     0,  80,  80, 90,   5, 16),
    K( 700, E_SPRING,     0,  86,  80, 90,  -5, 10),   /* "hehe" bob                                */
    K( 350, E_SMOOTH,     0,  92,  70, 90, -20, 50),   /* a tiny hiccup of a roar ...               */
    K( 300, E_SMOOTH,     0,  92,  70, 90, -20,  4),   /* ... gulp                                  */
    K(1100, E_SMOOTH,     0, 100, 105, 90,  75, 10),   /* folds away                                */
};
#define N_BITE ((int)(sizeof BITE / sizeof BITE[0]))

static float bite_len(void) { float t = 0.0f; for (int i = 0; i < N_BITE; i++) t += BITE[i].ms / 1000.0f; return t; }

static void bite_eval(float t, arm6_pose_t *o)
{
    const arm6_pose_t *a = &BITE_START;
    for (int i = 0; i < N_BITE; i++) {
        const float T = BITE[i].ms / 1000.0f;
        if (t <= T || i == N_BITE - 1) {
            const float e = ease(BITE[i].ease, t / T);
            const float *p0 = &a->yaw, *p1 = &BITE[i].a.yaw; float *q = &o->yaw;
            for (int j = 0; j < 6; j++) q[j] = p0[j] + (p1[j] - p0[j]) * e;
            return;
        }
        t -= T;
        a = &BITE[i].a;
    }
}

/* ===================== the noodle dance: one smooth flow, every joint at once ===================== */
#define NOODLE_T 19.0f
static const arm6_pose_t NOODLE_START = { 20.0f, 82.0f, 78.0f, 90.0f, 10.0f, 20.0f };
/* a smooth bump: 0 outside [t0, t0 + d], 1 in the middle, no corners (64 u^3 (1-u)^3) */
static float bump(float t, float t0, float d)
{
    const float u = (t - t0) / d;
    if (u <= 0.0f || u >= 1.0f) return 0.0f;
    const float v = u * (1.0f - u);
    return 64.0f * v * v * v;
}
/* the right side is short (a post behind the base): squeeze the swing softly in front of the limit */
static float soft_right(float yaw, float sh)
{
    const float m = arm6_yaw_min(sh) + 2.0f;
    return yaw >= 0.0f ? yaw : m * tanhf(yaw / m);
}

static void noodle_eval(float t, arm6_pose_t *o)
{
    const float w = TWO_PI;
    const float a = mj(t / 1.5f) * mj((NOODLE_T - t) / 1.5f);   /* fades in and out of the still start pose */
    const float yawn = bump(t, 5.5f, 3.4f);                      /* a big lazy yawn                           */
    const float huh  = bump(t, 10.5f, 2.6f);                     /* "huh?" head tilt                          */
    const float shim = bump(t, 14.0f, 2.4f);                     /* happy jaw shimmy                          */
    const float k = 1.0f - 0.8f * yawn - 0.5f * huh;             /* the dance slows down for those            */
    *o = NOODLE_START;
    o->yaw   += a * (k * 40.0f * sinf(w * t / 4.2f) + 15.0f * huh);
    o->sh    += a * (k * 10.0f * sinf(w * t / 2.8f + 0.4f) + 8.0f * yawn);
    o->flex  += a * (k * 12.0f * sinf(w * t / 2.1f + 1.6f));
    o->roll  -= a * (k * 28.0f * (1.0f - cosf(w * t / 3.4f)) + 40.0f * huh);
    o->pitch += a * (k * 18.0f * sinf(w * t / 2.1f + 2.6f) - 35.0f * yawn - 10.0f * huh);  /* trails the elbow */
    o->grip  += a * (k * (10.0f + 10.0f * sinf(w * t / 1.4f)) + 55.0f * yawn + 12.0f * shim * (0.5f + 0.5f * sinf(w * t / 0.35f)));
    o->yaw = soft_right(o->yaw, o->sh);
}

/* ===================== chomp & toss: a sample table, every 20 ms (tools/make_chomp_toss.py: the taught keys, slowed
 * down and smoothed so the dog does not wobble) ===================== */
#include "chomp_keys.h"
#include "chomp_keys_mirror.h"          /* the same move on the other side (make_chomp_toss.py --mirror) */
#define IS_CHOMP(d) ((d) == AD_CHOMP || (d) == AD_CHOMP_M)
static int chomp_n(int d) { return d == AD_CHOMP_M ? CHOMPM_N : CHOMP_N; }
static void chomp_eval(int d, float t, arm6_pose_t *o)
{
    const int16_t (*S)[6] = d == AD_CHOMP_M ? CHOMPM_S : CHOMP_S;
    const int n = chomp_n(d);
    float x = t / 0.02f;
    if (x < 0.0f) x = 0.0f;
    if (x > (float)(n - 1)) x = (float)(n - 1);
    int i = (int)x; if (i > n - 2) i = n - 2;
    const float u = x - (float)i;
    float *q = &o->yaw;
    for (int j = 0; j < 6; j++) q[j] = ((1.0f - u) * S[i][j] + u * S[i + 1][j]) / 10.0f;
}
static arm6_pose_t s_chomp_start;

/* ===================== */
const arm6_pose_t *ad_start(int d)
{
    if (IS_CHOMP(d)) { chomp_eval(d, 0.0f, &s_chomp_start); return &s_chomp_start; }
    return d == AD_NOODLE ? &NOODLE_START : &BITE_START;
}
float ad_length(int d) { return d == AD_NOODLE ? NOODLE_T : IS_CHOMP(d) ? (chomp_n(d) - 1) * 0.02f : bite_len(); }
void ad_eval(int d, float t, arm6_pose_t *o)
{
    if (t < 0.0f) t = 0.0f;
    if (d == AD_NOODLE) noodle_eval(t > NOODLE_T ? NOODLE_T : t, o);
    else if (IS_CHOMP(d)) chomp_eval(d, t, o);
    else bite_eval(t, o);
}
int ad_holding(int d, float t)
{
    if (!IS_CHOMP(d)) return 0;
    const uint8_t *SQ = d == AD_CHOMP_M ? CHOMPM_SQ : CHOMP_SQ;
    int i = (int)(t / 0.02f + 0.5f);
    return i >= 0 && i < chomp_n(d) && SQ[i];
}
int ad_taught(int d) { return IS_CHOMP(d); }

/* ===================== right -> left (pick and place) ===================== */
const char *const AD_RL_TEXT[2][RL_N] = {
    { "getting ready", "over the thing on its right", "down to it", "biting it (squeezing)", "lifting it", "carrying it over",
      "over the left spot", "putting it down", "letting go", "up", "back", "folding away" },
    { "getting ready", "over the thing on its right", "down to it", "biting it (squeezing)", "lifting it", "carrying it over",
      "up as high as it goes, on its left", "holding still", "lets go - it drops", "looks at it", "back", "folding away" } };
const uint16_t AD_RL_MS[2][RL_N] = { { 1200, 1100, 900, 600, 800, 1100, 1300, 1000, 900, 800, 900, 1100 },
                                     { 1200, 1100, 900, 600, 800, 1100, 1600,  700, 450, 700, 1100, 1100 } };
/* the highest it lets go on its left: the jaws 21 cm above the floor (dog standing), pointing 20 deg down, the thing
 * 9.5 cm out to the left so it falls clear of the legs (tools: the highest such pose that passes every check) */
const arm6_pose_t AD_RL_TOP = { 92.0f, 74.0f, 15.0f, 90.0f, 80.0f, 30.0f };

const float AD_RL_SPOT[2][4] = { { 102.0f, -77.0f, 40.0f, 105.0f },     /* on a table */
                                   { AD_RL_DOG_PX, AD_RL_DOG_PY, 10.0f, 105.0f } };   /* on the dog, standing: front right */

int ad_rl_holding(int step) { return step >= RL_CLOSE_R && step <= RL_DOWN_L; }

/* the grasp pose at (x, y, z) with the jaws open, and the same pose with only the grip changed (closing / opening
 * there must not move the arm): 0 when both pass every check */
static int at_grasp(float x, float y, float z, float grip, float floor_z, arm6_pose_t *o)
{
    arm6_pose_t a;
    int e = arm6_ik_auto(x, y, z, 90.0f, AD_RL_OPEN, floor_z, &a);
    if (e) return e;
    for (int k = 1; k <= 10; k++) {              /* every opening on the way shut (a jaw can swing through its lowest) */
        arm6_pose_t s = a; s.grip = AD_RL_OPEN + (ARM6_GRIP_MIN - AD_RL_OPEN) * (float)k / 10.0f;
        if ((e = arm6_check(&s, floor_z))) return e;
    }
    *o = a; o->grip = grip;
    return arm6_check(o, floor_z);
}
/* the lowest grasp height at (x, y), from 'want' up (1 mm steps, up to 4 cm higher), where that works: the floor may
 * be further down than the arm reaches */
static float lowest_z(float x, float y, float want, float floor_z)
{
    for (float z = want; z <= want + 40.0f; z += 1.0f) {
        arm6_pose_t a;
        if (!at_grasp(x, y, z, AD_RL_OPEN, floor_z, &a)) return z;
    }
    return want;
}

/* "above it": 45 mm over the grasp point, or less where the open jaws would come near the dog (beside its legs) */
static int above(float x, float y, float z, float grip, float floor_z, arm6_pose_t *o)
{
    static const float UP[] = { 45.0f, 38.0f, 31.0f, 24.0f };
    int e = ARM6_E_REACH;
    for (int i = 0; i < 4; i++) if (!(e = arm6_ik_auto(x, y, z + UP[i], 90.0f, grip, floor_z, o))) return 0;
    return e;
}

float ad_rl_pick_z(const float sp[4], float obj_h, float floor_z)
{
    obj_h = obj_h < 5.0f ? 5.0f : obj_h > 60.0f ? 60.0f : obj_h;
    return lowest_z(sp[0], sp[1], floor_z + fmaxf(0.5f * obj_h, AD_RL_LOW), floor_z);
}

/* the left half: high = up as high as it goes (AD_RL_TOP), hold still, open: it drops; else set it down on the spot */
static int rl_left(int step, int high, const float sp[4], float zl, float hold, float floor_z, arm6_pose_t *o)
{
    if (high) {
        *o = AD_RL_TOP;
        o->grip = step == RL_OPEN_L ? AD_RL_OPEN : step == RL_UP_L ? 40.0f : hold;
        return arm6_check(o, floor_z);
    }
    switch (step) {
    case RL_ABOVE_L: return above(sp[2], sp[3], zl, hold, floor_z, o);
    case RL_DOWN_L:  return at_grasp(sp[2], sp[3], zl, hold, floor_z, o);
    case RL_OPEN_L:  return at_grasp(sp[2], sp[3], zl, AD_RL_OPEN, floor_z, o);
    default:         return above(sp[2], sp[3], zl, AD_RL_OPEN, floor_z, o);
    }
}

int ad_rl_pose_at(const float sp[4], int step, int high, float obj_h, float hold, float floor_z, arm6_pose_t *o)
{
    obj_h = obj_h < 5.0f ? 5.0f : obj_h > 60.0f ? 60.0f : obj_h;
    hold = hold < ARM6_GRIP_MIN ? ARM6_GRIP_MIN : hold > ARM6_GRIP_MAX ? ARM6_GRIP_MAX : hold;
    const float want = floor_z + fmaxf(0.5f * obj_h, AD_RL_LOW);   /* the grasp point: half way up, >= AD_RL_LOW up */
    switch (step) {
    case RL_CARRY0: case RL_CARRY1: *o = ARM6_POSE_CARRY; o->grip = 20.0f; return arm6_check(o, floor_z);
    case RL_HOME:   *o = ARM6_POSE_HOME; return arm6_check(o, floor_z);
    case RL_MID:    *o = ARM6_POSE_CARRY; o->grip = hold; return arm6_check(o, floor_z);
    default: break;
    }
    const float zp = lowest_z(sp[0], sp[1], want, floor_z);          /* as low as it reaches, never below 'want' */
    const float zl = lowest_z(sp[2], sp[3], want + 4.0f, floor_z);   /* putting down: 4 mm up, gently */
    switch (step) {
    case RL_ABOVE_R: return above(sp[0], sp[1], zp, AD_RL_OPEN, floor_z, o);
    case RL_DOWN_R:  return at_grasp(sp[0], sp[1], zp, AD_RL_OPEN, floor_z, o);
    case RL_CLOSE_R: return at_grasp(sp[0], sp[1], zp, ARM6_GRIP_MIN, floor_z, o);
    case RL_UP_R:    return above(sp[0], sp[1], zp, hold, floor_z, o);
    case RL_ABOVE_L: case RL_DOWN_L: case RL_OPEN_L: case RL_UP_L: return rl_left(step, high, sp, zl, hold, floor_z, o);
    default:         return ARM6_E_REACH;
    }
}

int ad_rl_pose(int step, int where, int high, float obj_h, float hold, float floor_z, arm6_pose_t *o)
{
    return ad_rl_pose_at(AD_RL_SPOT[where == AD_RL_DOG ? 1 : 0], step, high, obj_h, hold, floor_z, o);
}


/* ===================== throw ===================== */
const char *const AD_TH_TEXT[TH_N] = { "getting ready", "over the box on its right", "down to it", "biting it (squeezing)",
    "lifting it", "carrying it over", "turning to the camera", "THROW!", "folding away" };
const uint16_t AD_TH_MS[TH_N] = { 1200, 1100, 900, 600, 800, 1100, 1300, 0, 1800 };
static const arm6_pose_t TH_FACE_P = { 90.0f, 85.0f, 35.0f, 90.0f, 20.0f, 20.0f };   /* faces the camera, box up */
/* the stroke, in the arm's plane: shoulder, forearm elevation (sh - flex: the elbow motor turns with it), head pitch */
#define TH_YAW    90.0f
#define TH_SH0   108.0f      /* wound up: the arm straight up, 18 deg back (its limit 110), forearm up, head cocked back */
#define TH_E0     93.0f
#define TH_P0    -45.0f
#define TH_SH1    72.0f      /* follow-through: each one 36 / 36 / 66 deg further                                      */
#define TH_E1     57.0f
#define TH_P1     21.0f
#define TH_T_ARM  0.1125f    /* 1.875 x 36 deg / 600 deg/s: minimum-jerk, top speed 600 deg/s in the middle           */
#define TH_T_HEAD 0.1768f    /* 1.875 x 66 deg / 700 deg/s                                                             */
#define TH_TA     1.0f       /* facing the camera -> wound up                                                         */
#define TH_TB     1.35f      /* holds it a moment (the dog settles), then the stroke                                  */
#define TH_TR     (TH_TB + 0.5f * TH_T_HEAD)    /* every joint at top speed: let go                                  */
#define TH_LEAD   0.02f      /* the jaws are told this much early (they open faster than the arm catches up: ctrl sim) */
#define TH_OPEN_S 0.04f
#define TH_JAW_V  790.0f     /* deg/s: the lower jaw's top speed (ctrl.c's fast cap 800)                               */
#define TH_TE     (TH_TR + 0.5f * TH_T_HEAD + 0.45f)
static float stroke(float t, float a, float b, float T) { return a + (b - a) * mj((t - (TH_TR - 0.5f * T)) / T); }

int ad_th_pose(int step, int where, float raise, float box_h, float hold, float floor_z, arm6_pose_t *o)
{
    const float rmax = where == AD_RL_DOG ? AD_TH_RAISE_DOG : AD_TH_RAISE_TABLE;
    raise = raise < 0.0f ? 0.0f : raise > rmax ? rmax : raise;
    hold = hold < ARM6_GRIP_MIN ? ARM6_GRIP_MIN : hold > ARM6_GRIP_MAX ? ARM6_GRIP_MAX : hold;
    switch (step) {
    case TH_CARRY0: return ad_rl_pose(RL_CARRY0, where, 1, box_h, hold, floor_z, o);
    case TH_ABOVE:  return ad_rl_pose(RL_ABOVE_R, where, 1, box_h, hold, floor_z + raise, o);   /* its floor: the block */
    case TH_DOWN:   return ad_rl_pose(RL_DOWN_R, where, 1, box_h, hold, floor_z + raise, o);
    case TH_CLOSE:  return ad_rl_pose(RL_CLOSE_R, where, 1, box_h, hold, floor_z + raise, o);
    case TH_UP:     return ad_rl_pose(RL_UP_R, where, 1, box_h, hold, floor_z + raise, o);
    case TH_MID:    return ad_rl_pose(RL_MID, where, 1, box_h, hold, floor_z, o);
    case TH_FACE:   *o = TH_FACE_P; o->grip = hold; return arm6_check(o, floor_z);
    case TH_HOME:   *o = ARM6_POSE_HOME; return arm6_check(o, floor_z);
    default:        return ARM6_E_REACH;
    }
}

float ad_th_length(void) { return TH_TE; }

int ad_th_eval(float t, float hold, float later_s, arm6_pose_t *o)
{
    hold = hold < ARM6_GRIP_MIN ? ARM6_GRIP_MIN : hold > ARM6_GRIP_MAX ? ARM6_GRIP_MAX : hold;
    float sh, e, pi;
    const float p0 = fmaxf(TH_P0, -68.0f + 0.5f * hold);      /* cocked back as far as the lower jaw goes (-70) */
    if (t < TH_TB) {                                   /* smooth: facing the camera -> wound up, then still */
        const float u = mj(t / TH_TA), e0 = TH_FACE_P.sh - TH_FACE_P.flex;
        sh = TH_FACE_P.sh + (TH_SH0 - TH_FACE_P.sh) * u;
        e  = e0 + (TH_E0 - e0) * u;
        pi = TH_FACE_P.pitch + (p0 - TH_FACE_P.pitch) * u;
    } else {                                           /* the stroke: each joint's top speed at TH_TR */
        sh = stroke(t, TH_SH0, TH_SH1, TH_T_ARM);
        e  = stroke(t, TH_E0, TH_E1, TH_T_ARM);
        pi = stroke(t, p0, TH_P1, TH_T_HEAD);
    }
    const float t_open = TH_TR - TH_LEAD + later_s;
    float g = hold;
    if (t >= t_open) {
        /* letting go: the upper jaw (behind the box in the stroke) stops pushing it, the lower jaw (in front of it)
         * keeps going at its top speed and gets out of the way: the box flies on                                  */
        const float u = (t - t_open) / TH_OPEN_S;
        g = hold + (ARM6_GRIP_MAX - hold) * (u > 1.0f ? 1.0f : u);
        const float pr = stroke(t_open, p0, TH_P1, TH_T_HEAD);
        const float j5 = pi - 0.5f * g, j4 = fminf(pr + 0.5f * hold + TH_JAW_V * (t - t_open), pi + 0.5f * g);
        pi = 0.5f * (j4 + j5); g = j4 - j5;
    }
    o->yaw = TH_YAW; o->sh = sh; o->flex = sh - e; o->roll = 90.0f; o->pitch = pi; o->grip = g;
    int f = 0;
    if (t < t_open) f |= AD_TH_HOLDING;
    if (t >= TH_TB - 0.02f && t <= TH_TR + 0.5f * TH_T_HEAD + 0.15f) f |= AD_TH_FAST;
    return f;
}
