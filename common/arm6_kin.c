/* arm6_kin.c - see arm6_kin.h */
#include "arm6_kin.h"
#include <math.h>
#include <stddef.h>

#define D2R(a) ((a) * 0.017453293f)
#define R2D(a) ((a) * 57.29577951f)

const arm6_pose_t ARM6_POSE_REF   = { 0.0f, 90.0f, 90.0f, 90.0f,  0.0f,  4.0f };   /* jaws shut */
const arm6_pose_t ARM6_POSE_HOME  = { 0.0f, 100.0f, 105.0f, 90.0f, 75.0f, 10.0f };   /* v10: pitch 75 (bent: max 75) */
const arm6_pose_t ARM6_POSE_CARRY = { 0.0f, 60.0f, 70.0f, 90.0f, 10.0f, 20.0f };
const arm6_pose_t ARM6_POSE_STEP  = { 0.0f, 45.0f, 75.0f, 90.0f, 25.0f, 35.0f };

float arm6_floor_z(float h) { return ARM6_FLOOR_STAND - (h - ARM6_STAND_HEIGHT); }

float arm6_yaw_min(float sh)
{
    /* the CAD turn sweep (5 deg steps, 1 mm gap) with a 5 deg margin; straight lines in between */
    static const float S[] = { -8.0f, 0.0f, 15.0f, 30.0f, 45.0f, 60.0f, 75.0f, 90.0f, 110.0f },
                       Y[] = { -55.0f, -60.0f, -55.0f, -55.0f, -45.0f, -30.0f, -20.0f, -10.0f, -5.0f };
    const int n = (int)(sizeof S / sizeof S[0]);
    if (sh <= S[0]) return Y[0];
    for (int i = 1; i < n; i++)
        if (sh <= S[i]) return Y[i - 1] + (Y[i] - Y[i - 1]) * (sh - S[i - 1]) / (S[i] - S[i - 1]);
    return Y[n - 1];
}

void arm6_joints(const arm6_pose_t *p, float j[6])
{
    j[0] = p->yaw; j[1] = p->sh; j[2] = p->flex - p->sh; j[3] = p->roll;
    j[4] = p->pitch + 0.5f * p->grip; j[5] = p->pitch - 0.5f * p->grip;
}

void arm6_from_joints(const float j[6], arm6_pose_t *p)
{
    p->yaw = j[0]; p->sh = j[1]; p->flex = j[2] + j[1]; p->roll = j[3];
    p->pitch = 0.5f * (j[4] + j[5]); p->grip = j[4] - j[5];
}

/* u = forward in the arm's plane, lat = left of the arm's plane, w = up from the shoulder axis */
static void out_pt(float yaw, float u, float lat, float w, float o[3])
{
    const float c = cosf(yaw), s = sinf(yaw);
    o[0] = ARM6_AX_X + u * c - lat * s;
    o[1] = ARM6_AX_Y + u * s + lat * c;
    o[2] = ARM6_Z0 + w;
}

/* like fk() of arm6_kin.py, with the pitch given separately (each finger has its own pitch) */
static void fk_pitch(const arm6_pose_t *p, float pitch, float r, float elbow[3], float pivot[3], float point[3])
{
    const float y = D2R(p->yaw), th1 = D2R(-p->sh), th2 = D2R(-p->sh + p->flex);
    const float eu = ARM6_L1 * cosf(th1), ew = -ARM6_L1 * sinf(th1);
    const float pu = eu + ARM6_L2 * cosf(th2), pw = ew - ARM6_L2 * sinf(th2);
    const float rr = D2R(p->roll), pp = D2R(pitch);
    const float fa = cosf(pp), fd = sinf(pp) * sinf(rr), fs = sinf(pp) * cosf(rr);
    const float du = fa * cosf(th2) - fd * sinf(th2), dw = -fa * sinf(th2) - fd * cosf(th2);
    if (elbow) out_pt(y, eu, -ARM6_YR, ew, elbow);
    if (pivot) out_pt(y, pu, -ARM6_YR, pw, pivot);
    if (point) out_pt(y, pu + r * du, -ARM6_YR + r * fs, pw + r * dw, point);
}

void arm6_fk(const arm6_pose_t *p, float r, float elbow[3], float pivot[3], float point[3])
{
    fk_pitch(p, p->pitch, r, elbow, pivot, point);
}

/* ---- the dog's keep-out (body frame, mm, from the MuJoCo model of the Mini Pupper, +4 mm margin) ----
 *   body:  x -80 .. 95, y -45 .. 45, top of the cover z 13.9   -> nothing of the arm below z 18 over it
 *   screen frame at the front: x 55 .. 95, up to z 28.7        -> nothing below z 33 there
 *   legs:  x -105 .. 80, |y| 36 .. 58, z -80 .. 22 (they move when walking: a box round all of it)        */
static bool in_keepout(const float q[3])
{
    const float x = q[0], y = fabsf(q[1]), z = q[2];
    if (x > -80.0f && x < 95.0f && y < 45.0f && z < 18.0f) return true;
    if (x > 55.0f && x < 95.0f && y < 45.0f && z < 33.0f) return true;
    if (x > -105.0f && x < 80.0f && y < 58.0f && z < 26.0f) return true;
    return false;
}

static void lerp3(const float a[3], const float b[3], float u, float o[3])
{
    for (int i = 0; i < 3; i++) o[i] = a[i] + (b[i] - a[i]) * u;
}

int arm6_check(const arm6_pose_t *p, float floor_z)
{
    int e = 0;
    if (p->yaw > ARM6_YAW_MAX + 0.01f || p->yaw < arm6_yaw_min(p->sh) - 0.01f) e |= ARM6_E_YAW;
    if (p->sh < ARM6_SH_MIN - 0.01f || p->sh > ARM6_SH_MAX + 0.01f) e |= ARM6_E_SH;
    if (p->flex < ARM6_FLEX_MIN - 0.01f || p->flex > ARM6_FLEX_MAX + 0.01f) e |= ARM6_E_FLEX;
    if (p->roll < ARM6_ROLL_MIN - 0.01f || p->roll > ARM6_ROLL_MAX + 0.01f) e |= ARM6_E_ROLL;
    if (p->grip < ARM6_GRIP_MIN - 0.01f || p->grip > ARM6_GRIP_MAX + 0.01f) e |= ARM6_E_GRIP;
    /* v10: pointing forward the arm sits 3.5 mm lower - the upper arm would touch the display below sh 5 */
    if (fabsf(p->yaw) < 30.0f && p->sh < 5.0f - 0.01f) e |= ARM6_E_BODY;
    /* v10: the jaws + horns pitched far back hit the arm's own ESP32 board / upper arm (CAD, grip 30):
     * flex <= 90: pitch up to 100; flex > 90: up to 75 */
    if (p->pitch > (p->flex > 90.0f ? ARM6_PITCH_MAX_BENT : ARM6_PITCH_MAX) + 0.01f) e |= ARM6_E_BODY;
    /* v10: elbow fully bent with the shoulder low: the head hangs down next to the cover, on both sides */
    if (p->flex > 90.0f && p->sh < 30.0f && (p->yaw < ARM6_BENT_YAW_MIN - 0.01f || p->yaw > ARM6_BENT_YAW_MAX + 0.01f))
        e |= ARM6_E_BODY;
    float j[6];
    arm6_joints(p, j);
    for (int k = 4; k < 6; k++)
        if (j[k] < ARM6_FING_MIN - 0.01f || j[k] > ARM6_FING_MAX + 0.01f) e |= ARM6_E_FINGER;

    /* points along the arm: elbow, the forearm, the finger pivot, along each finger to its tip */
    float elbow[3], pivot[3], tipA[3], tipB[3], midA[3], midB[3], q[3];
    fk_pitch(p, p->pitch + 0.5f * p->grip, ARM6_FINGER, elbow, pivot, tipA);
    fk_pitch(p, p->pitch + 0.5f * p->grip, 40.0f, NULL, NULL, midA);
    fk_pitch(p, p->pitch - 0.5f * p->grip, ARM6_FINGER, NULL, NULL, tipB);
    fk_pitch(p, p->pitch - 0.5f * p->grip, 40.0f, NULL, NULL, midB);
    const float *pts[6] = { elbow, pivot, tipA, tipB, midA, midB };
    for (int k = 0; k < 6; k++) if (in_keepout(pts[k])) e |= ARM6_E_BODY;
    /* v10: the jaws are 68 mm long - with the head over the body they could reach down into it. The jaw pivot over
     * the body (|x| < 95, |y| < 55) stays above z 64; the line from the pivot to the nose (between the jaws, r = 68)
     * stays above z 28 wherever it is over the body (a nose sticking out past the body's edge, in the air in front
     * of the face or beside it, may go lower) */
    {
        float nose[3];
        fk_pitch(p, p->pitch, ARM6_FINGER, NULL, NULL, nose);
        if (fabsf(pivot[0]) < ARM6_OVER_X && fabsf(pivot[1]) < ARM6_OVER_Y && pivot[2] < ARM6_OVER_PIVOT_Z) e |= ARM6_E_BODY;
        for (int k = 0; k <= 8; k++) {
            lerp3(pivot, nose, (float)k / 8.0f, q);
            if (fabsf(q[0]) < ARM6_OVER_X && fabsf(q[1]) < ARM6_OVER_Y && q[2] < ARM6_OVER_NOSE_Z) e |= ARM6_E_BODY;
        }
    }
    for (int k = 1; k < 4; k++) {                   /* along the forearm */
        lerp3(elbow, pivot, (float)k / 4.0f, q);
        if (in_keepout(q)) e |= ARM6_E_BODY;
    }
    if (!isnan(floor_z)) {
        if (tipA[2] < floor_z + 1.0f || tipB[2] < floor_z + 1.0f || elbow[2] < floor_z + 10.0f || pivot[2] < floor_z + 8.0f)
            e |= ARM6_E_FLOOR;
    }
    return e;
}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

void arm6_clamp(arm6_pose_t *p)
{
    p->sh   = clampf(p->sh, ARM6_SH_MIN, ARM6_SH_MAX);
    p->yaw  = clampf(p->yaw, arm6_yaw_min(p->sh), ARM6_YAW_MAX);
    p->flex = clampf(p->flex, ARM6_FLEX_MIN, ARM6_FLEX_MAX);
    p->roll = clampf(p->roll, ARM6_ROLL_MIN, ARM6_ROLL_MAX);
    p->grip = clampf(p->grip, ARM6_GRIP_MIN, ARM6_GRIP_MAX);
    /* both fingers inside their travel: the pitch moves, the grip is kept */
    const float half = 0.5f * p->grip;
    p->pitch = clampf(p->pitch, ARM6_FING_MIN + half, ARM6_FING_MAX - half);
    /* v10 rules (arm6_check) */
    if (fabsf(p->yaw) < 30.0f && p->sh < 5.0f) p->sh = 5.0f;
    if (p->pitch > (p->flex > 90.0f ? ARM6_PITCH_MAX_BENT : ARM6_PITCH_MAX)) p->pitch = p->flex > 90.0f ? ARM6_PITCH_MAX_BENT : ARM6_PITCH_MAX;
    if (p->flex > 90.0f && p->sh < 30.0f) p->yaw = clampf(p->yaw, ARM6_BENT_YAW_MIN, ARM6_BENT_YAW_MAX);
    p->yaw = clampf(p->yaw, arm6_yaw_min(p->sh), ARM6_YAW_MAX);
}

int arm6_ik(float x, float y, float z, float down, float grip, arm6_pose_t *out)
{
    const float dx = x - ARM6_AX_X, dy = y - ARM6_AX_Y, rho = hypotf(dx, dy);
    if (rho <= ARM6_YR + 1.0f) return ARM6_E_REACH;
    const float d = sqrtf(rho * rho - ARM6_YR * ARM6_YR);
    const float yaw = R2D(atan2f(dy, dx) + atan2f(ARM6_YR, d));
    const float g = D2R(down), r = ARM6_GRASP;
    const float pu = d - r * cosf(g), pw = (z - ARM6_Z0) + r * sinf(g), D = hypotf(pu, pw);
    const float L1 = ARM6_L1, L2 = ARM6_L2;
    if (D > L1 + L2 - 0.5f || D < fabsf(L1 - L2) + 0.5f) return ARM6_E_REACH;
    const float flex = 180.0f - R2D(acosf((L1 * L1 + L2 * L2 - D * D) / (2.0f * L1 * L2)));
    const float sh = R2D(atan2f(pw, pu)) + R2D(acosf((L1 * L1 + D * D - L2 * L2) / (2.0f * L1 * D)));
    float yw = yaw;
    if (yw > 180.0f) yw -= 360.0f;
    if (yw < -180.0f) yw += 360.0f;
    out->yaw = yw; out->sh = sh; out->flex = flex; out->roll = 90.0f;
    out->pitch = down - (flex - sh); out->grip = grip;
    return 0;
}

static int popcount(int v) { int n = 0; while (v) { n += v & 1; v >>= 1; } return n; }

int arm6_ik_auto(float x, float y, float z, float down_pref, float grip, float floor_z, arm6_pose_t *out)
{
    int best = -1, best_n = 99;
    arm6_pose_t p, bp = { 0 };
    /* down_pref, then +-5, +-10, ... within -30 .. 90 */
    for (int k = 0; k <= 48; k++) {
        const float off = (float)((k + 1) / 2) * 5.0f * ((k & 1) ? 1.0f : -1.0f);
        const float down = down_pref + (k == 0 ? 0.0f : off);
        if (down < -30.0f || down > 90.0f) continue;
        if (arm6_ik(x, y, z, down, grip, &p)) continue;
        const int e = arm6_check(&p, floor_z);
        if (!e) { *out = p; return 0; }
        if (popcount(e) < best_n) { best_n = popcount(e); best = e; bp = p; }
    }
    if (best < 0) return ARM6_E_REACH;
    *out = bp;
    return best;
}

const char *arm6_err_text(int e)
{
    if (!e) return "ok";
    if (e & ARM6_E_REACH)  return "out of reach";
    if (e & ARM6_E_BODY)   return "would hit the dog";
    if (e & ARM6_E_FLOOR)  return "would hit the floor";
    if (e & ARM6_E_YAW)    return "turn (yaw) limit";
    if (e & ARM6_E_SH)     return "shoulder limit";
    if (e & ARM6_E_FLEX)   return "elbow limit";
    if (e & ARM6_E_FINGER) return "finger travel limit";
    if (e & ARM6_E_ROLL)   return "wrist roll limit";
    if (e & ARM6_E_GRIP)   return "grip limit";
    return "limit";
}
