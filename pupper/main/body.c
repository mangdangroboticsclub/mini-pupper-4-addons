/* body.c - see body.h */
#include "body.h"
#include <math.h>

#define D2R(a) ((a) * 0.017453293f)

/* R = Rz(yaw) * Ry(-pitch) * Rx(roll): pitch + = nose up (a positive rotation about +y would put the nose down) */
static void rot(const body_pose_t *b, float R[3][3])
{
    const float cr = cosf(D2R(b->roll)), sr = sinf(D2R(b->roll));
    const float cp = cosf(D2R(-b->pitch)), sp = sinf(D2R(-b->pitch));
    const float cy = cosf(D2R(b->yaw)), sy = sinf(D2R(b->yaw));
    R[0][0] = cy * cp; R[0][1] = cy * sp * sr - sy * cr; R[0][2] = cy * sp * cr + sy * sr;
    R[1][0] = sy * cp; R[1][1] = sy * sp * sr + cy * cr; R[1][2] = sy * sp * cr - cy * sr;
    R[2][0] = -sp;     R[2][1] = cp * sr;                R[2][2] = cp * cr;
}

void body_from_stand(const body_pose_t *b, const float ps[3], float pb[3])
{
    float R[3][3];
    rot(b, R);
    const float d[3] = { ps[0] - b->x, ps[1] - b->y, ps[2] - b->z };
    for (int i = 0; i < 3; i++) pb[i] = R[0][i] * d[0] + R[1][i] * d[1] + R[2][i] * d[2];   /* R^T d */
}

void body_to_stand(const body_pose_t *b, const float pb[3], float ps[3])
{
    float R[3][3];
    rot(b, R);
    const float t[3] = { b->x, b->y, b->z };
    for (int i = 0; i < 3; i++) ps[i] = R[i][0] * pb[0] + R[i][1] * pb[1] + R[i][2] * pb[2] + t[i];
}

void body_feet(const body_pose_t *b, float height, sg_foot_t f[4])
{
    for (int leg = 0; leg < 4; leg++) {
        const float sx = (leg == 0 || leg == 1) ? 1.0f : -1.0f;      /* FR FL RR RL */
        const float sy = (leg == 1 || leg == 3) ? 1.0f : -1.0f;
        const float ws[3] = { sx * SG_ORIGIN_X, sy * SG_ORIGIN_Y, -height };
        float pb[3];
        body_from_stand(b, ws, pb);
        f[leg].x = pb[0] - sx * SG_ORIGIN_X;
        f[leg].y = pb[1] - sy * SG_ORIGIN_Y;
        f[leg].z = -pb[2];
    }
}

float body_minjerk(float u)
{
    if (u <= 0.0f) return 0.0f;
    if (u >= 1.0f) return 1.0f;
    return u * u * u * (10.0f - 15.0f * u + 6.0f * u * u);
}

void body_lerp(const body_pose_t *a, const body_pose_t *c, float u, body_pose_t *o)
{
    const float *pa = &a->x, *pc = &c->x;
    float *po = &o->x;
    for (int i = 0; i < 6; i++) po[i] = pa[i] + (pc[i] - pa[i]) * u;
}
