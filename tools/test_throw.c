/* test_throw.c - host check of the throw (common/arm_demos.c ad_th_*): every step for every raise and box height,
 * the paths between them, the stroke's speeds and where the box goes.
 * gcc -O2 -Icommon -o /tmp/tt tools/test_throw.c common/arm_demos.c common/arm6_kin.c -lm && /tmp/tt          */
#include <stdio.h>
#include <math.h>
#include "arm6_kin.h"
#include "arm_demos.h"

static int path(const arm6_pose_t *a, const arm6_pose_t *b, float fz)   /* the arm's minimum-jerk path, joint space */
{
    float ja[6], jb[6], j[6]; arm6_joints(a, ja); arm6_joints(b, jb); int e = 0;
    for (int i = 0; i <= 200; i++) {
        float u = i / 200.0f; u = u * u * u * (10 + u * (-15 + 6 * u));
        for (int k = 0; k < 6; k++) j[k] = ja[k] + (jb[k] - ja[k]) * u;
        arm6_pose_t p; arm6_from_joints(j, &p); e |= arm6_check(&p, fz);
    }
    return e;
}

int main(void)
{
    int bad = 0;
    const char *nm[2] = { "table", "dog" };
    for (int w = 0; w < 2; w++) {
        const float fz = w ? arm6_floor_z(ARM6_STAND_HEIGHT) : 13.9f, rmax = w ? AD_TH_RAISE_DOG : AD_TH_RAISE_TABLE;
        int n = 0, nb = 0;
        for (float raise = 0; raise <= rmax + 0.1f; raise += 5)
            for (float bh = 5; bh <= 60; bh += 5)
                for (float hold = ARM6_GRIP_MIN; hold <= 60; hold += 8) {
                    arm6_pose_t prev, p; int e = 0;
                    for (int s = 0; s < TH_N; s++) {
                        if (s == TH_THROW) {
                            arm6_pose_t q; ad_th_eval(0, hold, 0, &q); e |= path(&prev, &q, fz);
                            for (float t = 0; t <= ad_th_length(); t += 0.005f) { ad_th_eval(t, hold, 0, &q); e |= arm6_check(&q, fz); }
                            prev = q; continue;
                        }
                        e |= ad_th_pose(s, w, raise, bh, hold, fz, &p);
                        if (s) e |= path(&prev, &p, fz);
                        prev = p;
                    }
                    n++; if (e) { if (nb < 40 && hold == ARM6_GRIP_MIN) printf("  %s raise %.0f box %.0f hold %.0f: %s\n", nm[w], raise, bh, hold, arm6_err_text(e)); nb++; }
                }
        printf("%s: %d cases (raise 0..%.0f mm, box 5..60 mm, every holding opening): %s\n", nm[w], n, rmax, nb ? "FAIL" : "all OK");
        bad += nb;
    }
    /* the stroke: motor speeds, pushes, the box at the moment the jaws open */
    float jp[6] = { 0 }, vp[6] = { 0 }, vmax[6] = { 0 }, amax[6] = { 0 }; const float dt = 0.001f;
    for (float t = 1.2f; t <= ad_th_length(); t += dt) {
        arm6_pose_t q; ad_th_eval(t, 25, 0, &q); float j[6]; arm6_joints(&q, j);
        for (int k = 0; k < 6; k++) {
            const float v = (j[k] - jp[k]) / dt;
            if (t > 1.2f + 2 * dt) { if (fabsf(v) > vmax[k]) vmax[k] = fabsf(v); if (fabsf(v - vp[k]) / dt > amax[k]) amax[k] = fabsf(v - vp[k]) / dt; }
            vp[k] = v; jp[k] = j[k];
        }
    }
    printf("stroke motors, top speed deg/s: shoulder %.0f elbow %.0f jaws %.0f / %.0f (caps 600 / 800); top push %.0f %.0f %.0f %.0f deg/s2 (cap 18000)\n",
           vmax[1], vmax[2], vmax[4], vmax[5], amax[1], amax[2], amax[4], amax[5]);
    if (vmax[1] > 601 || vmax[2] > 601 || vmax[4] > 801 || vmax[5] > 801) bad++;   /* (the jaws' push at the moment they open is only limited by the arm: 18000) */
    float tr = 0; for (float t = 1.2f; t < ad_th_length(); t += dt) { arm6_pose_t q; if (!(ad_th_eval(t, 25, 0, &q) & AD_TH_HOLDING)) { tr = t + 0.015f; break; }   /* the box leaves ~15 ms after the jaws are told to open */ }
    arm6_pose_t a, b; float e[3], pv[3], p0[3], p1[3];
    ad_th_eval(tr - 0.001f, 25, 1.0f, &a); ad_th_eval(tr + 0.001f, 25, 1.0f, &b);   /* the stroke itself (jaws not opening) */
    arm6_fk(&a, ARM6_GRASP, e, pv, p0); arm6_fk(&b, ARM6_GRASP, e, pv, p1);
    const float vx = (p1[0] - p0[0]) / 2e-3f / 1000, vy = (p1[1] - p0[1]) / 2e-3f / 1000, vz = (p1[2] - p0[2]) / 2e-3f / 1000;
    const float vh = sqrtf(vx * vx + vy * vy), sp = sqrtf(vh * vh + vz * vz), el = atanf(vz / vh) * 57.2958f, dir = atan2f(vy, vx) * 57.2958f;
    const float h = (p0[2] - arm6_floor_z(ARM6_STAND_HEIGHT)) / 1000, tf = (vz + sqrtf(vz * vz + 2 * 9.81f * h)) / 9.81f;
    printf("let go at %.3f s: the box at %.0f mm up (dog floor), %.2f m/s, %.0f deg %s level, heading %.0f deg (90 = straight left)\n",
           tr, h * 1000, sp, fabsf(el), el >= 0 ? "above" : "below", dir);
    printf("  -> it lands ~%.2f m out from where it was let go (no air, no spin; on a table: lower)\n", vh * tf);
    printf(bad ? "FAIL\n" : "PASS\n");
    return bad != 0;
}
