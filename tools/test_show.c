/* the one-button shows (pupper/main/moves.c): every point of every arm flow, at every amplitude, against the limits,
 * the dog's keep-out and the floor; how fast the joints move; and every move between the poses each show goes
 * through (the arm checks every point of those paths itself, and stops at a limit - that must never happen).     */
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "../pupper/main/moves.h"

static int path(const arm6_pose_t *a, const arm6_pose_t *b, const char *name)
{
    float ja[6], jb[6], j[6]; int e = 0;
    arm6_joints(a, ja); arm6_joints(b, jb);
    for (int i = 0; i <= 200; i++) {
        for (int k = 0; k < 6; k++) j[k] = ja[k] + (jb[k] - ja[k]) * i / 200.0f;
        arm6_pose_t p; arm6_from_joints(j, &p); e |= arm6_check(&p, NAN);
    }
    if (e) printf("    %-34s %s\n", name, arm6_err_text(e));
    return e != 0;
}

int main(void)
{
    const float fl = arm6_floor_z(70.0f);
    int bad = 0;
    for (int f = 0; f < N_FLOWS; f++) {
        int e_all = 0; float vmax = 0.0f;
        if (arm6_check(&SHOW_BASE[f], fl)) { printf("%s: base pose refused\n", SHOW_FLOW_NAMES[f]); bad++; }
        for (float amp = 0.0f; amp <= 1.0001f; amp += 0.1f) {
            arm6_pose_t prev; int first = 1;
            for (float t = 0.0f; t < 30.0f; t += 0.03f) {
                arm6_pose_t p; show_flow(f, amp, t, &p);
                const int e = arm6_check(&p, fl);
                if (e && !e_all) printf("  %s: amp %.1f t %.2f -> %s\n", SHOW_FLOW_NAMES[f], amp, t, arm6_err_text(e));
                if (e) bad++;
                e_all |= e;
                if (!first) { const float *a = &p.yaw, *b = &prev.yaw; for (int k = 0; k < 6; k++) vmax = fmaxf(vmax, fabsf(a[k] - b[k]) / 0.03f); }
                if (f >= FH_SWAY && fabsf(p.grip - SHOW_BASE[f].grip) > 0.01f) { printf("  %s changes the grip while holding\n", SHOW_FLOW_NAMES[f]); bad++; }
                prev = p; first = 0;
            }
        }
        printf("flow %-14s %s, fastest joint %3.0f deg/s\n", SHOW_FLOW_NAMES[f], e_all ? "SOME POINTS REFUSED" : "all points OK", vmax);
    }

    arm6_pose_t above, lifted = ARM6_POSE_CARRY;
    lifted.grip = ARM6_GRIP_MIN;
    if (arm6_ik_auto(PICK_SPOT_X, PICK_SPOT_Y, arm6_floor_z(50.0f) + 20.0f + 45.0f, 90.0f, 70.0f, arm6_floor_z(50.0f), &above)) {
        printf("above the object: unreachable\n"); bad++;
    }
    arm6_pose_t drop;
    if (arm6_ik_auto(PICK_SPOT_X, PICK_SPOT_Y, arm6_floor_z(50.0f) + 20.0f + 4.0f, 90.0f, ARM6_GRIP_MIN, arm6_floor_z(50.0f), &drop)) {
        printf("put down: unreachable\n"); bad++;
    }
    for (int s = 0; s < N_SHOWS; s++) {
        const show_t *sh = &SHOWS[s];
        const float f50 = arm6_floor_z(50.0f);
        {                                         /* v10: the spot beside it (left), and everywhere it may drift to (+-20 mm) */
            int miss = 0;
            for (float dx = -20; dx <= 20; dx += 10) for (float dy = -10; dy <= 10; dy += 10)   /* y +-10: motion.c dm_clamp_spot */
                for (float h = 5; h <= 80; h += 15) {
                    arm6_pose_t o; const float z = f50 + fmaxf(0.5f * h, 20.0f);
                    miss += arm6_ik_auto(sh->spot_x + dx, sh->spot_y + dy, z, 90.0f, 70.0f, f50, &o) != 0;
                    miss += arm6_ik_auto(sh->spot_x + dx, sh->spot_y + dy, z + 45.0f, 90.0f, 70.0f, f50, &o) != 0;
                    miss += arm6_ik_auto(sh->spot_x + dx, sh->spot_y + dy, z, 90.0f, ARM6_GRIP_MIN, f50, &o) != 0;
                    if (!miss) {                    /* after closing: straight up (v10), then to the carry pose */
                        arm6_pose_t c = ARM6_POSE_CARRY, up; c.grip = ARM6_GRIP_MIN;
                        miss += arm6_ik_auto(sh->spot_x + dx, sh->spot_y + dy, z + 45.0f, 90.0f, ARM6_GRIP_MIN, f50, &up) != 0;
                        if (!miss) miss += path(&o, &up, "grasp -> up") + path(&up, &c, "up -> carry");
                    }
                }
            printf("show %-9s spot %.0f %.0f (x +-20, y +-10 mm, every height): %s\n", sh->name, sh->spot_x, sh->spot_y, miss ? "SOME UNREACHABLE" : "all reachable");
            bad += miss;
            arm6_ik_auto(sh->spot_x, sh->spot_y, f50 + 20.0f + 45.0f, 90.0f, 70.0f, f50, &above);
        }
        const int end = sh->end == END_SPIN ? FH_HIGH : sh->end == END_OFFER ? FH_OFFER : sh->end == END_SWEEP ? FH_SHOWALL : FH_PRESENT;
        int e = 0;
        e += path(&ARM6_POSE_HOME, &SHOW_BASE[sh->walk], "start -> walk flow");
        e += path(&ARM6_POSE_CARRY, &SHOW_BASE[sh->walk], "carry -> walk flow");
        if (sh->cartoon) {
            e += path(&GAGS[G_WINDUP].k[GAGS[G_WINDUP].n - 1].a, &above, "wind-up -> above the object");
            if (sh->drop_back) e += path(&GAGS[G_TOSS].k[GAGS[G_TOSS].n - 1].a, &ARM6_POSE_HOME, "after the toss -> fold");
        } else {
            e += path(&SHOW_BASE[sh->walk], &ARM6_POSE_CARRY, "walk flow -> carry (arrived)");
            e += path(&ARM6_POSE_CARRY, &above, "carry -> above the object");
        }
        e += path(&lifted, &SHOW_BASE[sh->present], "lifted -> present");
        e += path(&SHOW_BASE[sh->present], &SHOW_BASE[sh->carry], "present -> carry back");
        e += path(&SHOW_BASE[sh->carry], &SHOW_BASE[end], "carry back -> ending");
        e += path(&ARM6_POSE_HOME, &SHOW_BASE[sh->walk], "missed: fold -> walk flow");
        e += path(&SHOW_BASE[sh->walk], &ARM6_POSE_HOME, "missed: walk flow -> fold");
        e += path(&SHOW_BASE[end], &SHOW_BASE[FH_SWAY], "stopped: -> carry");
        e += path(&SHOW_BASE[end], &drop, "Put down: ending -> drop");
        e += path(&SHOW_BASE[FH_SWAY], &drop, "Put down: carry -> drop");
        printf("show %-9s moves between its poses: %s\n", sh->name, e ? "SOME CROSS A LIMIT" : "all OK");
        bad += e;
    }
    /* the cartoon gags: every streamed point along the eased curves (overshoots included), from their start pose */
    for (int g = 0; g < N_GAGS; g++) {
        const gag_t *G = &GAGS[g];
        int e_all = 0, hold_bad = 0, released = 0; float vmax = 0.0f, kmax[16] = { 0 }, kacc[16] = { 0 }, vprev[6] = { 0 }, amax = 0.0f;
        arm6_pose_t prev = *G->start;
        for (int i = 0; i < G->n; i++) {
            const arm6_pose_t *pa = i ? &G->k[i - 1].a : G->start;
            const body_pose_t zb = { 0 }, *pb = i ? &G->k[i - 1].b : &zb;
            if (G->k[i].act == ACT_RELEASE) released = 1;
            for (int ms = 0; ms <= G->k[i].ms; ms += 10) {
                const float e = show_ease(G->k[i].ease, (float)ms / G->k[i].ms);
                const float *a0 = &pa->yaw, *a1 = &G->k[i].a.yaw; arm6_pose_t p; float *po = &p.yaw;
                for (int j = 0; j < 6; j++) po[j] = a0[j] + (a1[j] - a0[j]) * e;
                const float bz = pb->z + (G->k[i].b.z - pb->z) * e;
                const int er = arm6_check(&p, arm6_floor_z(70.0f + bz));
                if (er && !e_all) printf("  %s key %d at %d ms: %s\n", G->name, i, ms, arm6_err_text(er));
                e_all |= er;
                if (!released && G->start->grip <= ARM6_GRIP_MIN + 0.01f && fabsf(p.grip - ARM6_GRIP_MIN) > 0.01f) hold_bad = 1;
                const float *q = &prev.yaw;
                for (int j = 0; j < 6; j++) {
                    /* the grip is two fingers: each moves half of it */
                    const float v = fabsf(po[j] - q[j]) / 0.01f * (j == 5 ? 0.5f : 1.0f);
                    if (ms > 0) { vmax = fmaxf(vmax, v); kmax[i] = fmaxf(kmax[i], v); }
                    const float vs = (po[j] - q[j]) / 0.01f * (j == 5 ? 0.5f : 1.0f);   /* per finger */
                    if (ms > 0 && i + ms > 0) { const float ac = fabsf(vs - vprev[j]) / 0.01f; amax = fmaxf(amax, ac); kacc[i] = fmaxf(kacc[i], ac); }
                    vprev[j] = vs;
                }
                prev = p;
            }
        }
        if (hold_bad) printf("  %s opens the hand while holding\n", G->name);
        if (getenv("KEYS")) { printf("  %s:", G->name); for (int i = 0; i < G->n; i++) printf(" %.0f/%.0f", kmax[i], kacc[i]); printf("\n"); }
        printf("gag  %-14s %s, fastest joint %3.0f deg/s, hardest push %4.0f deg/s2%s\n", G->name,
               e_all || hold_bad ? "SOME POINTS REFUSED" : "all points OK", vmax, amax,
               vmax > 300.0f ? " - FASTER THAN THE ARM GOES (300)" : amax > 6000.0f ? " - HARDER THAN THE ARM PUSHES (6000)" : "");
        bad += amax > 6000.0f;
        bad += (e_all != 0) + hold_bad + (vmax > 300.0f);
    }
    /* the cartoon's joins: hello -> double-take -> sneak; wind-up -> swoop to the object */
    bad += path(&GAGS[G_HELLO].k[GAGS[G_HELLO].n - 1].a, GAGS[G_DOUBLETAKE].start, "gag join hello -> double-take");
    { const arm6_pose_t *e = &GAGS[G_DOUBLETAKE].k[GAGS[G_DOUBLETAKE].n - 1].a, *b = &SHOW_BASE[FK_SCURRY];
      if (fabsf(e->yaw - b->yaw) + fabsf(e->sh - b->sh) + fabsf(e->flex - b->flex) + fabsf(e->pitch - b->pitch) > 0.01f) { printf("double-take does not end on the scurry pose\n"); bad++; } }

    if (fabsf(GAGS[G_LIFT].k[GAGS[G_LIFT].n - 1].a.sh - GAGS[G_TOSS].start->sh) > 0.01f) { printf("lift does not end where the toss starts\n"); bad++; }
    bad += path(&GAGS[G_PROUD].k[GAGS[G_PROUD].n - 1].a, &drop, "gag join proud -> put down");
    /* holding something wide: "shut" is sent as a wider opening (the fingers stopped on it, arm.c holding()) -
     * every holding flow and gag point again, for objects up to ~5 cm (opening 50) */
    int wide_bad = 0;
    for (float hg = 14.0f; hg <= 50.0f; hg += 6.0f) {
        int e_all = 0;
        for (int f = FH_SWAY; f < N_FLOWS; f++)
            for (float amp = 0.0f; amp <= 1.0001f; amp += 0.25f)
                for (float t = 0.0f; t < 30.0f; t += 0.05f) {
                    arm6_pose_t p; show_flow(f, amp, t, &p); p.grip = hg;
                    e_all |= arm6_check(&p, fl);
                }
        for (int g = G_LIFT; g < N_GAGS; g++) {
            const gag_t *G = &GAGS[g];
            for (int i = 0; i < G->n && G->k[i].act != ACT_RELEASE; i++) {
                const arm6_pose_t *pa = i ? &G->k[i - 1].a : G->start;
                for (int ms = 0; ms <= G->k[i].ms; ms += 10) {
                    const float e = show_ease(G->k[i].ease, (float)ms / G->k[i].ms);
                    const float *a0 = &pa->yaw, *a1 = &G->k[i].a.yaw; arm6_pose_t p; float *po = &p.yaw;
                    for (int j = 0; j < 6; j++) po[j] = a0[j] + (a1[j] - a0[j]) * e;
                    p.grip = hg;
                    e_all |= arm6_check(&p, arm6_floor_z(64.0f));
                }
            }
        }
        arm6_pose_t c = ARM6_POSE_CARRY; c.grip = hg;
        e_all |= arm6_check(&c, arm6_floor_z(50.0f));
        if (e_all) { printf("holding at opening %.0f: %s\n", hg, arm6_err_text(e_all)); bad++; wide_bad++; }
    }
    printf("holding wide things (opening 14..50): %s\n", wide_bad ? "see above" : "every holding pose OK");
    { const arm6_pose_t *a = GAGS[G_PLACE].start, *b = &SHOW_BASE[FH_TWIRL];
      if (fabsf(a->yaw - b->yaw) + fabsf(a->sh - b->sh) + fabsf(a->flex - b->flex) + fabsf(a->roll - b->roll) + fabsf(a->pitch - b->pitch) > 0.01f) {
          printf("place does not start on the twirl pose\n"); bad++; } }
    /* "use every joint": over the Front-to-back show's flows and its place gag, each of the 6 joints and the 6 body
     * axes has to move */
    {
        float lo[6], hi[6]; for (int j = 0; j < 6; j++) { lo[j] = 1e9f; hi[j] = -1e9f; }
        const int fl3[3] = { FK_TWIRL, FH_TWIRL };
        for (int f = 0; f < 2; f++) for (float t = 0; t < 30; t += 0.05f) { arm6_pose_t p; show_flow(fl3[f], 1.0f, t, &p);
            const float *q = &p.yaw; for (int j = 0; j < 6; j++) { lo[j] = fminf(lo[j], q[j]); hi[j] = fmaxf(hi[j], q[j]); } }
        float blo[6] = { 0 }, bhi[6] = { 0 };
        for (int i = 0; i < GAGS[G_PLACE].n; i++) { const float *q = &GAGS[G_PLACE].k[i].a.yaw, *b = &GAGS[G_PLACE].k[i].b.x;
            for (int j = 0; j < 6; j++) { lo[j] = fminf(lo[j], q[j]); hi[j] = fmaxf(hi[j], q[j]); blo[j] = fminf(blo[j], b[j]); bhi[j] = fmaxf(bhi[j], b[j]); } }
        static const char *J[6] = { "turn", "shoulder", "elbow", "wrist roll", "finger pitch", "grip" };
        static const char *BA[6] = { "forward", "sideways", "up/down", "roll", "pitch", "turn" };
        int still = 0;
        printf("Front to back, how far each joint goes:");
        for (int j = 0; j < 6; j++) { printf(" %s %.0f", J[j], hi[j] - lo[j]); if (hi[j] - lo[j] < 10.0f) still++; }
        printf("\n                   body (gag, + BODY_ALL):");
        for (int j = 0; j < 6; j++) { printf(" %s %.0f", BA[j], bhi[j] - blo[j]); }
        printf("\n");
        if (still) { printf("some joint hardly moves\n"); bad++; }
    }
    printf(bad ? "FAIL\n" : "PASS\n");
    return bad != 0;
}
