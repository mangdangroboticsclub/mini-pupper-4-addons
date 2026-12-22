/* motion.c - see motion.h */
#include "motion.h"
#include "net.h"
#include "body.h"
#include "moves.h"
#include "arm.h"
#include "servos.h"
#include "stanford_gait.h"
#include "stanford_kinematics.h"
#include "face_gif.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

#define TAG "MOTION"
#define TICK_MS        15             /* SG_DT                                                    */
#define JOY_TIMEOUT_US 500000
#define IDLE_STOP_MS   400            /* stick idle this long: stop stepping                      */
#define BLEND_MS       400
#define VX_MAX 200.0f
#define VY_MAX 120.0f
#define WZ_MAX 1.5f
/* tap-to-pick */
/* PICK_HEIGHT, PICK_SPOT_X / _Y (v10: beside its left front foot) are in moves.h, shared with tools/test_pick.c.
 * v10: the floor in front is out of reach. From afar it walks up until the object is PICK_APPROACH ahead (clear of
 * its face), turns right on the spot by PICK_SIDE_TURN (the object swings round to its left), then steps to the spot */
#define PICK_APPROACH  145.0f
#define PICK_SIDE_TURN atan2f(PICK_SPOT_Y, PICK_SPOT_X)
#define PICK_VX        70.0f
#define PICK_WZ        0.6f
#define PICK_OPEN      70.0f          /* finger opening above the object                          */
#define PICK_SQUEEZE   750            /* mA, default grip strength (page: Grip strength, saved): squeezes until Put down */
#define HOLD_TIGHTER   14.0f          /* holding: the fingers aim this much tighter than where they stopped on it */
#define PICK_HELD_DEG  10.0f          /* measured opening after closing: more = surely something in hand */

static const char *MODE_NAMES[] = { "stand", "walk", "dance", "pick", "servo studio", "limp", "show-off demo" };
static const char *PICK_TEXT[] = {
    "", "turning to it", "walking to it", "stopping", "crouching", "reaching above it", "assist: nudge, then Grab",
    "going down", "closing the hand", "lifting", "holding it", "missed - nothing in the hand", "putting it down",
    "letting go", "back up", "cannot reach it" };

/* ---- requests (web -> motion task) ---- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
enum { RQ_NONE = 0, RQ_STAND, RQ_WALK_ON, RQ_WALK_OFF, RQ_DANCE, RQ_LIMP, RQ_STUDIO_ON, RQ_STUDIO_OFF, RQ_PICK,
       RQ_GRAB, RQ_DROP, RQ_CANCEL, RQ_ANIM, RQ_SHOW };
static volatile int s_rq;
static int   s_rq_i;
static float s_rq_f[4];

/* ---- state (motion task) ---- */
static int   s_mode = MO_STAND;
static float s_height = 70.0f;
static body_pose_t s_body_tgt, s_body;          /* stand posing: target and the smoothed pose          */
static float s_vx, s_vy, s_wz;                  /* joystick                                          */
static int64_t s_joy_us;
static float s_cvx, s_cvy, s_cwz;               /* the walk command used this tick                   */
static int   s_stepping;
static int64_t s_idle_since;
static float s_out[13], s_from[13];
static int64_t s_blend_t0;
static int   s_blend_ms;
static float s_studio[13];
/* dance */
static int   s_dance = -1, s_dseg = -1;
static float s_dt;
static int   s_locked;
static float s_lock_p[3], s_lock_q[3];          /* the locked grasp point and a point 20 mm along the fingers (stand frame) */
/* arm show-off */
static int   s_anim = -1;
/* odometry */
static float s_odo_x, s_odo_y, s_odo_th, s_fwd_k = 1.0f, s_turn_k = 1.0f;
static int   s_squeeze = PICK_SQUEEZE;          /* grip strength while holding, mA */
/* pick */
static int   s_pk = PK_IDLE, s_assist, s_holding, s_pick_err;
static float s_obj_x, s_obj_y, s_obj_h = 30.0f, s_turn_left, s_grip_meas;
static int   s_pk_phase;                      /* v10: 0 = walking up to it (ahead), 1 = turned, stepping to the spot */
static float s_spot[3];
static float s_pk_k = 1.0f;                     /* the pick's timing: 1 = normal, less = snappier (shows) */
static int64_t s_pk_t0;
static unsigned s_pk_once;                      /* one-shot steps inside a pick state */
static float s_height_cmd = 70.0f;              /* height target; s_height glides to it */

static int64_t now_us(void) { return esp_timer_get_time(); }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

static void face(int m)
{
    static int last = -99;
    if (m != last && m >= 0) { face_gif_set_evil(m); last = m; }
}

static void start_blend(int ms)
{
    memcpy(s_from, s_out, sizeof s_out);
    s_blend_t0 = now_us(); s_blend_ms = ms;
}

static void set_mode(int m)
{
    if (m == s_mode) return;
    if (s_mode == MO_LIMP) {                        /* leaving limp: from where the legs are now */
        for (int i = 1; i <= 12; i++) s_out[i] = servos_meas_ik_deg(i);
        servos_set_cur(SV_CUR_MA);
    }
    if (m == MO_LIMP) servos_set_cur(SV_LIMP_MA);
    if (s_mode == MO_DANCE) { s_dance = -1; s_locked = 0; }
    s_mode = m;
    s_stepping = 0;
    start_blend(BLEND_MS);
}

static void save_settings(void)
{
    nvs_handle_t h;
    if (nvs_open("pupperarm", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "fwdk", &s_fwd_k, sizeof(float));
        nvs_set_blob(h, "turnk", &s_turn_k, sizeof(float));
        nvs_set_i32(h, "squeeze", s_squeeze);
        nvs_commit(h); nvs_close(h);
    }
    if (nvs_open("parameter", NVS_READWRITE, &h) == ESP_OK) {      /* the same key as minipupperesp */
        nvs_set_i32(h, "height", (int32_t)lrintf(s_height_cmd));
        nvs_commit(h); nvs_close(h);
    }
}

static volatile int64_t s_save_due;           /* settings change: saved 3 s after the last one (sliders)  */
static void save_later(void) { s_save_due = now_us() + 3000000; }

static void load_settings(void)
{
    nvs_handle_t h; float f; size_t n; int32_t v;
    if (nvs_open("pupperarm", NVS_READONLY, &h) == ESP_OK) {
        n = sizeof f; if (nvs_get_blob(h, "fwdk", &f, &n) == ESP_OK && f >= 0.3f && f <= 2.0f) s_fwd_k = f;
        n = sizeof f; if (nvs_get_blob(h, "turnk", &f, &n) == ESP_OK && f >= 0.3f && f <= 2.0f) s_turn_k = f;
        if (nvs_get_i32(h, "squeeze", &v) == ESP_OK && v >= 200 && v <= 1200) s_squeeze = (int)v;
        nvs_close(h);
    }
    if (nvs_open("parameter", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_i32(h, "height", &v) == ESP_OK && v >= 45 && v <= 85) s_height = s_height_cmd = (float)v;
        nvs_close(h);
    }
}

/* ---- leg outputs ---- */
static void legs_from_body(const body_pose_t *b, float height, float deg[13])
{
    sg_foot_t f[4];
    body_feet(b, height, f);
    stanford_kinematics_servo_deg(f, deg);
}

/* odometry: the robot moved by its own (vx, vy, wz) for dt: the world pose and the object (dog frame) follow */
static void odo_step(float vx, float vy, float wz, float dt)
{
    const float dth = wz * s_turn_k * dt, dx = vx * s_fwd_k * dt, dy = vy * s_fwd_k * dt;
    const float c = cosf(s_odo_th), s = sinf(s_odo_th);
    s_odo_x += dx * c - dy * s; s_odo_y += dx * s + dy * c; s_odo_th += dth;
    /* the object in the dog's frame: p' = R(-dth) (p - d) */
    const float px = s_obj_x - dx, py = s_obj_y - dy, cc = cosf(-dth), ss = sinf(-dth);
    s_obj_x = px * cc - py * ss; s_obj_y = px * ss + py * cc;
}

/* the gait: steps while the command is non-zero, stands when it has been idle */
static void walk_legs(float vx, float vy, float wz, float dt, float deg[13])
{
    const int moving = fabsf(vx) > 3.0f || fabsf(vy) > 3.0f || fabsf(wz) > 0.03f;
    if (moving) {
        s_idle_since = 0;
        if (!s_stepping) { stanford_gait_reset(s_height); s_stepping = 1; }
    } else if (s_stepping) {
        if (!s_idle_since) s_idle_since = now_us();
        else if (now_us() - s_idle_since > IDLE_STOP_MS * 1000) { s_stepping = 0; start_blend(300); }
    }
    s_cvx = vx; s_cvy = vy; s_cwz = wz;
    if (s_stepping) {
        sg_foot_t f[4];
        stanford_gait_step(vx, vy, wz, s_height, SG_NATIVE_CLEARANCE_MM, f);
        stanford_kinematics_servo_deg(f, deg);
        odo_step(vx, vy, wz, dt);
    } else {
        const body_pose_t b0 = { 0 };
        legs_from_body(&b0, s_height, deg);
    }
}

/* ---- dance ---- */
static void dance_start(int idx)
{
    if (idx < 0 || idx >= N_DANCES) return;
    arm_anim_stop(); s_anim = -1;
    set_mode(MO_DANCE);
    s_dance = idx; s_dt = 0.0f; s_dseg = -1; s_locked = 0;
}

static void lock_begin(const body_pose_t *b)
{
    /* the grasp point and a point along the fingers, from the pose the arm was sent, into the stand frame */
    const arm6_pose_t *a = arm_target();
    float e[3], v[3], g[3], q[3];
    arm6_fk(a, ARM6_GRASP, e, v, g);
    arm6_fk(a, ARM6_GRASP + 20.0f, NULL, NULL, q);
    body_to_stand(b, g, s_lock_p);
    body_to_stand(b, q, s_lock_q);
    s_locked = 1;
}

static void lock_track(const body_pose_t *b, float grip)
{
    float p[3], q[3];
    body_from_stand(b, s_lock_p, p);
    body_from_stand(b, s_lock_q, q);
    const float down = atan2f(-(q[2] - p[2]), hypotf(q[0] - p[0], q[1] - p[1])) * 57.29578f;
    arm6_pose_t a;
    if (!arm6_ik_auto(p[0], p[1], p[2], down, grip, arm6_floor_z(s_height + b->z), &a)) arm_stream(&a);
}

static void dance_tick(float dt, float deg[13])
{
    const dance_t *D = &DANCES[s_dance];
    s_dt += dt;
    const float tms = s_dt * 1000.0f;
    int i = 0;
    while (i + 1 < D->n && tms >= (float)D->k[i + 1].t_ms) i++;
    if (i + 1 >= D->n) {                            /* the end: stand, the arm where the last key put it */
        s_body_tgt = (body_pose_t){ 0 }; s_body = s_body_tgt;
        set_mode(MO_STAND);
        face(23);
        legs_from_body(&s_body, s_height, deg);
        return;
    }
    const dance_key_t *k = &D->k[i], *k2 = &D->k[i + 1];
    if (i != s_dseg) {                              /* a new segment */
        s_dseg = i;
        if (k->face >= 0) face(k->face);
        if (!(k->flags & DK_LOCK)) s_locked = 0;
        if (!(k->flags & DK_LOCK) && !(k2->flags & DK_LOCK) && (k2->flags & DK_ARM)) arm_go(&k2->a, k2->t_ms - k->t_ms);
    }
    body_pose_t b;
    body_lerp(&k->b, &k2->b, body_minjerk((tms - (float)k->t_ms) / (float)(k2->t_ms - k->t_ms)), &b);
    if (k->flags & DK_LOCK) {
        if (!s_locked) lock_begin(&b);
        lock_track(&b, k->a.grip);
    }
    arm_set_floor(arm6_floor_z(s_height + b.z));
    legs_from_body(&b, s_height, deg);
}

/* ---- tap-to-pick ---- */
static void pick_go(int st) { s_pk = st; s_pk_t0 = now_us(); s_pk_once = 0; ESP_LOGI(TAG, "pick: %s", PICK_TEXT[st]); }
static int once(unsigned bit) { if (s_pk_once & bit) return 0; s_pk_once |= bit; return 1; }
static float pk_age(void) { return (float)(now_us() - s_pk_t0) / 1e6f; }

static int pick_arm(float zoff, float grip, int ms)
{
    arm6_pose_t used;
    const int e = arm_go_xyz(s_spot[0], s_spot[1], s_spot[2] + zoff, 90.0f, grip, ms, &used);
    s_pick_err = e;
    return e;
}

static void pick_exit(void) { if (s_mode != MO_SHOW) set_mode(MO_STAND); }   /* the show-off demo goes on by itself */

static void pick_start(float ox, float oy, float h, int assist)
{
    arm_anim_stop(); s_anim = -1;
    set_mode(MO_PICK);
    s_obj_x = ox; s_obj_y = oy; s_obj_h = clampf(h, 5.0f, 80.0f); s_assist = assist; s_pick_err = 0;
    arm_hold_grip(0.0f);
    s_pk_k = 1.0f;
    /* the arm on, and folded out of the way while the dog turns and walks up */
    arm_cmd(PA_C_ENABLE, 0, 0, 0);
    arm_grip_current(0);
    arm_go(&ARM6_POSE_HOME, 900);
    face(5);
    /* already about beside it: just step to the spot */
    if (hypotf(ox - PICK_SPOT_X, oy - PICK_SPOT_Y) < 60.0f) { s_pk_phase = 1; pick_go(PK_WALK); return; }
    /* else turn so that it is straight ahead, walk up, turn right (it ends on its left), step to the spot */
    s_pk_phase = 0;
    const float a = atan2f(oy, ox);
    s_turn_left = a;
    pick_go(fabsf(a) > 0.09f ? PK_TURN : PK_WALK);
}

static void pick_tick(float dt, float deg[13])
{
    body_pose_t b = { 0 };
    const float crouch = PICK_HEIGHT - s_height;
    switch (s_pk) {
    case PK_TURN: {
        const float wz = s_turn_left > 0.0f ? PICK_WZ : -PICK_WZ;
        walk_legs(0.0f, 0.0f, wz, dt, deg);
        if (s_stepping) s_turn_left -= wz * s_turn_k * dt;
        if ((wz > 0.0f && s_turn_left <= 0.0f) || (wz < 0.0f && s_turn_left >= 0.0f)) pick_go(PK_WALK);
        return; }
    case PK_WALK: {
        const float tx = s_pk_phase ? PICK_SPOT_X : PICK_APPROACH, ty = s_pk_phase ? PICK_SPOT_Y : 0.0f;
        const float dx = s_obj_x - tx, dy = s_obj_y - ty;
        const float vx = fabsf(dx) < 4.0f ? 0.0f : clampf(dx * 1.5f, -PICK_VX, PICK_VX);
        const float vy = fabsf(dy) < 4.0f ? 0.0f : clampf(dy * 1.5f, -40.0f, 40.0f);
        walk_legs(vx, vy, 0.0f, dt, deg);
        if (vx == 0.0f && vy == 0.0f) {
            if (s_pk_phase) pick_go(PK_SETTLE);
            else { s_pk_phase = 1; s_turn_left = -PICK_SIDE_TURN; pick_go(PK_TURN); }   /* turn right: it swings to its left */
        }
        return; }
    case PK_SETTLE:
        walk_legs(0.0f, 0.0f, 0.0f, dt, deg);
        if (!s_stepping && pk_age() > 0.5f) { start_blend(600); pick_go(PK_CROUCH); }
        return;
    case PK_CROUCH:
        b.z = crouch;
        arm_set_floor(arm6_floor_z(PICK_HEIGHT));
        /* v10: from folded straight to the left-side spot the jaws would sweep over the display - via the carry pose
         * (the shows are there already, or in the cartoon's wind-up) */
        if (s_mode != MO_SHOW && once(1)) arm_go(&ARM6_POSE_CARRY, (int)(600 * s_pk_k));
        if (pk_age() > 0.7f * s_pk_k) {
            s_spot[0] = s_obj_x; s_spot[1] = s_obj_y;
            s_spot[2] = arm6_floor_z(PICK_HEIGHT) + fmaxf(0.5f * s_obj_h, 20.0f);
            if (pick_arm(45.0f, PICK_OPEN, (int)(900 * s_pk_k))) { face(4); pick_go(PK_FAIL); }
            else pick_go(PK_ABOVE);
        }
        break;
    case PK_ABOVE:
        b.z = crouch;
        if (pk_age() > 1.0f * s_pk_k) pick_go(s_assist ? PK_ASSIST : PK_DOWN);
        if (s_pk == PK_DOWN) { arm_grip_current(0); if (pick_arm(0.0f, PICK_OPEN, (int)(700 * s_pk_k))) { face(4); pick_go(PK_FAIL); } }
        break;
    case PK_ASSIST:
        b.z = crouch;
        break;
    case PK_DOWN:
        b.z = crouch;
        if (pk_age() > 0.8f * s_pk_k) {
            arm_grip_current(s_squeeze);
            pick_arm(0.0f, ARM6_GRIP_MIN, (int)fmaxf(400.0f, 600.0f * s_pk_k));
            pick_go(PK_CLOSE);
        }
        break;
    case PK_CLOSE: {
        b.z = crouch;
        if (pk_age() > fmaxf(0.65f, 0.9f * s_pk_k)) {
            arm_status_t st;
            arm_status(&st);
            s_grip_meas = st.online ? pa_f100(st.st.meas[5]) : 0.0f;
            /* never let go here: the hand stays shut and squeezing (thin or soft things can read almost closed).
             * The measured opening only chooses the face: happy = surely holding it, nervous = maybe not.
             * Only "Put down" (or Cancel) opens the hand.                                                  */
            ESP_LOGI(TAG, "pick: closed, the fingers %.1f deg apart (%s)", (double)s_grip_meas,
                     s_grip_meas > PICK_HELD_DEG ? "something in the hand" : "maybe nothing - keeps it shut anyway");
            face(s_grip_meas > PICK_HELD_DEG ? 3 : 4);
            arm_hold_grip(s_grip_meas - HOLD_TIGHTER);     /* from now on "shut" = tighter than where they stopped: a hard squeeze */
            /* v10: straight up first, then to the carry pose (straight to carry, the jaw pivot would cross the
             * front-left corner of the body too low - tools/test_pick, test_show) */
            pick_arm(45.0f, ARM6_GRIP_MIN, (int)(500 * s_pk_k));
            s_holding = 1;
            pick_go(PK_LIFT);
        }
        break; }
    case PK_LIFT:
        b.z = crouch * (1.0f - body_minjerk(pk_age() / (0.8f * s_pk_k)));
        if (pk_age() > 0.55f * s_pk_k && once(1)) { arm6_pose_t c = ARM6_POSE_CARRY; c.grip = ARM6_GRIP_MIN; arm_go(&c, (int)(800 * s_pk_k)); }
        if (pk_age() > 1.4f * s_pk_k) { pick_go(PK_HOLDING); arm_set_floor(arm6_floor_z(s_height)); }
        break;
    case PK_HOLDING:
        break;
    case PK_EMPTY:
        b.z = crouch * (1.0f - body_minjerk((pk_age() - 0.8f) / 0.8f));
        if (pk_age() > 1.0f && once(1)) arm_go(&ARM6_POSE_HOME, 1000);
        if (pk_age() > 2.0f) { pick_go(PK_IDLE); pick_exit(); face(0); }
        break;
    case PK_DROP_DOWN:
        b.z = crouch * body_minjerk(pk_age() / 0.7f);
        if (pk_age() > 0.8f && once(1)) {
            arm_set_floor(arm6_floor_z(PICK_HEIGHT));
            s_spot[0] = PICK_SPOT_X; s_spot[1] = PICK_SPOT_Y;
            s_spot[2] = arm6_floor_z(PICK_HEIGHT) + fmaxf(0.5f * s_obj_h, 20.0f) + 4.0f;
            arm6_pose_t used;
            s_pick_err = arm_go_xyz(s_spot[0], s_spot[1], s_spot[2], 90.0f, ARM6_GRIP_MIN, 1000, &used);
        }
        if (pk_age() > 2.0f) { arm_grip_current(0); arm_hold_grip(0.0f); pick_arm(0.0f, PICK_OPEN, 500); pick_go(PK_DROP_OPEN); }
        break;
    case PK_DROP_OPEN:
        b.z = crouch;
        if (pk_age() > 0.7f) { pick_arm(45.0f, PICK_OPEN, 600); s_holding = 0; face(3); pick_go(PK_DROP_UP); }
        break;
    case PK_DROP_UP:
        b.z = crouch * (1.0f - body_minjerk((pk_age() - 0.6f) / 0.8f));
        if (pk_age() > 0.6f && once(1)) arm_go(&ARM6_POSE_CARRY, 700);   /* v10: via carry (the display), then fold */
        if (pk_age() > 1.35f && once(2)) arm_go(&ARM6_POSE_HOME, 900);
        if (pk_age() > 2.3f) { arm_set_floor(arm6_floor_z(s_height)); pick_go(PK_IDLE); set_mode(MO_STAND); face(0); }
        break;
    case PK_FAIL:
        b.z = crouch * (1.0f - body_minjerk(pk_age() / 0.8f));
        if (pk_age() > 1.0f) { arm_set_floor(arm6_floor_z(s_height)); pick_go(PK_IDLE); pick_exit(); }
        break;
    default:
        break;
    }
    legs_from_body(&b, s_height, deg);
}

/* ---- the one-button shows (moves.c SHOWS[]) ----
 * hello -> walk up to the object -> crouch, grab, lift -> present it -> back to the start (backwards, or turn round,
 * walk, turn back) -> an ending. Once it has the object it keeps it in the hand to the end (the fingers keep
 * squeezing at the grip strength); "Put down" lets go.
 * Smooth on purpose:
 *   - the walk and the turns ramp their speed (no jumps) and brake so they stop exactly where they should,
 *   - the arm is STREAMED: a new point every 30 ms on one continuous curve, never stop-and-go keyframes,
 *   - every flow fades in and out (amp 0 -> 1 -> 0), so it starts and ends on a still pose, and the moves
 *     between flows are single minimum-jerk moves from still pose to still pose,
 *   - the body's own little dances use the same fade.                                                            */
#define SHOW_VMAX   80.0f             /* mm/s walking                                                */
#define SHOW_ACC   110.0f             /* mm/s^2                                                      */
#define SHOW_WMAX    0.9f             /* rad/s turning                                               */
#define SHOW_WACC    1.2f             /* rad/s^2                                                     */
enum { DM_OFF = 0, DM_HELLO, DM_WALK, DM_SETTLE, DM_PICK, DM_PRESENT, DM_TO_CARRY, DM_TURN1, DM_BACK, DM_TURN2,
       DM_BACK_SETTLE, DM_END, DM_DONE, DM_GAG, DM_SIDETURN };
static const char *DEMO_TEXT[] = { "", "hello!", "walking up to it", "stopping", "picking it up", "look what I got",
                                   "getting ready", "turning", "walking back", "turning round", "stopping",
                                   "the ending", "done", "", "turning so it is on its left" };
/* the cartoon show's gags (moves.c GAGS): played on the body and the streamed arm, then on to s_gag_next */
static const gag_t *s_gag;
static float s_gag_t;
static int   s_gag_next, s_gag_next2, s_gag_key = -1;
static arm6_pose_t s_gag_a0;
static const char *GAG_TEXT[N_GAGS] = { "hello!", "wait... what's that?!", "winding up", "ta-da!", "so proud", "toss it behind!", "puts it down behind" };
static int   s_dm, s_show;
static float s_dm_t, s_dm_v, s_dm_w, s_dm_x0, s_dm_y0, s_dm_turn_left, s_dm_th_prev, s_dm_amp, s_dm_ft;
static int   s_dm_tick, s_dm_once, s_dm_flow = -1;
static int   s_dm_phase;                      /* v10: SIDE_FRONT: 0 = walking up to it, 1 = turned, stepping to the spot */
static float s_dm_side;                       /* v10: how far it turned right to have it on its left (rad)            */

static void dm_go(int st) { s_dm = st; s_dm_t = 0.0f; s_dm_once = 0; ESP_LOGI(TAG, "show: %s", DEMO_TEXT[st]); }

/* next >= 0: a show stage (or a +100 continuation) afterwards; next < 0: gag -next-1 straight away, then next2 */
static void gag_start2(int g, int next, int next2)
{
    s_gag = &GAGS[g]; s_gag_t = 0.0f; s_gag_next = next; s_gag_next2 = next2; s_gag_key = -1;
    s_gag_a0 = *arm_target();                     /* from exactly where the arm is going now: no jump */
    s_dm_flow = -1;
    DEMO_TEXT[DM_GAG] = GAG_TEXT[g];
    ESP_LOGI(TAG, "show: gag %s", s_gag->name);
    dm_go(DM_GAG);
}
static void gag_start(int g, int next) { gag_start2(g, next, DM_DONE); }
/* one tick of the gag: body pose out, arm streamed; 1 when it is over */
static int gag_tick(float dt, body_pose_t *b)
{
    s_gag_t += dt;
    float t = s_gag_t * 1000.0f;
    int i = 0;
    while (i < s_gag->n && t > s_gag->k[i].ms) { t -= s_gag->k[i].ms; i++; }
    if (i >= s_gag->n) { *b = s_gag->k[s_gag->n - 1].b; return 1; }
    const gag_key_t *k = &s_gag->k[i];
    if (i != s_gag_key) {
        s_gag_key = i;
        if (k->face >= 0) face(k->face);
        if (k->act == ACT_RELEASE) {                  /* let go of it: the hand opens with this key */
            arm_hold_grip(0.0f); arm_grip_current(0);
            s_holding = 0; s_pk = PK_IDLE;
            ESP_LOGI(TAG, "show: let go of it");
        }
    }
    const body_pose_t zero = { 0 };
    const body_pose_t *pb = i ? &s_gag->k[i - 1].b : &zero;
    const arm6_pose_t *pa = i ? &s_gag->k[i - 1].a : &s_gag_a0;
    const float e = show_ease(k->ease, t / (float)k->ms);
    const float *b0 = &pb->x, *b1 = &k->b.x; float *bo = &b->x;
    for (int j = 0; j < 6; j++) bo[j] = b0[j] + (b1[j] - b0[j]) * e;
    if (!(++s_dm_tick & 1)) {
        const float *a0 = &pa->yaw, *a1 = &k->a.yaw;
        arm6_pose_t p; float *po = &p.yaw;
        for (int j = 0; j < 6; j++) po[j] = a0[j] + (a1[j] - a0[j]) * e;
        arm_stream(&p);
    }
    return 0;
}
static float wrap_pi(float a) { while (a > 3.14159265f) a -= 6.2831853f; while (a < -3.14159265f) a += 6.2831853f; return a; }

/* a new flow: one minimum-jerk move to its still base pose; streaming starts when it is there (amp from 0) */
static void dm_flow(int kind, int ms)
{
    s_dm_flow = kind; s_dm_amp = 0.0f; s_dm_ft = 0.0f;
    arm_go(&SHOW_BASE[kind], ms);
}
/* stream the current flow every 2nd tick; amp glides to amp_goal at 0.8 per second */
static void dm_stream(float amp_goal, float dt)
{
    if (s_dm_flow < 0) return;
    s_dm_amp += clampf(amp_goal - s_dm_amp, -0.8f * dt, 0.8f * dt);
    s_dm_ft += dt;
    if (++s_dm_tick & 1) return;
    arm6_pose_t p;
    show_flow(s_dm_flow, s_dm_amp, s_dm_ft, &p);
    arm_stream(&p);
}
/* walk 'left' mm (signed) with a smooth speed profile; 1 when there and still */
static int dm_walk(float left, float dt, float deg[13])
{
    float v = fminf(SHOWS[s_show].walk_v > 0.0f ? SHOWS[s_show].walk_v : SHOW_VMAX, sqrtf(2.0f * SHOW_ACC * 0.8f * fabsf(left)));
    if (fabsf(left) < 3.0f) v = 0.0f;
    v = left >= 0.0f ? v : -v;
    s_dm_v += clampf(v - s_dm_v, -SHOW_ACC * dt, SHOW_ACC * dt);
    walk_legs(s_dm_v, 0.0f, 0.0f, dt, deg);
    return fabsf(left) < 3.0f && fabsf(s_dm_v) < 5.0f;
}
/* walk (dx, dy) mm (forward, left) at the same time, one smooth speed profile along the way; 1 when there */
static float s_dm_vy;
static int dm_walk2(float dx, float dy, float dt, float deg[13])
{
    const float d = sqrtf(dx * dx + dy * dy);
    const float vmax = SHOWS[s_show].walk_v > 0.0f ? SHOWS[s_show].walk_v : SHOW_VMAX;
    float v = d < 3.0f ? 0.0f : fminf(vmax, sqrtf(2.0f * SHOW_ACC * 0.8f * d));
    const float gx = d > 1e-3f ? v * dx / d : 0.0f, gy = d > 1e-3f ? v * dy / d : 0.0f;
    s_dm_v  += clampf(gx - s_dm_v,  -SHOW_ACC * dt, SHOW_ACC * dt);
    s_dm_vy += clampf(clampf(gy, -VY_MAX, VY_MAX) - s_dm_vy, -SHOW_ACC * dt, SHOW_ACC * dt);
    walk_legs(s_dm_v, s_dm_vy, 0.0f, dt, deg);
    return d < 3.0f && fabsf(s_dm_v) < 5.0f && fabsf(s_dm_vy) < 5.0f;
}
/* start a turn of 'rad' (+ = left; 2 pi = a full spin) */
static void dm_turn_start(float rad) { s_dm_turn_left = rad; s_dm_th_prev = s_odo_th; s_dm_w = 0.0f; }
/* turn what is left with a smooth turn-rate profile; 1 when done and still */
static int dm_turn(float dt, float deg[13])
{
    s_dm_turn_left -= wrap_pi(s_odo_th - s_dm_th_prev);
    s_dm_th_prev = s_odo_th;
    const float left = s_dm_turn_left;
    float w = fminf(SHOW_WMAX, sqrtf(2.0f * SHOW_WACC * 0.8f * fabsf(left)));
    if (fabsf(left) < 0.02f) w = 0.0f;
    w = left >= 0.0f ? w : -w;
    s_dm_w += clampf(w - s_dm_w, -SHOW_WACC * dt, SHOW_WACC * dt);
    walk_legs(0.0f, 0.0f, s_dm_w, dt, deg);
    return fabsf(left) < 0.02f && fabsf(s_dm_w) < 0.05f;
}
/* the way back to the start, along the way the dog faces (+ = ahead of it) */
static float dm_home_left(void)
{
    return (s_dm_x0 - s_odo_x) * cosf(s_odo_th) + (s_dm_y0 - s_odo_y) * sinf(s_odo_th);
}

/* drifted while walking: back inside the reach around the spot (tools/test_show: x +-20 mm, y +-10: further in, the
 * wide-open lower jaw reaches the front leg with tall things; further out, out of reach) */
static void dm_clamp_spot(const show_t *sh)
{
    s_obj_x = clampf(s_obj_x, sh->spot_x - 20.0f, sh->spot_x + 20.0f);
    s_obj_y = clampf(s_obj_y, sh->spot_y - 10.0f, sh->spot_y + 10.0f);
}
/* on the way back: first undo the turn that put the object on its left (v10), then RET_BACK walks back backwards;
 * RET_TURN turns to face the start (the shorter way round), walks, turns back */
static void dm_head_home(const show_t *sh)
{
    float a = s_dm_side;
    if (sh->ret == RET_TURN) a = s_dm_side > 0.0f ? s_dm_side - 3.14159265f : 3.14159265f;
    if (fabsf(a) > 0.02f) { dm_turn_start(a); dm_go(DM_TURN1); } else dm_go(DM_BACK);
}

static void show_start(int idx, float dist_from_face, float obj_h)
{
    arm_status_t a; arm_status(&a);
    if (idx < 0 || idx >= N_SHOWS) idx = 0;
    if (s_holding || !a.online || !a.st.calibrated) {
        ESP_LOGW(TAG, "show: %s", s_holding ? "holding something - put it down first" : "the arm is not connected / calibrated");
        return;
    }
    arm_anim_stop(); s_anim = -1;
    set_mode(MO_SHOW);
    s_show = idx;
    s_dm_phase = 0; s_dm_side = 0.0f;
    if (SHOWS[idx].side == SIDE_LEFT) {                          /* on its left: d from the side of its legs (58 mm) */
        s_obj_x = SHOWS[idx].spot_x;
        s_obj_y = 58.0f + clampf(dist_from_face, 0.0f, 800.0f);
        s_dm_phase = 1;
    } else {
        s_obj_x = 95.0f + clampf(dist_from_face, 30.0f, 800.0f); /* the face (screen) is 95 mm ahead of the middle */
        s_obj_y = PICK_SPOT_Y;
    }
    s_pk_k = SHOWS[idx].pick_k > 0.1f ? SHOWS[idx].pick_k : 1.0f;
    s_dm_vy = 0.0f;
    s_obj_h = clampf(obj_h, 5.0f, 80.0f); s_assist = 0; s_pick_err = 0;
    s_dm_x0 = s_odo_x; s_dm_y0 = s_odo_y; s_dm_v = 0.0f; s_dm_w = 0.0f;
    arm_cmd(PA_C_ENABLE, 0, 0, 0);
    arm_grip_current(0);
    arm_hold_grip(0.0f);
    arm_set_floor(arm6_floor_z(s_height));
    if (SHOWS[idx].cartoon) { s_dm_flow = -1; arm_go(&ARM6_POSE_CARRY, 1000); face(0); }
    else { dm_flow(SHOWS[idx].walk, 1000); face(3); }
    dm_go(DM_HELLO);
}

/* the body while it presents: a sway (roll + yaw) or a bounce (up-down + roll), faded with the arm's amp */
static void dm_body(int kind, float t, body_pose_t *b)
{
    const float w = 6.2831853f, a = s_dm_amp;
    memset(b, 0, sizeof *b);
    if (kind == BODY_SWAY) { b->roll = a * 5.0f * sinf(w * t / 1.6f); b->yaw = a * 5.0f * sinf(w * t / 3.2f); }
    else if (kind == BODY_ALL) {                     /* all six: forward/back, sideways, up/down, roll, pitch, turn */
        b->x = a * 6.0f * sinf(w * t / 2.4f);  b->y = a * 5.0f * sinf(w * t / 3.0f + 0.7f);
        b->z = -a * 4.0f * (0.5f - 0.5f * cosf(w * t / 1.2f));
        b->roll = a * 4.0f * sinf(w * t / 1.6f); b->pitch = a * 4.0f * sinf(w * t / 2.0f + 1.3f);
        b->yaw = a * 5.0f * sinf(w * t / 3.2f + 2.1f);
    }
    else if (kind == BODY_BOUNCE) { b->z = -a * 6.0f * (0.5f - 0.5f * cosf(w * t / 0.9f)); b->roll = a * 4.0f * sinf(w * t / 1.8f); }
}

static void show_tick(float dt, float deg[13])
{
    const show_t *sh = &SHOWS[s_show];
    const body_pose_t b0 = { 0 };
    body_pose_t b = { 0 };
    s_dm_t += dt;
    switch (s_dm) {
    case DM_HELLO:                                      /* stand; the arm reaches its flow's pose, then the flow fades in */
        legs_from_body(&b0, s_height, deg);
        if (sh->cartoon) { if (s_dm_t > 1.05f) gag_start2(G_HELLO, -G_DOUBLETAKE - 1, DM_WALK + 100); break; }
        if (s_dm_t > 1.05f) dm_stream(1.0f, dt);
        if (s_dm_t > 3.4f) { face(5); s_dm_v = 0.0f; dm_go(DM_WALK); }
        break;
    case DM_WALK: {                                     /* to the object (ahead and/or sideways), flowing; fades out on arrival */
        const float tx = s_dm_phase ? sh->spot_x : PICK_APPROACH, ty = s_dm_phase ? sh->spot_y : 0.0f;
        const float dx = s_obj_x - tx, dy = s_obj_y - ty;
        dm_stream(sqrtf(dx * dx + dy * dy) > 70.0f ? 1.0f : 0.0f, dt);
        if (dm_walk2(dx, dy, dt, deg) && s_dm_amp < 0.02f) {
            if (s_dm_phase) dm_go(DM_SETTLE);
            else {                                      /* v10: in front of it: turn right, so it is on its left */
                s_dm_phase = 1; s_dm_side = atan2f(sh->spot_y, sh->spot_x);
                dm_turn_start(-s_dm_side); dm_go(DM_SIDETURN);
            }
        }
        break; }
    case DM_SIDETURN:
        if (dm_turn(dt, deg)) { s_dm_v = 0.0f; s_dm_vy = 0.0f; dm_go(DM_WALK); }
        break;
    case DM_SETTLE:                                     /* stop; the arm goes to the carry pose first (a safe way down) */
        walk_legs(0.0f, 0.0f, 0.0f, dt, deg);
        if (sh->cartoon) {                              /* stop first, then the wind-up, then the swoop */
            if (!s_stepping && s_dm_t > 0.3f) gag_start(G_WINDUP, DM_SETTLE + 100);
            break;
        }
        if (!s_dm_once) { s_dm_once = 1; s_dm_flow = -1; arm_go(&ARM6_POSE_CARRY, 900); }
        if (!s_stepping && s_dm_t > 0.95f) {
            start_blend(700);
            dm_clamp_spot(sh);
            s_dm_flow = -1;
            pick_go(PK_CROUCH);
            dm_go(DM_PICK);
        }
        break;
    case DM_PICK:                                       /* the normal pick: crouch, reach, close, check, lift */
        pick_tick(dt, deg);
        if (s_pk == PK_HOLDING) {
            if (sh->cartoon) {
                if (sh->drop_back) gag_start2(G_LIFT, -G_TOSS - 1, DM_DONE);   /* ta-da, then toss it behind */
                else gag_start(G_LIFT, DM_PRESENT + 100);
            }
            else { dm_flow(sh->present, 1200); face(3); dm_go(DM_PRESENT); }
        }
        else if (s_pk == PK_IDLE) {                     /* missed: back anyway, empty-handed */
            face(4);
            dm_flow(sh->walk, 1000);
            dm_go(DM_TO_CARRY);
        }
        return;
    case DM_PRESENT:                                    /* show what it got (body joins in) */
        arm_set_floor(arm6_floor_z(s_height));
        if (s_dm_t > 1.25f) dm_stream(s_dm_t < 4.0f ? 1.0f : 0.0f, dt);
        dm_body(sh->body, s_dm_ft, &b);
        legs_from_body(&b, s_height, deg);
        if (s_dm_t > 5.4f && s_dm_amp < 0.02f) {
            if (sh->drop_back) gag_start(G_PLACE, DM_DONE);   /* round behind, and put it down there */
            else { dm_flow(sh->carry, 1000); dm_go(DM_TO_CARRY); }
        }
        break;
    case DM_TO_CARRY:                                   /* stand still while the arm settles into its carry pose */
        legs_from_body(&b0, s_height, deg);
        if (s_dm_t > 1.05f) {
            s_dm_v = 0.0f; s_dm_w = 0.0f;
            dm_head_home(sh);
        }
        break;
    case DM_TURN1:                                      /* turn round, carrying it */
        dm_stream(s_holding ? sh->carry_amp : 0.5f, dt);
        if (dm_turn(dt, deg)) { s_dm_v = 0.0f; dm_go(DM_BACK); }
        break;
    case DM_BACK: {                                     /* to the start (backwards, or forwards after turning round) */
        const float left = dm_home_left();
        const int last = sh->ret != RET_TURN;           /* the last leg: the flow fades out as it arrives */
        dm_stream(fabsf(left) > 60.0f || !last ? (s_holding ? sh->carry_amp : 0.5f) : 0.0f, dt);
        if (dm_walk(left, dt, deg) && (!last || s_dm_amp < 0.02f)) {
            s_dm_w = 0.0f;
            if (sh->ret == RET_TURN) { dm_turn_start(3.14159265f); dm_go(DM_TURN2); }
            else dm_go(DM_BACK_SETTLE);
        }
        break; }
    case DM_TURN2: {                                    /* turn back to face the way it started */
        const float left = fabsf(s_dm_turn_left);
        dm_stream(left > 0.5f ? (s_holding ? sh->carry_amp : 0.5f) : 0.0f, dt);
        if (dm_turn(dt, deg) && s_dm_amp < 0.02f) dm_go(DM_BACK_SETTLE);
        break; }
    case DM_BACK_SETTLE:
        walk_legs(0.0f, 0.0f, 0.0f, dt, deg);
        if (!s_stepping && s_dm_t > 0.5f) {
            if (!s_holding) { arm_go(&ARM6_POSE_HOME, 1100); s_dm_flow = -1; dm_go(DM_DONE); break; }
            if (sh->cartoon) { gag_start(G_PROUD, DM_DONE); break; }
            const int f = sh->end == END_SPIN ? FH_HIGH : sh->end == END_OFFER ? FH_OFFER
                        : sh->end == END_SWEEP ? FH_SHOWALL : FH_PRESENT;
            dm_flow(f, 1200);
            face(3);
            dm_turn_start(2.0f * 3.14159265f);           /* END_SPIN: one full turn */
            dm_go(DM_END);
        }
        break;
    case DM_END:                                        /* the ending, still holding it */
        switch (sh->end) {
        case END_SPIN:                                  /* a victory spin with it held high */
            if (s_dm_t < 1.25f) { legs_from_body(&b0, s_height, deg); s_dm_th_prev = s_odo_th; break; }
            dm_stream(fabsf(s_dm_turn_left) > 0.6f ? 0.5f : 0.0f, dt);
            if (s_dm_once) { walk_legs(0.0f, 0.0f, 0.0f, dt, deg); if (!s_stepping && s_dm_amp < 0.02f) dm_go(DM_DONE); }
            else if (dm_turn(dt, deg)) s_dm_once = 1;
            break;
        case END_OFFER: {                               /* holds it out and leans in: "here you are" */
            const float u = clampf((s_dm_t - 0.6f) / 1.4f, 0.0f, 1.0f), d = clampf((s_dm_t - 4.2f) / 1.2f, 0.0f, 1.0f);
            b.pitch = -6.0f * (body_minjerk(u) - body_minjerk(d));
            b.x = 8.0f * (body_minjerk(u) - body_minjerk(d));
            legs_from_body(&b, s_height, deg);
            if (s_dm_t > 1.25f) dm_stream(s_dm_t < 3.6f ? 1.0f : 0.0f, dt);
            if (s_dm_t > 5.6f) dm_go(DM_DONE);
            break; }
        case END_SWEEP:                                 /* one wide, slow sweep: shows it to everyone */
            legs_from_body(&b0, s_height, deg);
            if (s_dm_t > 1.25f) dm_stream(s_dm_t < 4.2f ? 1.0f : 0.0f, dt);
            if (s_dm_t > 6.0f && s_dm_amp < 0.02f) dm_go(DM_DONE);
            break;
        case END_NOD: {                                 /* two nods: "delivered" */
            const float u = clampf((s_dm_t - 1.3f) / 2.4f, 0.0f, 1.0f);
            b.pitch = -5.0f * sinf(2.0f * 3.14159265f * u) * sinf(3.14159265f * u);
            legs_from_body(&b, s_height, deg);
            if (s_dm_t > 1.25f) dm_stream(s_dm_t < 3.4f ? 0.6f : 0.0f, dt);
            if (s_dm_t > 4.6f && s_dm_amp < 0.02f) dm_go(DM_DONE);
            break; }
        default: {                                      /* END_BOW: a slow bow */
            const float u = clampf((s_dm_t - 1.2f) / 2.4f, 0.0f, 1.0f);
            b.pitch = -7.0f * sinf(3.14159265f * u);
            legs_from_body(&b, s_height, deg);
            if (s_dm_t > 1.25f) dm_stream(s_dm_t < 3.4f ? 0.5f : 0.0f, dt);
            if (s_dm_t > 4.4f && s_dm_amp < 0.02f) dm_go(DM_DONE);
            break; }
        }
        break;
    case DM_GAG: {                                      /* a cartoon gag, then where it leads */
        body_pose_t gb;
        const int over = gag_tick(dt, &gb);
        legs_from_body(&gb, s_height, deg);
        arm_set_floor(arm6_floor_z(s_height + gb.z));      /* the body goes down: the floor comes up to the hand */
        if (!over) break;
        const int nx = s_gag_next;
        if (nx < 0) { gag_start(-nx - 1, s_gag_next2); break; }                /* the next gag straight away */
        if (nx == DM_WALK + 100) {                       /* after the double-take: sneak up, glancing around */
            s_dm_flow = SHOWS[s_show].walk; s_dm_amp = 0.0f; s_dm_ft = 0.0f; s_dm_v = 0.0f;
            face(18); dm_go(DM_WALK);
        } else if (nx == DM_SETTLE + 100) {              /* after the wind-up: the swoop and the grab */
            start_blend((int)(700 * sh->pick_k));
            dm_clamp_spot(sh);
            pick_go(PK_CROUCH);
            face(5);
            dm_go(DM_PICK);
        } else if (nx == DM_PRESENT + 100) {             /* after the ta-da: strut home, swinging it */
            s_dm_flow = sh->carry; s_dm_amp = 0.0f; s_dm_ft = 0.0f;
            s_dm_v = 0.0f; s_dm_w = 0.0f;
            dm_head_home(sh);
        } else dm_go(nx);
        break; }
    default:                                            /* done: a normal stand; still holding it - "Put down" lets go */
        s_dm = DM_OFF; s_dm_flow = -1;
        if (s_holding) s_pk = PK_HOLDING;
        set_mode(MO_STAND);
        face(0);
        legs_from_body(&b0, s_height, deg);
        break;
    }
}

/* ---- requests ---- */
static void take_requests(void)
{
    int rq; int ri; float rf[4];
    taskENTER_CRITICAL(&s_mux); rq = s_rq; ri = s_rq_i; memcpy(rf, s_rq_f, sizeof rf); s_rq = RQ_NONE; taskEXIT_CRITICAL(&s_mux);
    switch (rq) {
    case RQ_SHOW: if (s_mode != MO_SHOW) show_start(ri, rf[0], rf[1]); break;
    case RQ_STAND:
        if (s_mode == MO_SHOW) {                    /* stop the demo where it is */
            s_dm = DM_OFF;
            arm_go(s_holding ? &SHOW_BASE[FH_SWAY] : &ARM6_POSE_HOME, 1000);
            s_dm_flow = -1;
            if (!s_holding) { arm_grip_current(0); s_pk = PK_IDLE; } else s_pk = PK_HOLDING;
            arm_set_floor(arm6_floor_z(s_height));
        }
        if (s_mode == MO_PICK && s_pk != PK_IDLE && s_pk != PK_HOLDING) {
            if (s_holding) { s_pk = PK_HOLDING; arm_set_floor(arm6_floor_z(s_height)); }   /* keeps it in the hand */
            else { s_pk = PK_IDLE; arm_go(&ARM6_POSE_HOME, 1000); }
        }
        set_mode(MO_STAND); break;
    case RQ_WALK_ON:  set_mode(MO_WALK); face(0); break;
    case RQ_WALK_OFF: if (s_mode == MO_WALK) set_mode(MO_STAND); break;
    case RQ_DANCE:    if (!s_holding) dance_start(ri); break;
    case RQ_LIMP:     arm_anim_stop(); set_mode(MO_LIMP); break;
    case RQ_STUDIO_ON:  arm_anim_stop(); memset(s_studio, 0, sizeof s_studio); set_mode(MO_STUDIO); break;
    case RQ_STUDIO_OFF: if (s_mode == MO_STUDIO) set_mode(MO_STAND); break;
    case RQ_PICK:     if (!s_holding) pick_start(rf[0], rf[1], rf[2], ri); break;
    case RQ_GRAB:     if (s_mode == MO_PICK && s_pk == PK_ASSIST) { arm_grip_current(0); pick_arm(0.0f, PICK_OPEN, 700); pick_go(PK_DOWN); } break;
    case RQ_DROP:     if (s_holding) { arm_anim_stop(); set_mode(MO_PICK); pick_go(PK_DROP_DOWN); } break;
    case RQ_CANCEL:
        if (s_mode == MO_PICK) {
            arm_grip_current(0);
            if (!s_holding) arm_go(&ARM6_POSE_HOME, 1000);
            s_pk = s_holding ? PK_HOLDING : PK_IDLE;
            arm_set_floor(arm6_floor_z(s_height));
            set_mode(MO_STAND);
        }
        break;
    case RQ_ANIM:
        if (s_holding || s_mode == MO_SHOW) break;
        if (ri < 0 || ri >= N_ARM_ANIMS) { arm_anim_stop(); s_anim = -1; }
        else { arm_anim_play(ARM_ANIMS[ri].k, ARM_ANIMS[ri].n, 1); s_anim = ri; }
        break;
    default: break;
    }
}

static void task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    int64_t t_prev = now_us(), t_text = 0;
    const body_pose_t b0 = { 0 };
    legs_from_body(&b0, s_height, s_out);
    face(23);
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(TICK_MS));
        const int64_t t = now_us();
        const float dt = clampf((float)(t - t_prev) / 1e6f, 0.005f, 0.05f);
        t_prev = t;
        take_requests();
        if (s_save_due && t >= s_save_due && !s_stepping) { s_save_due = 0; save_settings(); }
        s_height += clampf(s_height_cmd - s_height, -30.0f * dt, 30.0f * dt);   /* height glides, 30 mm/s */

        float deg[13] = { 0 };
        float vx = 0, vy = 0, wz = 0;
        if (t - s_joy_us < JOY_TIMEOUT_US) { vx = s_vx; vy = s_vy; wz = s_wz; }
        switch (s_mode) {
        case MO_WALK:
            walk_legs(vx, vy, wz, dt, deg);
            break;
        case MO_DANCE:
            dance_tick(dt, deg);
            break;
        case MO_PICK:
            pick_tick(dt, deg);
            break;
        case MO_SHOW:
            show_tick(dt, deg);
            break;
        case MO_STUDIO: {
            legs_from_body(&b0, s_height, deg);
            for (int i = 1; i <= 12; i++) deg[i] += s_studio[i];
            break; }
        case MO_LIMP:
            for (int i = 1; i <= 12; i++) deg[i] = servos_meas_ik_deg(i);
            break;
        default: {                                   /* STAND: the body glides to its target pose */
            float *c = &s_body.x;
            const float *g = &s_body_tgt.x;
            for (int i = 0; i < 6; i++) c[i] += clampf(g[i] - c[i], -60.0f * dt, 60.0f * dt);   /* 60 mm/s, 60 deg/s */
            legs_from_body(&s_body, s_height, deg);
            arm_set_floor(arm6_floor_z(s_height + s_body.z));
            s_cvx = s_cvy = s_cwz = 0.0f;
            break; }
        }
        /* blend after a mode change */
        if (s_blend_ms > 0) {
            const float u = (float)(t - s_blend_t0) / 1000.0f / (float)s_blend_ms;
            if (u >= 1.0f) s_blend_ms = 0;
            else {
                const float w = body_minjerk(u);
                for (int i = 1; i <= 12; i++) deg[i] = s_from[i] + (deg[i] - s_from[i]) * w;
            }
        }
        memcpy(s_out, deg, sizeof deg);
        servos_set_deg(deg);                         /* limp: the measured angles, under a cap so low the legs move freely */
        servos_flush();
        arm_tick();

        if (t - t_text > 1000000) {                  /* the line under the eyes */
            t_text = t;
            arm_status_t as;
            arm_status(&as);
            char b[48];
            const char *ip = net_router_ip()[0] ? net_router_ip() : "192.168.4.1";
            if (as.online) snprintf(b, sizeof b, "%s  arm %.1f ms", ip, (double)as.rtt_ms);
            else snprintf(b, sizeof b, "%s  arm: not found", ip);
            face_gif_set_text(b);
        }
    }
}

void motion_start(void)
{
    load_settings();
    xTaskCreatePinnedToCore(task, "motion", 8192, NULL, 22, NULL, 1);
}

void motion_get(motion_state_t *s)
{
    memset(s, 0, sizeof *s);
    s->mode = s_mode; s->mode_name = MODE_NAMES[s_mode];
    s->vx = s_cvx; s->vy = s_cvy; s->wz = s_cwz; s->stepping = s_stepping;
    s->height = s_height_cmd; s->body = s_body_tgt;
    s->dance = s_mode == MO_DANCE ? s_dance : -1;
    s->dance_t = s_dt;
    s->dance_len = s->dance >= 0 ? (float)DANCES[s->dance].k[DANCES[s->dance].n - 1].t_ms / 1000.0f : 0.0f;
    s->arm_anim = arm_anim_busy() ? s_anim : -1;
    s->pick = s_pk; s->pick_text = PICK_TEXT[s_pk];
    s->obj_x = s_obj_x; s->obj_y = s_obj_y;
    s->spot_x = s_spot[0]; s->spot_y = s_spot[1]; s->spot_z = s_spot[2];
    s->grip_meas = s_grip_meas; s->holding = s_holding;
    s->odo_x = s_odo_x; s->odo_y = s_odo_y; s->odo_th = s_odo_th;
    s->fwd_k = s_fwd_k; s->turn_k = s_turn_k; s->pick_err = s_pick_err;
    s->show = s_mode == MO_SHOW ? s_dm : 0; s->show_text = DEMO_TEXT[s->show]; s->show_idx = s_mode == MO_SHOW ? s_show : -1;
}

static void request(int rq, int i, float a, float b, float c)
{
    taskENTER_CRITICAL(&s_mux);
    s_rq = rq; s_rq_i = i; s_rq_f[0] = a; s_rq_f[1] = b; s_rq_f[2] = c;
    taskEXIT_CRITICAL(&s_mux);
    for (int k = 0; k < 20 && s_rq != RQ_NONE; k++) vTaskDelay(pdMS_TO_TICKS(5));   /* the motion task takes it */
}

void motion_stand(void) { request(RQ_STAND, 0, 0, 0, 0); }
void motion_walk(int on) { request(on ? RQ_WALK_ON : RQ_WALK_OFF, 0, 0, 0, 0); }
void motion_joy(float vx, float vy, float wz)
{
    s_vx = clampf(vx, -VX_MAX, VX_MAX); s_vy = clampf(vy, -VY_MAX, VY_MAX); s_wz = clampf(wz, -WZ_MAX, WZ_MAX);
    s_joy_us = now_us();
}
void motion_set_height(float h) { s_height_cmd = clampf(h, 45.0f, 85.0f); save_later(); }
void motion_set_body(const body_pose_t *b)
{
    body_pose_t c = *b;
    c.x = clampf(c.x, -25.0f, 25.0f); c.y = clampf(c.y, -25.0f, 25.0f); c.z = clampf(c.z, -25.0f, 15.0f);
    c.roll = clampf(c.roll, -15.0f, 15.0f); c.pitch = clampf(c.pitch, -15.0f, 15.0f); c.yaw = clampf(c.yaw, -15.0f, 15.0f);
    s_body_tgt = c;
}
void motion_dance(int idx) { request(RQ_DANCE, idx, 0, 0, 0); }
void motion_limp(void) { request(RQ_LIMP, 0, 0, 0, 0); }
void motion_studio(int on) { request(on ? RQ_STUDIO_ON : RQ_STUDIO_OFF, 0, 0, 0, 0); }
void motion_studio_delta(int id, float deg) { if (id >= 1 && id <= 12) s_studio[id] = clampf(deg, -40.0f, 40.0f); }
void motion_arm_anim(int idx) { request(RQ_ANIM, idx, 0, 0, 0); }
void motion_show(int idx, float dist_from_face, float obj_h) { request(RQ_SHOW, idx, dist_from_face, obj_h, 0); }
void motion_pick(float ox, float oy, float h, int assist) { request(RQ_PICK, assist, ox, oy, h); }
void motion_pick_nudge(float dx, float dy, float dz)
{
    if (s_mode != MO_PICK || s_pk != PK_ASSIST) return;
    s_spot[0] += clampf(dx, -20.0f, 20.0f); s_spot[1] += clampf(dy, -20.0f, 20.0f); s_spot[2] += clampf(dz, -20.0f, 20.0f);
    arm6_pose_t used;
    s_pick_err = arm_go_xyz(s_spot[0], s_spot[1], s_spot[2] + 45.0f, 90.0f, PICK_OPEN, 300, &used);
}
void motion_pick_grab(void) { request(RQ_GRAB, 0, 0, 0, 0); }
void motion_pick_drop(void) { request(RQ_DROP, 0, 0, 0, 0); }
void motion_pick_cancel(void) { request(RQ_CANCEL, 0, 0, 0, 0); }
void motion_set_squeeze(int mA)
{
    s_squeeze = mA < 200 ? 200 : mA > 1200 ? 1200 : mA;
    if (s_holding) {                                   /* holding now: squeeze harder / softer at once */
        arm_grip_current(s_squeeze);
        arm_go(arm_target(), 300);
    }
    save_later();
}
int motion_squeeze(void) { return s_squeeze; }
void motion_set_odo(float f, float t) { s_fwd_k = clampf(f, 0.3f, 2.0f); s_turn_k = clampf(t, 0.3f, 2.0f); save_later(); }
void motion_reset_odo(void) { s_odo_x = s_odo_y = s_odo_th = 0.0f; }
