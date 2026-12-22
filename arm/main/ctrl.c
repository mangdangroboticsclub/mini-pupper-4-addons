/* ctrl.c - see ctrl.h */
#include "ctrl.h"
#include "bus6.h"
#include "arm6_kin.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

#define TAG "CTRL"

#define TICK_MS       5            /* 200 Hz                                                            */
#define RAW_MARGIN    5.0f         /* stay this far from the ends of a motor's travel, deg              */
#define RANGE_DEF     310.0f       /* a motor's travel when the board does not say (range_position_deg)  */
#define V_ARM         300.0f       /* deg/s cap per motor at speed 100 %                                */
#define V_FINGER      400.0f
#define A_MAX         6000.0f      /* deg/s^2                                                           */
#define V_ARM_FAST    600.0f       /* PA_P_FAST (the throw's stroke, a fraction of a second): top speed,  */
#define V_FINGER_FAST 800.0f       /*   whatever the speed setting                                        */
#define A_FAST        18000.0f
#define CUR_FAST      1200         /*   and at least this much current on every motor                     */
#define V_HOLD        60.0f        /* calibration jogs                                                  */
#define CUR_ARM_DEF   800
#define CUR_GRIP_DEF  400
#define CUR_CAL       500
#define CUR_MIN       100
#define CUR_MAX       1500
#define T_FAULT_C     65.0f
#define STUCK_DEG     15.0f
#define STUCK_MS      1000
#define BAD_RUN       60           /* unanswered frames in a row (0.3 s) -> limp                         */
#define WIGGLE_S      0.9f
#define WIGGLE_DEG    12.0f

/* ---- calibration ---- */
typedef struct {
    uint8_t map[6];
    int8_t  sign[6];
    float   zero[6];
    uint8_t calibrated, zmask;
    int16_t cur_mA, grip_mA, speed_pct;
} cal_t;
static cal_t s_cal;

/* ---- state (owned by the control task; read under the lock) ---- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static int   s_mode = PA_M_LIMP, s_fault = PA_F_NONE, s_fault_motor = 0, s_boards = 0;
static float s_range[6];
static float s_meas[6], s_cmd[6], s_vel[6], s_hold[6];      /* raw motor angles, deg (index = motor - 1) */
static int   s_mA[6];
static float s_temp[6];
static int   s_bad[2];
static uint32_t s_stuck_ms[6];
static float s_jt0[6], s_jt1[6], s_seg_t, s_seg_T;         /* joint-space segment J(t): jt0 -> jt1 over T s   */
static int   s_seg_lin;
static int   s_fast;                                        /* the last accepted POSE asked for PA_P_FAST      */
static int   s_seg_err0;                                    /* limits the START of the segment was already past */
static float s_jnow[6];                                     /* the joint target this tick (after the limits)  */
static int   s_limit_err;
static int   s_grip_override;                               /* finger cap from the last POSE, 0 = default     */
static int   s_wig_m;                                       /* wiggle: motor 1..6, 0 = none                    */
static float s_wig_t;
static int   s_cal_dirty = 1;
static char  s_msg[96] = "starting";

/* ---- requests (from the link task) ---- */
static volatile int s_rq_pose;
static pa_pose_t    s_rq_pose_v;
#define CMDQ 8
static pa_cmd_t     s_cmdq[CMDQ];
static volatile int s_cmd_w, s_cmd_r;
static volatile int s_rq_lost;

static void msg(const char *m) { strncpy(s_msg, m, sizeof s_msg - 1); s_msg[sizeof s_msg - 1] = 0; ESP_LOGI(TAG, "%s", m); }

static void cal_defaults(cal_t *c)
{
    for (int j = 0; j < 6; j++) { c->map[j] = (uint8_t)(j + 1); c->sign[j] = 1; c->zero[j] = 155.0f; }
    c->calibrated = 0; c->zmask = 0;
    c->cur_mA = CUR_ARM_DEF; c->grip_mA = CUR_GRIP_DEF; c->speed_pct = 100;
}

static bool cal_valid(const cal_t *c)
{
    int seen = 0;
    for (int j = 0; j < 6; j++) {
        if (c->map[j] < 1 || c->map[j] > 6 || (seen & (1 << c->map[j]))) return false;
        seen |= 1 << c->map[j];
        if (c->sign[j] != 1 && c->sign[j] != -1) return false;
        if (!(c->zero[j] >= 0.0f && c->zero[j] <= 360.0f)) return false;
    }
    return c->cur_mA >= CUR_MIN && c->cur_mA <= CUR_MAX && c->grip_mA >= CUR_MIN && c->grip_mA <= CUR_MAX &&
           c->speed_pct >= 10 && c->speed_pct <= 200;
}

static void cal_save(void)
{
    nvs_handle_t h;
    if (nvs_open("arm6", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "cal", &s_cal, sizeof s_cal);
        nvs_commit(h);
        nvs_close(h);
    }
    s_cal_dirty = 1;
}

static void cal_load(void)
{
    cal_defaults(&s_cal);
    nvs_handle_t h; cal_t c; size_t n = sizeof c;
    if (nvs_open("arm6", NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_blob(h, "cal", &c, &n) == ESP_OK && n == sizeof c && cal_valid(&c)) s_cal = c;
    nvs_close(h);
}

/* ---- raw <-> joint ---- */
static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
static float raw_lo(int m) { (void)m; return RAW_MARGIN; }
static float raw_hi(int m) { return s_range[m] - RAW_MARGIN; }

static void joints_to_raw(const float j[6], float raw[6])
{
    for (int k = 0; k < 6; k++) {
        const int m = s_cal.map[k] - 1;
        raw[m] = clampf(s_cal.zero[k] + (float)s_cal.sign[k] * j[k], raw_lo(m), raw_hi(m));
    }
}

static void raw_to_joints(const float raw[6], float j[6])
{
    for (int k = 0; k < 6; k++) j[k] = (raw[s_cal.map[k] - 1] - s_cal.zero[k]) * (float)s_cal.sign[k];
}

static float minjerk(float u) { u = clampf(u, 0.0f, 1.0f); return u * u * u * (10.0f - 15.0f * u + 6.0f * u * u); }

static void seg_eval(float out[6])
{
    float u = s_seg_T > 0.0f ? s_seg_t / s_seg_T : 1.0f;
    u = s_seg_lin ? clampf(u, 0.0f, 1.0f) : minjerk(u);
    for (int k = 0; k < 6; k++) out[k] = s_jt0[k] + (s_jt1[k] - s_jt0[k]) * u;
}

static void seg_hold_here(void)
{
    for (int k = 0; k < 6; k++) s_jt0[k] = s_jt1[k] = s_jnow[k];
    s_seg_t = s_seg_T = 0.0f;
    s_seg_err0 = 0;
}

/* ---- modes ---- */
static void go_limp(const char *why, int fault, int motor)
{
    s_mode = PA_M_LIMP; s_wig_m = 0;
    if (fault) { s_fault = fault; s_fault_motor = motor; }
    msg(why);
}

static void go_hold(int stop)
{
    for (int m = 0; m < 6; m++) { s_hold[m] = s_cmd[m]; s_vel[m] = 0.0f; }
    s_mode = stop ? PA_M_STOP : PA_M_HOLD; s_wig_m = 0;
}

static void go_follow(void)
{
    raw_to_joints(s_cmd, s_jnow);
    seg_hold_here();
    s_mode = PA_M_FOLLOW; s_wig_m = 0; s_fault = PA_F_NONE; s_limit_err = 0;
}

/* ---- commands (control task) ---- */
static void do_cmd(const pa_cmd_t *c)
{
    char b[96];
    const int j = c->i0 - 1, m = c->i0 - 1;
    switch (c->cmd) {
    case PA_C_ENABLE:
        if (s_mode == PA_M_LIMP) for (int k = 0; k < 6; k++) { s_cmd[k] = s_meas[k]; s_vel[k] = 0.0f; }
        if (s_cal.calibrated) { go_follow(); msg("enabled - following poses"); }
        else { go_hold(0); s_fault = PA_F_NONE; msg("holding - not calibrated yet: calibrate on the page"); }
        break;
    case PA_C_LIMP:  go_limp("limp (motors off)", 0, 0); break;
    case PA_C_HOLD:  if (s_mode != PA_M_LIMP) { go_hold(0); msg("holding"); } break;
    case PA_C_STOP:  if (s_mode != PA_M_LIMP) { go_hold(1); msg("STOP - holding, ENABLE to go on"); } break;
    case PA_C_SET_CURRENT:
        if (c->i0 >= CUR_MIN && c->i0 <= CUR_MAX) s_cal.cur_mA = c->i0;
        if (c->i1 >= CUR_MIN && c->i1 <= CUR_MAX) s_cal.grip_mA = c->i1;
        cal_save(); break;
    case PA_C_SPEED:
        if (c->i0 >= 10 && c->i0 <= 200) { s_cal.speed_pct = c->i0; cal_save(); }
        break;
    case PA_C_JOG_MOTOR:
        if (m < 0 || m > 5 || s_mode == PA_M_LIMP) break;
        if (s_mode == PA_M_FOLLOW) go_hold(0);
        s_hold[m] = clampf(s_hold[m] + clampf(c->f0, -30.0f, 30.0f), raw_lo(m), raw_hi(m));
        break;
    case PA_C_MOTOR_TO:
        if (m < 0 || m > 5 || s_mode == PA_M_LIMP) { msg("enable the arm first (motors are off)"); break; }
        if (s_mode == PA_M_FOLLOW) go_hold(0);
        s_hold[m] = clampf(c->f0, raw_lo(m), raw_hi(m));
        snprintf(b, sizeof b, "motor %d to %.0f deg", m + 1, (double)s_hold[m]); msg(b);
        break;
    case PA_C_JOG_JOINT: {
        if (j < 0 || j > 5 || s_mode == PA_M_LIMP) break;
        if (s_mode == PA_M_FOLLOW) go_hold(0);
        const int mm = s_cal.map[j] - 1;
        s_hold[mm] = clampf(s_hold[mm] + (float)s_cal.sign[j] * clampf(c->f0, -30.0f, 30.0f), raw_lo(mm), raw_hi(mm));
        break; }
    case PA_C_WIGGLE:
        if (m < 0 || m > 5 || s_mode == PA_M_LIMP) break;
        if (s_mode == PA_M_FOLLOW) go_hold(0);
        s_wig_m = m + 1; s_wig_t = 0.0f;
        snprintf(b, sizeof b, "wiggling motor %d", m + 1); msg(b);
        break;
    case PA_C_FLIP:
        if (j < 0 || j > 5) break;
        {
            /* a zero already saved keeps meaning the same motor angle at the reference pose:
             * raw_ref = zero + sign * Jref  ->  new zero = raw_ref - (-sign) * Jref                    */
            float jref[6];
            arm6_joints(&ARM6_POSE_REF, jref);
            if (s_cal.zmask & (1 << j)) s_cal.zero[j] += 2.0f * (float)s_cal.sign[j] * jref[j];
            s_cal.sign[j] = (int8_t)-s_cal.sign[j];
        }
        cal_save();
        snprintf(b, sizeof b, "J%d direction flipped (now %+d)", j + 1, s_cal.sign[j]); msg(b);
        break;
    case PA_C_SET_MAP: {
        cal_t t = s_cal;
        for (int k = 0; k < 6; k++) t.map[k] = c->b[k];
        if (!cal_valid(&t)) { msg("map refused: each motor 1..6 exactly once"); break; }
        s_cal = t; s_cal.calibrated = 0; s_cal.zmask = 0; cal_save();
        if (s_mode == PA_M_FOLLOW) go_hold(0);
        msg("new motor map saved - set the zero again");
        break; }
    case PA_C_SET_ZERO: {
        float jref[6];
        arm6_joints(&ARM6_POSE_REF, jref);
        for (int k = 0; k < 6; k++) s_cal.zero[k] = s_meas[s_cal.map[k] - 1] - (float)s_cal.sign[k] * jref[k];
        s_cal.zmask = 0x3F; s_cal.calibrated = 1; cal_save();
        msg("zero saved for all six joints - calibrated");
        break; }
    case PA_C_SET_ZERO_ONE: {
        if (j < 0 || j > 5) break;
        float jref[6];
        arm6_joints(&ARM6_POSE_REF, jref);
        s_cal.zero[j] = s_meas[s_cal.map[j] - 1] - (float)s_cal.sign[j] * jref[j];
        s_cal.zmask |= (uint8_t)(1 << j);
        if (s_cal.zmask == 0x3F) s_cal.calibrated = 1;
        cal_save();
        snprintf(b, sizeof b, "zero of J%d saved%s", j + 1, s_cal.calibrated ? " - calibrated" : ""); msg(b);
        break; }
    case PA_C_GET_CAL: s_cal_dirty = 1; break;
    case PA_C_RESET_CAL:
        cal_defaults(&s_cal); cal_save();
        if (s_mode == PA_M_FOLLOW) go_hold(0);
        msg("calibration reset to the defaults");
        break;
    case PA_C_PARAM:
        if (s_mode == PA_M_FOLLOW) break;
        snprintf(b, sizeof b, "motor %d param %d = %.2f: %s", c->i0, c->i1, (double)c->f0,
                 bus6_set_param(c->i0, c->i1, c->f0) ? "ok" : "no answer");
        msg(b);
        if (c->i1 == 3 && c->i0 >= 1 && c->i0 <= 6 && c->f0 > 100.0f && c->f0 <= 360.0f) s_range[c->i0 - 1] = c->f0;
        break;
    case PA_C_SWAP_MODULES: {
        go_limp("limp - swapping base and wrist connectors", 0, 0);
        bus6_swap();
        /* motors 1-3 <-> 4-6: the calibration keeps pointing at the same physical motors */
        for (int k = 0; k < 6; k++) s_cal.map[k] = (uint8_t)((s_cal.map[k] + 2) % 6 + 1);
        for (int m = 0; m < 3; m++) { const float r = s_range[m]; s_range[m] = s_range[m + 3]; s_range[m + 3] = r; }
        cal_save();
        snprintf(b, sizeof b, "base module now CN%d, wrist CN%d (calibration kept)", bus6_cn(0), bus6_cn(1)); msg(b);
        break; }
    case PA_C_SAVE_PARAMS:
        if (s_mode == PA_M_FOLLOW) break;
        msg(bus6_save_params(0) && bus6_save_params(1) ? "motor boards saved their parameters" : "a motor board did not answer");
        break;
    default: break;
    }
}

/* ---- the tick ---- */
/* a line in the monitor every 2 s while poses come in (or get refused): what the arm got and where it is */
static int s_dbg_poses, s_dbg_refused, s_dbg_err;
static float s_dbg_t;
static void debug_line(float dt)
{
    s_dbg_t += dt;
    if (s_dbg_t < 2.0f) return;
    s_dbg_t = 0.0f;
    if (!s_dbg_poses && !s_dbg_refused && !s_limit_err) return;
    static const char *M[] = { "limp", "hold", "follow", "STOP" };
    float j[6]; arm6_pose_t m, t;
    raw_to_joints(s_meas, j); arm6_from_joints(j, &m);
    arm6_from_joints(s_jt1, &t);
    ESP_LOGI(TAG, "%s: %d poses in 2 s, %d refused%s%s | target %.0f %.0f %.0f %.0f %.0f %.0f | measured %.0f %.0f %.0f %.0f %.0f %.0f",
             M[s_mode & 3], s_dbg_poses, s_dbg_refused, s_dbg_err || s_limit_err ? " - limit: " : "",
             s_dbg_err || s_limit_err ? arm6_err_text(s_dbg_err ? s_dbg_err : s_limit_err) : "",
             (double)t.yaw, (double)t.sh, (double)t.flex, (double)t.roll, (double)t.pitch, (double)t.grip,
             (double)m.yaw, (double)m.sh, (double)m.flex, (double)m.roll, (double)m.pitch, (double)m.grip);
    s_dbg_poses = s_dbg_refused = s_dbg_err = 0;
}

static void tick(float dt)
{
    debug_line(dt);
    /* requests */
    while (s_cmd_r != s_cmd_w) { do_cmd(&s_cmdq[s_cmd_r]); s_cmd_r = (s_cmd_r + 1) % CMDQ; }
    if (s_rq_lost) {
        s_rq_lost = 0;
        if (s_mode == PA_M_FOLLOW) { /* let a move in progress finish; nothing new comes */ }
    }
    if (s_rq_pose) {
        pa_pose_t p;
        taskENTER_CRITICAL(&s_mux); p = s_rq_pose_v; s_rq_pose = 0; taskEXIT_CRITICAL(&s_mux);
        if (s_mode != PA_M_FOLLOW) s_dbg_poses++;     /* counted: they arrive, but are ignored outside follow */
        if (s_mode == PA_M_FOLLOW) {
            arm6_pose_t ap = { pa_f100(p.pose[0]), pa_f100(p.pose[1]), pa_f100(p.pose[2]),
                               pa_f100(p.pose[3]), pa_f100(p.pose[4]), pa_f100(p.pose[5]) };
            const int e = arm6_check(&ap, NAN);
            s_dbg_poses++;
            if (e) { s_dbg_refused++; s_dbg_err = e; }
            if (e) s_limit_err = e;                 /* refused: keep going where it was going */
            else {
                float jt[6];
                arm6_joints(&ap, jt);
                seg_eval(s_jt0);                    /* start from where the target is right now: no jump */
                memcpy(s_jt1, jt, sizeof jt);
                {   /* an arm switched on where it rested (e.g. fingers squeezed past 8, elbow past 105) starts outside
                     * its limits: let it move back in, only stop for limits the start was not already past       */
                    arm6_pose_t a0;
                    arm6_from_joints(s_jt0, &a0);
                    s_seg_err0 = arm6_check(&a0, NAN);
                }
                s_seg_t = 0.0f;
                s_seg_T = clampf((float)p.move_ms / 1000.0f, 0.0f, 20.0f);
                s_seg_lin = (p.flags & (PA_P_STREAM | PA_P_LINEAR)) ? 1 : 0;
                s_fast = (p.flags & PA_P_FAST) ? 1 : 0;
                s_limit_err = 0;
            }
            s_grip_override = p.grip_mA ? p.grip_mA * 10 : 0;
        }
    }

    /* goals per motor (raw deg) */
    float want[6];
    const float spd = (float)s_cal.speed_pct / 100.0f;
    if (s_mode == PA_M_FOLLOW) {
        s_seg_t += dt;
        float jt[6];
        seg_eval(jt);
        arm6_pose_t ap;
        arm6_from_joints(jt, &ap);
        const int e = arm6_check(&ap, NAN) & ~s_seg_err0;
        if (e) {                                   /* the path itself crosses a limit: stop here */
            s_limit_err = e;
            seg_hold_here();
        } else memcpy(s_jnow, jt, sizeof jt);
        joints_to_raw(s_jnow, want);
    } else if (s_mode == PA_M_HOLD || s_mode == PA_M_STOP) {
        for (int m = 0; m < 6; m++) want[m] = s_hold[m];
        if (s_wig_m) {
            s_wig_t += dt;
            if (s_wig_t >= WIGGLE_S) s_wig_m = 0;
            else want[s_wig_m - 1] += WIGGLE_DEG * sinf(3.14159265f * s_wig_t / WIGGLE_S);
        }
    } else {
        for (int m = 0; m < 6; m++) { want[m] = s_meas[m]; s_cmd[m] = s_meas[m]; s_vel[m] = 0.0f; }
    }

    /* speed / acceleration limit per motor */
    if (s_mode != PA_M_LIMP) {
        for (int m = 0; m < 6; m++) {
            const int finger = (m == s_cal.map[4] - 1 || m == s_cal.map[5] - 1);
            const int fast = s_fast && s_mode == PA_M_FOLLOW;
            const float vmax = fast ? (finger ? V_FINGER_FAST : V_ARM_FAST)
                             : s_mode == PA_M_FOLLOW ? (finger ? V_FINGER : V_ARM) * spd : V_HOLD;
            const float amax = fast ? A_FAST : A_MAX;
            float v = clampf((want[m] - s_cmd[m]) / dt, -vmax, vmax);
            v = clampf(v, s_vel[m] - amax * dt, s_vel[m] + amax * dt);
            /* do not overshoot */
            if ((want[m] - s_cmd[m]) * v > 0.0f && fabsf(v * dt) > fabsf(want[m] - s_cmd[m])) v = (want[m] - s_cmd[m]) / dt;
            s_vel[m] = v;
            s_cmd[m] = clampf(s_cmd[m] + v * dt, raw_lo(m), raw_hi(m));
        }
    }

    /* the bus: both modules */
    const int cal_mode = !s_cal.calibrated && s_mode != PA_M_LIMP;
    int cur[6];
    for (int m = 0; m < 6; m++) {
        const int finger = (m == s_cal.map[4] - 1 || m == s_cal.map[5] - 1);
        cur[m] = cal_mode ? CUR_CAL : finger ? (s_grip_override ? s_grip_override : s_cal.grip_mA) : s_cal.cur_mA;
        if (!cal_mode && s_fast && s_mode == PA_M_FOLLOW && cur[m] < CUR_FAST) cur[m] = CUR_FAST;
    }
    const int mode = s_mode == PA_M_LIMP ? BUS6_LIMP : BUS6_POSITION;
    int boards = 0;
    for (int mod = 0; mod < 2; mod++) {
        bus6_fb_t fb;
        if (bus6_xfer(mod, mode, &s_cmd[mod * 3], &cur[mod * 3], &fb)) {
            boards |= 1 << mod;
            s_bad[mod] = 0;
            for (int i = 0; i < 3; i++) {
                s_meas[mod * 3 + i] = fb.deg[i]; s_mA[mod * 3 + i] = fb.mA[i]; s_temp[mod * 3 + i] = fb.tempC[i];
            }
        } else s_bad[mod]++;
    }
    s_boards = boards;

    /* faults */
    if (s_mode != PA_M_LIMP) {
        char b[100];
        for (int mod = 0; mod < 2; mod++)
            if (s_bad[mod] > BAD_RUN) {
                snprintf(b, sizeof b, "FAULT: the %s module (CN%d) stopped answering - limp", mod ? "wrist" : "base", bus6_cn(mod));
                go_limp(b, PA_F_BOARD, mod * 3 + 1);
                return;
            }
        for (int m = 0; m < 6; m++) {
            if (s_temp[m] > T_FAULT_C) {
                snprintf(b, sizeof b, "FAULT: motor %d at %.0f C - limp, let it cool down", m + 1, (double)s_temp[m]);
                go_limp(b, PA_F_HOT, m + 1);
                return;
            }
            const int finger = (m == s_cal.map[4] - 1 || m == s_cal.map[5] - 1);
            if (!finger && fabsf(s_meas[m] - s_cmd[m]) > STUCK_DEG) {
                s_stuck_ms[m] += TICK_MS;
                if (s_stuck_ms[m] > STUCK_MS) {
                    snprintf(b, sizeof b, "FAULT: motor %d stuck %.0f deg from its goal for 1 s - limp", m + 1,
                             (double)(s_meas[m] - s_cmd[m]));
                    go_limp(b, PA_F_STUCK, m + 1);
                    return;
                }
            } else s_stuck_ms[m] = 0;
        }
    } else for (int m = 0; m < 6; m++) s_stuck_ms[m] = 0;
}

static void task(void *arg)
{
    (void)arg;
    /* the travel of each motor, from its board */
    for (int m = 0; m < 6; m++) {
        float r = 0.0f;
        s_range[m] = (bus6_get_param(m + 1, 3, &r) && r > 100.0f && r <= 360.0f) ? r : RANGE_DEF;
    }
    msg(s_cal.calibrated ? "ready (limp) - waiting for the dog" : "ready (limp) - NOT calibrated: calibrate on the dog's page");
    TickType_t last = xTaskGetTickCount();
    int64_t t_prev = esp_timer_get_time();
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(TICK_MS));
        const int64_t t = esp_timer_get_time();
        const float dt = clampf((float)(t - t_prev) / 1e6f, 0.001f, 0.05f);
        t_prev = t;
        tick(dt);
    }
}

void ctrl_start(void)
{
    cal_load();
    for (int m = 0; m < 6; m++) { s_range[m] = RANGE_DEF; s_meas[m] = s_cmd[m] = s_hold[m] = 155.0f; }
    xTaskCreatePinnedToCore(task, "ctrl", 6144, NULL, 20, NULL, 1);
}

void ctrl_pose(const pa_pose_t *p)
{
    taskENTER_CRITICAL(&s_mux); s_rq_pose_v = *p; s_rq_pose = 1; taskEXIT_CRITICAL(&s_mux);
}

void ctrl_cmd(const pa_cmd_t *c)
{
    taskENTER_CRITICAL(&s_mux);
    const int nw = (s_cmd_w + 1) % CMDQ;
    if (nw != s_cmd_r) { s_cmdq[s_cmd_w] = *c; s_cmd_w = nw; }
    taskEXIT_CRITICAL(&s_mux);
}

void ctrl_link_lost(void) { s_rq_lost = 1; }

void ctrl_fill_state(pa_state_t *s)
{
    float j[6];
    arm6_pose_t meas, cmd;
    raw_to_joints(s_meas, j); arm6_from_joints(j, &meas);
    if (s_mode == PA_M_FOLLOW) arm6_from_joints(s_jnow, &cmd);
    else { raw_to_joints(s_cmd, j); arm6_from_joints(j, &cmd); }
    const float *mp = &meas.yaw, *cp = &cmd.yaw;
    s->mode = (uint8_t)s_mode; s->calibrated = s_cal.calibrated; s->fault = (uint8_t)s_fault;
    s->fault_motor = (uint8_t)s_fault_motor; s->boards_ok = (uint8_t)s_boards;
    for (int k = 0; k < 6; k++) {
        s->meas[k] = pa_d100(mp[k]); s->cmd_pose[k] = pa_d100(cp[k]);
        s->motor[k] = (int16_t)lrintf(s_meas[k] * 10.0f); s->mA[k] = (int16_t)s_mA[k];
        s->tempC[k] = (int8_t)clampf(s_temp[k], -100.0f, 127.0f);
    }
    s->limit_err = (uint16_t)s_limit_err;
}

void ctrl_fill_cal(pa_cal_t *c)
{
    for (int k = 0; k < 6; k++) { c->map[k] = s_cal.map[k]; c->sign[k] = s_cal.sign[k]; c->zero[k] = (int16_t)lrintf(s_cal.zero[k] * 10.0f); }
    c->calibrated = s_cal.calibrated; c->cur_mA = s_cal.cur_mA; c->grip_mA = s_cal.grip_mA; c->speed_pct = s_cal.speed_pct;
}

int ctrl_take_cal_dirty(void) { const int d = s_cal_dirty; s_cal_dirty = 0; return d; }
int ctrl_mode(void) { return s_mode; }
const char *ctrl_msg(void) { return s_msg; }
