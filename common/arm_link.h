/* arm_link.h - the ESP-NOW protocol between the dog (master) and the arm board, shared by both firmwares.
 *
 * Radio: the dog runs its own Wi-Fi hotspot on a fixed channel (PA_WIFI_CHANNEL); ESP-NOW rides on the same channel.
 * The arm board is a Wi-Fi station that never connects: it hops through the channels until it hears the dog's HELLO,
 * then stays on that channel. Both sides turn Wi-Fi power save off (lowest latency, ~1-3 ms per packet).
 *
 * Pairing: the dog broadcasts HELLO (group id PA_GROUP) 5x a second until an arm answers, then once a second. The arm
 * takes the first dog it hears with the right group id, answers HELLO_ACK, and from then on both talk unicast. If the
 * arm hears nothing from its dog for PA_LINK_LOST_MS it holds its pose and goes back to listening (channel hopping).
 *
 * Traffic:   dog -> arm   POSE (target pose + how long to get there), CMD (modes, calibration), HELLO, PING (2 Hz)
 *            arm -> dog   STATE (25 Hz: mode, measured pose, motors, faults, link stats), HELLO_ACK, CAL, PONG
 * Every packet starts with pa_hdr_t. All numbers little-endian (both ends are ESP32-S3). Packets stay < 250 bytes.      */
#ifndef ARM_LINK_H
#define ARM_LINK_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define PA_MAGIC          0x4150     /* "PA" */
#define PA_VERSION        1
#define PA_GROUP          0x50A6C0DEu /* change in both firmwares to keep two dog+arm pairs apart */
#define PA_WIFI_CHANNEL   6
#define PA_LINK_LOST_MS   1500
#define PA_HELLO_FAST_MS  200
#define PA_HELLO_SLOW_MS  1000
#define PA_STATE_MS       40         /* arm -> dog: 25 Hz */
#define PA_STREAM_MS      20         /* dog -> arm while animating: 50 Hz */

enum {
    PA_T_HELLO = 1,      /* dog -> broadcast  pa_hello_t     */
    PA_T_HELLO_ACK,      /* arm -> dog        pa_hello_ack_t */
    PA_T_POSE,           /* dog -> arm        pa_pose_t      */
    PA_T_CMD,            /* dog -> arm        pa_cmd_t       */
    PA_T_STATE,          /* arm -> dog        pa_state_t     */
    PA_T_CAL,            /* arm -> dog        pa_cal_t (after PA_C_GET_CAL or any calibration change) */
    PA_T_PING,           /* dog -> arm        pa_ping_t: the arm answers PONG at once (round-trip time)  */
    PA_T_PONG,           /* arm -> dog        pa_ping_t, echo = the PING's t_ms                          */
};

#pragma pack(push, 1)
typedef struct {
    uint16_t magic;      /* PA_MAGIC   */
    uint8_t  version;    /* PA_VERSION */
    uint8_t  type;       /* PA_T_*     */
    uint32_t group;      /* PA_GROUP   */
    uint16_t seq;        /* per sender, +1 each packet */
    uint32_t t_ms;       /* sender's clock, ms (echoed back for the round-trip time) */
} pa_hdr_t;

typedef struct { pa_hdr_t h; uint8_t channel; char name[16]; } pa_hello_t;

typedef struct { pa_hdr_t h; uint8_t fw; uint8_t calibrated; char name[16]; } pa_hello_ack_t;

typedef struct { pa_hdr_t h; uint32_t echo_t_ms; } pa_ping_t;

/* The target pose in user angles (arm6_pose_t order: yaw sh flex roll pitch grip), deg x 100.
 * The arm goes there in move_ms (minimum-jerk), then holds. While streaming (PA_P_STREAM) the dog sends a new pose
 * every PA_STREAM_MS with move_ms ~ 2 x that: the arm glides from one to the next, a lost packet costs nothing.     */
enum { PA_P_STREAM = 1 << 0,    /* part of a 50 Hz stream: blend, do not restart the minimum-jerk curve  */
       PA_P_LINEAR = 1 << 1,    /* linear instead of minimum-jerk                                         */
       PA_P_FAST   = 1 << 2 };  /* the throw's stroke: the arm's top speed (2x), 3x the push, more current  */
typedef struct {
    pa_hdr_t h;
    int16_t  pose[6];    /* deg x 100 */
    uint16_t move_ms;
    uint8_t  flags;      /* PA_P_* */
    uint8_t  grip_mA;    /* finger current cap / 10 (0 = the arm's default): how hard it squeezes */
} pa_pose_t;

enum {
    PA_C_ENABLE = 1,     /* motors on, hold where they are, then follow POSE (only once calibrated)  */
    PA_C_LIMP,           /* motors off now                                                           */
    PA_C_HOLD,           /* stop following, hold here                                                */
    PA_C_STOP,           /* emergency: hold here, ignore POSE until ENABLE                           */
    PA_C_SET_CURRENT,    /* i0 = arm current cap mA, i1 = finger cap mA                              */
    PA_C_SPEED,          /* i0 = speed limit %, 10..200                                              */
    /* calibration (the arm holds; see the README) */
    PA_C_JOG_MOTOR,      /* i0 = motor 1..6, f0 = deg (raw)                                          */
    PA_C_JOG_JOINT,      /* i0 = joint 1..6 (J1..J6), f0 = deg, through map + sign                   */
    PA_C_WIGGLE,         /* i0 = motor 1..6: +8 deg and back, "which joint is this motor?"           */
    PA_C_FLIP,           /* i0 = joint 1..6: it turns the wrong way                                  */
    PA_C_SET_MAP,        /* b[0..5] = the motor (1..6) that drives J1..J6                            */
    PA_C_SET_ZERO,       /* the arm is in ARM6_POSE_REF now: save every zero                          */
    PA_C_SET_ZERO_ONE,   /* i0 = joint 1..6: this joint is at its reference angle now                 */
    PA_C_GET_CAL,        /* send a PA_T_CAL                                                          */
    PA_C_RESET_CAL,      /* back to the defaults (not calibrated)                                    */
    PA_C_PARAM,          /* i0 = motor 1..6, i1 = board parameter id, f0 = value (AT32 sms_config)   */
    PA_C_SAVE_PARAMS,    /* the motor boards save their parameters                                   */
    PA_C_MOTOR_TO,       /* i0 = motor 1..6, f0 = raw deg: go there slowly (155 = the middle, for fitting a horn) */
    PA_C_SWAP_MODULES,   /* base <-> wrist connector (limp first); the calibration follows the motors          */
};
typedef struct {
    pa_hdr_t h;
    uint8_t  cmd;        /* PA_C_* */
    uint8_t  b[6];
    int16_t  i0, i1;
    float    f0, f1;
} pa_cmd_t;

enum { PA_M_LIMP = 0, PA_M_HOLD, PA_M_FOLLOW, PA_M_STOP };
enum { PA_F_NONE = 0, PA_F_BOARD, PA_F_HOT, PA_F_STUCK, PA_F_LIMIT };
typedef struct {
    pa_hdr_t h;
    uint8_t  mode;           /* PA_M_*                                                    */
    uint8_t  calibrated;     /* 1 = zeros saved                                           */
    uint8_t  fault;          /* PA_F_* of the last stop                                   */
    uint8_t  fault_motor;    /* 1..6                                                      */
    uint8_t  boards_ok;      /* bit 0: base module (CN3) answers, bit 1: wrist module (CN4) */
    int8_t   rssi;           /* of the dog's packets, dBm                                 */
    uint16_t echo_seq;       /* the last dog packet seen ...                              */
    uint32_t echo_t_ms;      /* ... and its t_ms: round-trip time = now - echo_t_ms       */
    uint16_t rx_ok, rx_lost; /* dog packets received / missed (seq gaps), since boot      */
    int16_t  meas[6];        /* measured pose, user angles deg x 100                      */
    int16_t  cmd_pose[6];    /* commanded pose now (after limits), deg x 100              */
    int16_t  motor[6];       /* raw motor angles deg x 10                                 */
    int16_t  mA[6];
    int8_t   tempC[6];
    uint16_t limit_err;      /* ARM6_E_* of the last refused target (0 = none)            */
} pa_state_t;

typedef struct {
    pa_hdr_t h;
    uint8_t  map[6];         /* motor 1..6 driving J1..J6 */
    int8_t   sign[6];
    int16_t  zero[6];        /* raw motor angle where the joint angle J = 0, deg x 10 (raw = zero + sign * J) */
    uint8_t  calibrated;
    int16_t  cur_mA, grip_mA, speed_pct;
} pa_cal_t;
#pragma pack(pop)

_Static_assert(sizeof(pa_state_t) <= 250, "ESP-NOW payload");

static inline int16_t pa_d100(float deg) { float v = deg * 100.0f; if (v > 32767.0f) v = 32767.0f; if (v < -32768.0f) v = -32768.0f; return (int16_t)(v < 0 ? v - 0.5f : v + 0.5f); }
static inline float   pa_f100(int16_t v) { return (float)v / 100.0f; }

#ifdef __cplusplus
}
#endif
#endif
