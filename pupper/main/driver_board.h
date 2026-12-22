/* driver_board.h
 *
 * SPI backend for the Mini Pupper "controller driver board" (4x AT32F413).
 *
 * This replaces the direct Feetech serial-bus servo control (SCServo / ftservo)
 * used previously. Instead of bit-banging the SCS bus, the ESP32 now talks to
 * four AT32F413 servo-driver boards over SPI (one board per leg, 3 servos each).
 *
 * Each SPI frame (host_SMS_t) carries, per servo: { mode, position, torque, kp, kd }.
 * IMPORTANT: there is NO "speed" field. In MODE_POSITION the AT32 firmware reads
 * the "torque" field as a MAX CURRENT LIMIT in milliamps (max_current_mA), NOT a
 * speed. So the legacy "goal_speed" value is translated into a current limit.
 *
 * Wiring on the MangDang MP4 ESP32 CORE (MP4ESP32_CORE_SCH_0827.pdf):
 *   SPI2_HOST  MOSI=6  MISO=17  CLK=16
 *   CS: CN3=15  CN4=7  CN5=4  CN6=5   (leg <-> connector table is at the
 *   top of driver_board.c: FR=CN4 FL=CN5 RR=CN3 RL=CN6; SERVO_BOARD 2,
 *
 * Servo ID -> leg mapping (unchanged from the gait code):
 *   1,2,3   = Front Right (board 0)
 *   4,5,6   = Front Left  (board 1)
 *   7,8,9   = Rear  Right (board 2)
 *   10,11,12= Rear  Left  (board 3)
 */
#ifndef DRIVER_BOARD_H
#define DRIVER_BOARD_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------
 * SERVO BOARD VARIANT SELECT
 *   1 = normal  (black board: FR=CN4 FL=CN5 RR=CN3 RL=CN6)
 *   2 = board 2, the DEFAULT: the two right legs on each other's connectors,
 *                FR on CN3 and RR on CN4 (FL on CN5 and RL on CN6, as on board
 *                1). Whole three-servo groups swap: 1<->7, 2<->8, 3<->9.
 *   3 = purple board  (same design as board 1, but the 1-2-3 group sits where
 *                4-5-6 is and 7-8-9 where 10-11-12 is, AND the hip/knee (2nd &
 *                3rd servo) are reversed within each leg. Net remap, verified
 *                on hardware: 1<->4, 2<->6, 3<->5, 7<->10, 8<->12, 9<->11.)
 *
 * db_phys() maps a LOGICAL servo id (what the gait / IK / CLI / calibration
 * all use, 1..12) to the PHYSICAL channel on the driver boards. Doing the
 * remap HERE - at the single hardware boundary - means every path agrees:
 * the walk, the `pos` command, sweep/swalk, position feedback and the
 * offset[] calibration all address the same servo by the same id. Set
 * SERVO_BOARD and re-flash to switch builds.
 * ---------------------------------------------------------------------- */
#define SERVO_BOARD 2                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                 

static inline int db_phys(int logical){
#if SERVO_BOARD == 2
    /* board 2 (the default): FR on CN3, RR on CN4; FL (CN5) and RL (CN6) as on
     * board 1. The front-right group lands on the rear-right's board and the
     * other way round, channel for channel. */
    switch(logical){
        case 1:  return 7;   case 7:  return 1;
        case 2:  return 8;   case 8:  return 2;
        case 3:  return 9;   case 9:  return 3;
        default: return logical;
    }
#elif SERVO_BOARD == 3
    /* purple board: 1-2-3 group swapped with 4-5-6, 7-8-9 with 10-11-12,
     * AND the hip/knee (2nd & 3rd servo) reversed within each leg. Net
     * (verified on hardware): 1<->4, 2<->6, 3<->5, 7<->10, 8<->12, 9<->11. */
    switch(logical){
        case 1:  return 4;   case 4:  return 1;
        case 2:  return 6;   case 6:  return 2;
        case 3:  return 5;   case 5:  return 3;
        case 7:  return 10;  case 10: return 7;
        case 8:  return 12;  case 12: return 8;
        case 9:  return 11;  case 11: return 9;
        default: return logical;
    }
#else
    return logical;
#endif
}

/* PANTHER-12 head (head.c, 2026-11-29). The head module uses the leg boards' 36-byte frames on one connector.
 * reserve: cn 3..6 = no leg frame is sent to that connector any more (0 = none). xfer: one raw transaction. */
void driver_board_reserve_cn(int cn);
bool driver_board_xfer_cn(int cn, const void *tx36, void *rx36);

/* Initialise the SPI bus and the 4 driver-board devices. Call once at
 * start-up. (No power-enable pin on the MP4 CORE: servos are live as soon
 * as the battery is connected.) */
void driver_board_init(void);

/* Enable / disable servo bus power.
 * No-op on the MP4 ESP32 CORE: there is no power-enable pin, the servo rail
 * is live whenever the battery is. Retained so existing callers still link. */
void driver_board_power(bool on);

/* Push all 12 setpoints to the four driver boards in one pass (4 SPI frames).
 *   pos[12]   : per-servo goal position, SCS scale 0..1023 (511 = centre),
 *               index 0 == servo ID 1 ... index 11 == servo ID 12.
 *   cur_mA[12]: per-servo current/torque limit in milliamps (the "torque" field).
 * Feedback (present position + present current) is captured on the same
 * transaction and cached for driver_board_present_*().
 */
void driver_board_sync_write(const uint16_t pos[12], const uint16_t cur_mA[12]);

/* Cached feedback from the last sync_write. ch = 1..12. */
int16_t  driver_board_present_current(int ch);   /* motor current, mA (signed) */
float    driver_board_present_temperature(int ch); /* motor NTC, degC (AT32 fw >= 0.0.6 puts it in every feedback frame) */
uint16_t driver_board_present_position(int ch);  /* SCS scale 0..1023          */
uint16_t driver_board_present_posdd(int ch);     /* RAW AT32 deci-degrees      */

/* SCS full-scale in AT32 deci-degrees (default 2700 = 270.0 deg). Keep equal
 * to range_position_deg x 10 on the boards; the CLI 'guard' command does.  */
void  driver_board_set_scale_dd(float v);
float driver_board_get_scale_dd(void);

/* ---- AT32 sms_config parameter access over SPI (web CLI) ----------------
 * Parameter ids match the AT32 UART CLI table order.
 * NOTE: do not run these concurrently with driver_board_sync_write() —
 * pause the gait loop first (CLI mode).                                    */
enum {
    DB_PARAM_REVERSE_POSITION_SENSOR = 0,
    DB_PARAM_MIN_POSITION_ADC,      /* 1 */
    DB_PARAM_MAX_POSITION_ADC,      /* 2 */
    DB_PARAM_RANGE_POSITION_DEG,    /* 3 */
    DB_PARAM_REVERSE_MOTOR,         /* 4 */
    DB_PARAM_KP_POSITION,           /* 5 */
    DB_PARAM_KD_POSITION,           /* 6 */
    DB_PARAM_KP_CURRENT,            /* 7 */
    DB_PARAM_KFF_CURRENT,           /* 8 */
    DB_PARAM_MAX_PWM_DUTY_CYCLE,    /* 9 */
    DB_PARAM_KI_POSITION,           /* 10  AT32 fw >= 0.0.7: position integral gain (0 = off)   */
    DB_PARAM_CONTROL_MODE,          /* 11  AT32 fw >= 0.0.8: DB_CONTROL_MODE_CURRENT / _PWM      */
    DB_PARAM_PWM_SCALE,             /* 12  AT32 fw >= 0.0.9: PWM mode duty per PID output        */
    DB_PARAM_PCAL_SCALE_LO,         /* 13  AT32 config 30+: pot calibration, scale below 155 deg (1 = none) */
    DB_PARAM_PCAL_SCALE_HI,         /* 14  AT32 config 30+: pot calibration, scale above 155 deg (1 = none) */
    DB_PARAM_POSITION_DEADBAND_DEG, /* 13  AT32 fw >= 0.0.10: position hold wake-up band, deg, both modes
                                     *     (0..10, factory 0.5, 0 = hold off). Older AT32: GET fails, SET refused */
    DB_PARAM_POSITION_SETTLE_DEG,   /* 14  AT32 fw >= 0.0.11: position hold arrive band, deg (0..10, factory 0.2) */
    DB_PARAM_COUNT
};

/* Values of DB_PARAM_CONTROL_MODE: which algorithm runs inside the AT32 (switched at run time, no reflash) */
#define DB_CONTROL_MODE_CURRENT  0   /* position PD -> current loop -> PWM (the original AT32 fw 0.0.6 loop)   */
#define DB_CONTROL_MODE_PWM      1   /* position PID -> PWM directly, Dynamixel/Feetech style (AT32 default)  */

/* Parameter name for id, or NULL if out of range. */
const char *driver_board_param_name(int param_id);
/* Name -> id, or -1 if unknown. */
int driver_board_param_id(const char *name);

/* servo = 1..12 (global id). Return true on success. */
bool driver_board_set_param(int servo, int param_id, float value);
bool driver_board_get_param(int servo, int param_id, float *out);

/* board = 0..3, or -1 for all boards. */
bool driver_board_save_config(int board);      /* commit sms_config to flash */
bool driver_board_factory_restore(int board);  /* factory defaults (RAM only) */

/* Same, but report how many boards answered. With board == -1 the call
 * succeeds if AT LEAST ONE board answered, so a partly-populated robot
 * (one leg on the bench) still saves instead of returning a bare failure.
 * ok_boards / fail_boards may be NULL.                                   */
bool driver_board_save_config_n(int board, int *ok_boards, int *fail_boards);
bool driver_board_factory_restore_n(int board, int *ok_boards, int *fail_boards);

/* ---- direct single-servo control (web CLI pos/tor/stop) -----------------
 * Sends one servo command frame to the servo's board; the OTHER two servos
 * on that board keep their last commanded values (shadow of the last
 * sync_write / direct write). Angle is the RAW AT32 angle in degrees,
 * 0..db_scale_dd/10 (centre = half that) - same units as the AT32 CLI 'pos'. */
#define DB_MODE_IDLE     0
#define DB_MODE_POSITION 1
#define DB_MODE_TORQUE   2

bool driver_board_direct(int servo /*1..12*/, uint16_t mode,
                         float pos_deg, int16_t current_mA);

/* Refresh feedback for this servo's board by resending the last commanded
 * frame (setpoints unchanged). Use driver_board_present_*() afterwards.
 * Used by the web CLI 'trace' live view.                                  */
bool driver_board_poll(int servo /*1..12*/);

/* ---- live control-loop values (web trace, needs new AT32 firmware) ------
 * Same set the AT32 uart_trace() prints:                                   */
enum {
    DB_LIVE_POS_ADC = 0,        /* position sensor, raw ADC     */
    DB_LIVE_CUR_ADC,            /* current sense, raw ADC       */
    DB_LIVE_SETPOINT_POS_DEG,   /* commanded position, deg      */
    DB_LIVE_PRESENT_POS_DEG,    /* measured position, deg       */
    DB_LIVE_ERROR_POS_DEG,      /* position error, deg          */
    DB_LIVE_MAX_CURRENT_MA,     /* current cap (position mode)  */
    DB_LIVE_SETPOINT_CUR_MA,    /* current setpoint (torque)    */
    DB_LIVE_PRESENT_CUR_MA,     /* measured motor current, mA   */
    DB_LIVE_ERROR_CUR_MA,       /* current error, mA            */
    DB_LIVE_PWM_DUTY,           /* PWM duty cycle 0..1          */
    DB_LIVE_MODE,               /* 0 idle 1 position 2 torque   */
    DB_LIVE_LOOP_COUNTER,       /* control loop tick counter    */
    DB_LIVE_TEMPERATURE_C,      /* motor NTC temperature, degC  */
    DB_LIVE_SUPPLY_CURRENT_MA,  /* battery-side current |I|*duty (AT32 fw >= 0.0.9; present current = motor current) */
    DB_LIVE_COUNT
};

bool driver_board_get_live(int servo /*1..12*/, int live_id, float *out);

#ifdef __cplusplus
}
#endif

#endif /* DRIVER_BOARD_H */
