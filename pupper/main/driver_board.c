/* driver_board.c  -  SPI backend for the Mini Pupper controller driver board.
 *
 * Ported from minipupper2pro/esp32 (SERVOS_BY_SPI path of mini_pupper_servos.cpp),
 * stripped down to exactly what the ESP-only gait code needs:
 *   - one-shot init (bus + 4 devices; no power pin on the MP4 CORE)
 *   - sync write of 12 positions + 12 current limits
 *   - cached feedback (present position + present current)
 */
#include "driver_board.h"

#include <string.h>
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"   /* esp_rom_delay_us */

#define TAG "DRVBOARD"

/* ---- pin map: MangDang MP4 ESP32 CORE (MP4ESP32_CORE_SCH_0827.pdf) ----
 *
 * Repinned from the earlier MangDang board, which used SPI2 on 11/13/12 with
 * chip selects on 10/9/14/21 and a servo power-enable on GPIO 8.
 *
 * Schematic nets: IO6_SPI_MOSI, IO16_SPI_CLK, IO17_SPI_MISO,
 *                 IO15_SPI_CS1 (CN3), IO7_SPI_CS2 (CN4),
 *                 IO4_SPI_CS3  (CN5), IO5_SPI_CS4 (CN6).
 *
 * SPI2_HOST on purpose: ESP32-S3 GP-SPI2 has six chip-select lines, GP-SPI3
 * only three, and the servo bus needs four. (If a display is ever added to
 * this test build it must go on SPI3.)
 *
 * There is NO servo power-enable pin on this board. The four HC-PHD-2 servo
 * connectors are fed straight from Vbat+ (3S Li, 12.6 V full) through the
 * D5/D1 OR-ing diodes, so the servo rail is live whenever the battery or the
 * 12 V adapter is plugged in. GPIO 8 here is IO8_PI_2 on the expansion
 * header J-PI -- driving it would put a signal on that connector, not switch
 * servo power. The board also has no battery-voltage sense divider to any
 * ESP32 pin, so battery level cannot be read in firmware.
 */
#define SPI_MASTER_ID    SPI2_HOST   /* six CS lines; SPI3 has three */
#define SPI_MASTER_MOSI  6
#define SPI_MASTER_MISO  17
#define SPI_MASTER_CLK   16

/* SPI clock and the drive strength of the ESP32 outputs on the shared bus.
 * With 3 or more boards on the bus the default drive (GPIO_DRIVE_CAP_2,
 * ~20 mA) gives edges so sharp that they ring on the long shared lines and
 * couple into the CS wires: boards then act on damaged frames (jitter that
 * moves from motor to motor). A weaker drive softens the edges, like a series
 * resistor; softer edges need a slower clock.
 *   GPIO_DRIVE_CAP_2 + 12 MHz : original setting
 *   GPIO_DRIVE_CAP_1 +  4 MHz : first thing to try   <- now
 *   GPIO_DRIVE_CAP_0 +  2 MHz : softest                                   */
#define DB_SPI_HZ        (4 * 1000 * 1000)    /* was 12 MHz (2026-10-29) */
#define DB_SPI_DRIVE     GPIO_DRIVE_CAP_1     /* was GPIO_DRIVE_CAP_2 */

/* Chip selects in connector order: CN3, CN4, CN5, CN6. */
#define SPI_CS_CN3       15
#define SPI_CS_CN4       7
#define SPI_CS_CN5       4
#define SPI_CS_CN6       5

/* Which connector each leg is plugged into. The schematic labels the
 * connectors CN3..CN6 and says nothing about legs -- that is a harness
 * decision. If the robot moves but the legs are in the wrong order, change
 * these four lines and nothing else (db_phys() in driver_board.h still
 * handles within-board channel swaps). */
#define SPI_MASTER_CS0   SPI_CS_CN5   /* left  front  (board 1, servos 4-6)   */
#define SPI_MASTER_CS1   SPI_CS_CN4   /* right front  (board 0, servos 1-3)   */
#define SPI_MASTER_CS2   SPI_CS_CN6   /* left  rear   (board 3, servos 10-12) */
#define SPI_MASTER_CS3   SPI_CS_CN3   /* right rear   (board 2, servos 7-9)   */

/* ---- on-the-wire protocol (identical to AT32 spi_command_frame) ---- */
#define START_FIELD  0xA5A5
#define MODE_FIELD   0x0001
#define MODE_POSITION 0x0001   /* AT32: position control, "torque" field = max current mA */
#define START_CONFIG  0xC0DE   /* config frame / config REPLY marker (status field) */

#pragma pack(push,1)
typedef struct { uint16_t mode, position; int16_t torque; uint16_t kp, kd; } servo_cmd_sub_t;
typedef struct { uint16_t start, mode; servo_cmd_sub_t s1, s2, s3; uint16_t check_sum; } host_SMS_t;

typedef struct { uint16_t status, position; int16_t torque; uint32_t res; } servo_fb_sub_t;
typedef struct { uint16_t start, status; servo_fb_sub_t s1, s2, s3; uint16_t check_sum; } SMS_host_t;
#pragma pack(pop)

static spi_device_handle_t dev_left_front, dev_right_front, dev_left_rear, dev_right_rear;

/* PANTHER-12 head (2026-11-29): the chip-select pin of the connector the head is on, -1 = none. No leg frame
 * (spi_xfer) is ever sent there; head.c talks to it through driver_board_xfer_cn(). */
static int db_head_pin = -1;
static int cn_pin(int cn)
{
    switch (cn) {
        case 3: return SPI_CS_CN3;
        case 4: return SPI_CS_CN4;
        case 5: return SPI_CS_CN5;
        case 6: return SPI_CS_CN6;
        default: return -1;
    }
}
void driver_board_reserve_cn(int cn) { db_head_pin = cn_pin(cn); }

bool driver_board_xfer_cn(int cn, const void *tx36, void *rx36)
{
    const int pin = cn_pin(cn);
    spi_device_handle_t dev = pin < 0 ? NULL
        : pin == SPI_MASTER_CS0 ? dev_left_front : pin == SPI_MASTER_CS1 ? dev_right_front
        : pin == SPI_MASTER_CS2 ? dev_left_rear  : pin == SPI_MASTER_CS3 ? dev_right_rear : NULL;
    if (!dev) return false;
    spi_transaction_t t;
    memset(&t, 0, sizeof t);
    t.length    = 36 * 8;
    t.tx_buffer = tx36;
    t.rx_buffer = rx36;
    return spi_device_transmit(dev, &t) == ESP_OK;
}

/* cached feedback, index 0 == servo ID 1 */
static uint16_t fb_position[12];
static uint16_t fb_posdd[12];   /* same reading, RAW AT32 deci-degrees (0.1 deg) */
static int16_t  fb_current[12];
static int16_t  fb_temp_dc[12];     /* motor temperature, 0.1 degC (feedback reserved1) */

/* shadow of the last commanded state per servo (deci-degrees), so a direct
 * single-servo write can resend the board frame without disturbing the
 * other two servos on the same board */
static uint16_t sh_mode[12]  = { [0 ... 11] = MODE_POSITION };
static uint16_t sh_posdd[12] = { [0 ... 11] = 1550 };   /* db_scale_dd/2 - keep in step with the default below */

/* SCS full-scale in AT32 deci-degrees. Was a hard-coded 3100; now runtime so
 * the 'guard' CLI command can shrink the usable sweep without a reflash.
 * MUST always equal range_position_deg x 10 on the AT32 boards.        */
static float db_scale_dd = 3100.0f;
void  driver_board_set_scale_dd(float v){ if(v > 100.0f && v <= 3600.0f) db_scale_dd = v; }
float driver_board_get_scale_dd(void){ return db_scale_dd; }
static int16_t  sh_cur[12]   = { 0 };

/* Boot timing log ("I (ms) BOOT: ..." = ms since power-up): the first config
 * frame, the first servo frame, and the first valid reply of each board.
 * Each message is printed once. */
static void boot_log_spi(uint8_t board, const uint8_t *tx, const uint8_t *rx, esp_err_t ret)
{
    static const char *const name[4] = { "FR", "FL", "RR", "RL" };
    static bool cfg_logged, servo_logged, board_logged[4];
    uint16_t start_tx, start_rx;
    memcpy(&start_tx, tx, sizeof start_tx);
    memcpy(&start_rx, rx, sizeof start_rx);

    if (start_tx == START_CONFIG && !cfg_logged) {
        cfg_logged = true;
        ESP_LOGI("BOOT", "first SPI config frame sent (board %s)", name[board]);
    }
    if (start_tx == START_FIELD && !servo_logged) {
        servo_logged = true;
        ESP_LOGI("BOOT", "first SPI servo frame sent (board %s): servos are now commanded", name[board]);
    }
    if (ret == ESP_OK && start_rx == 0xFEED && !board_logged[board]) {   /* 0xFEED = AT32 reply */
        board_logged[board] = true;
        ESP_LOGI("BOOT", "board %s (servos %d-%d) answered", name[board], board * 3 + 1, board * 3 + 3);
    }
}

/* board index (0..3) -> SPI device. Matches reference spi_read_write_bytes(). */
static esp_err_t spi_xfer(uint8_t board, uint8_t size, uint8_t *tx, uint8_t *rx)
{
    spi_transaction_t t;
    spi_device_handle_t dev;
    int pin;
    memset(&t, 0, sizeof(t));
    t.length    = (size_t)size * 8;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    switch (board) {
        case 0: dev = dev_right_front; pin = SPI_MASTER_CS1; break; /* servos 1-3  FR */
        case 1: dev = dev_left_front;  pin = SPI_MASTER_CS0; break; /* servos 4-6  FL */
        case 2: dev = dev_right_rear;  pin = SPI_MASTER_CS3; break; /* servos 7-9  RR */
        case 3: dev = dev_left_rear;   pin = SPI_MASTER_CS2; break; /* servos 10-12 RL */
        default: return ESP_FAIL;
    }
    if (pin == db_head_pin) return ESP_FAIL;  /* that connector carries the PANTHER-12 head (head.c) */
    esp_err_t const ret = spi_device_transmit(dev, &t);
    boot_log_spi(board, tx, rx, ret);
    return ret;
}

void driver_board_power(bool on)
{
    /* No-op on the MP4 ESP32 CORE: the servo rail comes straight off Vbat+
     * and there is no enable pin to toggle. Kept so callers still link.  */
    (void)on;
}

void driver_board_init(void)
{
    /* No power-enable pin on this board -- see the pin-map note above.
     * The servos are live from the moment the battery is connected.       */

    /* SPI bus */
    spi_bus_config_t bus = {
        .mosi_io_num   = SPI_MASTER_MOSI,
        .miso_io_num   = SPI_MASTER_MISO,
        .sclk_io_num   = SPI_MASTER_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 128,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI_MASTER_ID, &bus, SPI_DMA_CH_AUTO));

    /* 4 driver-board devices (DB_SPI_HZ, mode 0) */
    spi_device_interface_config_t dev = {
        .mode           = 0,
        .duty_cycle_pos = 128,
        .clock_speed_hz = DB_SPI_HZ,           /* see DB_SPI_HZ above */
        .queue_size     = 2,
    };
    dev.spics_io_num = SPI_MASTER_CS0; ESP_ERROR_CHECK(spi_bus_add_device(SPI_MASTER_ID, &dev, &dev_left_front));
    dev.spics_io_num = SPI_MASTER_CS1; ESP_ERROR_CHECK(spi_bus_add_device(SPI_MASTER_ID, &dev, &dev_right_front));
    dev.spics_io_num = SPI_MASTER_CS2; ESP_ERROR_CHECK(spi_bus_add_device(SPI_MASTER_ID, &dev, &dev_left_rear));
    dev.spics_io_num = SPI_MASTER_CS3; ESP_ERROR_CHECK(spi_bus_add_device(SPI_MASTER_ID, &dev, &dev_right_rear));

    /* softer edges on every line the ESP32 drives (see DB_SPI_DRIVE above) */
    static const gpio_num_t drive_pins[] = {
        SPI_MASTER_CLK, SPI_MASTER_MOSI, SPI_CS_CN3, SPI_CS_CN4, SPI_CS_CN5, SPI_CS_CN6 };
    for (size_t i = 0; i < sizeof drive_pins / sizeof drive_pins[0]; i++)
        gpio_set_drive_capability(drive_pins[i], DB_SPI_DRIVE);

    ESP_LOGI(TAG, "driver board SPI: %d kHz, output drive %d (0 = softest .. 3)",
             DB_SPI_HZ / 1000, (int)DB_SPI_DRIVE);
    ESP_LOGI(TAG, "driver board SPI%d init OK (MP4 CORE: MOSI%d MISO%d CLK%d, "
                  "CS FR=%d FL=%d RR=%d RL=%d; 4 boards, 12 servos, variant %d)",
             SPI_MASTER_ID + 1, SPI_MASTER_MOSI, SPI_MASTER_MISO, SPI_MASTER_CLK,
             SPI_MASTER_CS1, SPI_MASTER_CS0, SPI_MASTER_CS3, SPI_MASTER_CS2,
             SERVO_BOARD);
}

void driver_board_sync_write(const uint16_t pos[12], const uint16_t cur_mA[12])
{
    host_SMS_t frame;
    SMS_host_t rx;

    for (int i = 0; i < 4; i++) {
        const int b = i * 3;   /* first servo index of this board */
        frame.start = START_FIELD;
        frame.mode  = MODE_FIELD;

        servo_cmd_sub_t *sub[3] = { &frame.s1, &frame.s2, &frame.s3 };
        for (int j = 0; j < 3; j++) {
            int idx = b + j;                     /* PHYSICAL channel index */
            int L   = db_phys(idx + 1) - 1;      /* LOGICAL servo feeding it */
            sub[j]->mode = MODE_POSITION;
            /* SCS 0..1023 -> AT32 deci-degrees 0..db_scale_dd, with the same global
             * direction flip the reference uses. Position already carries the
             * gait's per-servo calibration offset (applied in servo_write).
             * pos[]/cur_mA[] are indexed by logical servo, so pull the logical
             * servo mapped to this physical channel (board-variant swap). */
            sub[j]->position = (uint16_t)(db_scale_dd - (float)pos[L] * db_scale_dd / 1024.0f);
            sub[j]->torque   = (int16_t)cur_mA[L];   /* MODE_POSITION => max current (mA) */
            sub[j]->kp = 0;
            sub[j]->kd = 0;
            sh_mode[idx]  = MODE_POSITION;             /* keep shadow in sync */
            sh_posdd[idx] = sub[j]->position;
            sh_cur[idx]   = sub[j]->torque;
        }
        frame.check_sum = 0;

        /* A config GET/SET leaves its reply in the AT32's TX buffer, so the
         * NEXT servo frame clocks THAT out instead of real feedback. It is
         * marked status == 0xC0DE, and it carries the param echoes in the
         * servo1 slot - which is a HIP (ids 1,4,7,10). Parsing it wrote the
         * echoed param_id into the hip's position, so every hip read 0 while
         * Servo Studio was polling parameters. Skip those frames; the next
         * one is real feedback again. */
        if (spi_xfer((uint8_t)i, sizeof(host_SMS_t), (uint8_t *)&frame, (uint8_t *)&rx) == ESP_OK
            && rx.status != START_CONFIG) {
            servo_fb_sub_t *fb[3] = { &rx.s1, &rx.s2, &rx.s3 };
            for (int j = 0; j < 3; j++) {
                fb_position[b + j] = (uint16_t)((float)fb[j]->position * 1024.0f / db_scale_dd);
                fb_posdd[b + j]    = fb[j]->position;
                fb_current[b + j]  = fb[j]->torque;   /* present motor current, mA */
                fb_temp_dc[b + j]  = (int16_t)(fb[j]->res & 0xFFFFu); /* reserved1 = NTC, 0.1 degC */
            }
        }
    }
}

/* ---- AT32 sms_config parameter access (config frames, start 0xC0DE) ---- */
#define CFG_OP_NOP      0
#define CFG_OP_SET      1
#define CFG_OP_GET      2
#define CFG_OP_SAVE     3
#define CFG_OP_RESTORE  4
#define CFG_OP_GET_LIVE 5

#pragma pack(push,1)
typedef struct {
    uint16_t start, op, servo_index, param_id;
    float    value;
    uint8_t  padding[24];   /* pad to sizeof(host_SMS_t) = 36 bytes */
} cfg_frame_t;
#pragma pack(pop)
_Static_assert(sizeof(cfg_frame_t) == sizeof(host_SMS_t), "cfg frame size");

static const char *param_names[DB_PARAM_COUNT] = {
    "reverse_position_sensor", "min_position_adc", "max_position_adc",
    "range_position_deg", "reverse_motor", "kp_position", "kd_position",
    "kp_current", "kff_current", "max_pwm_duty_cycle",
    "ki_position", "control_mode", "pwm_scale",
    "pcal_scale_lo", "pcal_scale_hi",
    "position_deadband_deg", "position_settle_deg",
};

const char *driver_board_param_name(int param_id)
{
    if (param_id < 0 || param_id >= DB_PARAM_COUNT) return NULL;
    return param_names[param_id];
}

int driver_board_param_id(const char *name)
{
    for (int i = 0; i < DB_PARAM_COUNT; i++)
        if (strcmp(name, param_names[i]) == 0) return i;
    return -1;
}

static bool cfg_xfer(uint8_t board, uint16_t op, uint16_t servo_index,
                     uint16_t param_id, float value, SMS_host_t *rx_out)
{
    cfg_frame_t f;
    SMS_host_t rx;
    memset(&f, 0, sizeof f);
    f.start = START_CONFIG;
    f.op = op; f.servo_index = servo_index;
    f.param_id = param_id; f.value = value;
    if (spi_xfer(board, sizeof f, (uint8_t *)&f, (uint8_t *)&rx) != ESP_OK)
        return false;
    if (rx_out) *rx_out = rx;
    return true;
}

/* The AT32 loads its reply into the frame clocked out on the NEXT
 * transaction, so every request is a request/NOP transaction pair. */
static bool cfg_request(uint8_t board, uint16_t op, uint16_t servo_index,
                        uint16_t param_id, float value, float *out)
{
    SMS_host_t rx;
    if (!cfg_xfer(board, op, servo_index, param_id, value, NULL)) return false;
    esp_rom_delay_us(500);                       /* let the AT32 IRQ run   */
    if (!cfg_xfer(board, CFG_OP_NOP, 0, 0, 0, &rx)) return false;
    if (rx.status != START_CONFIG) return false; /* not a config response  */
    if (rx.s1.position != param_id) return false;/* echo mismatch          */
    if (out) memcpy(out, &rx.s1.res, sizeof(float));
    return true;
}

bool driver_board_set_param(int servo, int param_id, float value)
{
    if (servo < 1 || servo > 12 || param_id < 0 || param_id >= DB_PARAM_COUNT)
        return false;
    int p = db_phys(servo) - 1;                 /* logical -> physical */
    /* Parameters newer than pwm_scale (13 = position_deadband_deg): an AT32
     * firmware from before them turns an unknown id into id 0 and WRITES it,
     * i.e. reverse_position_sensor - the servo would run away. Ask first: such
     * a board does not echo the id of a GET, so the SET is never sent to it. */
    if (param_id > DB_PARAM_PWM_SCALE &&
        !cfg_request((uint8_t)(p / 3), CFG_OP_GET, (uint16_t)(p % 3),
                     (uint16_t)param_id, 0, NULL))
        return false;
    return cfg_request((uint8_t)(p / 3), CFG_OP_SET,
                       (uint16_t)(p % 3), (uint16_t)param_id,
                       value, NULL);
}

bool driver_board_get_param(int servo, int param_id, float *out)
{
    if (servo < 1 || servo > 12 || param_id < 0 || param_id >= DB_PARAM_COUNT)
        return false;
    int p = db_phys(servo) - 1;                 /* logical -> physical */
    return cfg_request((uint8_t)(p / 3), CFG_OP_GET,
                       (uint16_t)(p % 3), (uint16_t)param_id,
                       0, out);
}

bool driver_board_get_live(int servo, int live_id, float *out)
{
    if (servo < 1 || servo > 12 || live_id < 0 || live_id >= DB_LIVE_COUNT)
        return false;
    int p = db_phys(servo) - 1;                 /* logical -> physical */
    return cfg_request((uint8_t)(p / 3), CFG_OP_GET_LIVE,
                       (uint16_t)(p % 3), (uint16_t)live_id,
                       0, out);
}

/* board == -1 means "every board". A bench robot often has only one leg
 * plugged in, so this COUNTS the boards that answered instead of ANDing
 * them together: three silent boards must not make a successful save on
 * the fourth report as a failure. Returns true if AT LEAST ONE answered;
 * ok_out / fail_out (either may be NULL) carry the real tally.          */
static bool cfg_board_op_n(int board, uint16_t op, int *ok_out, int *fail_out)
{
    int ok = 0, fail = 0;
    if (board >= 0 && board <= 3) {
        if (cfg_request((uint8_t)board, op, 0, 0, 0, NULL)) ok++; else fail++;
    } else {
        for (int b = 0; b < 4; b++) {
            if (cfg_request((uint8_t)b, op, 0, 0, 0, NULL)) ok++; else fail++;
        }
    }
    if (ok_out)   *ok_out   = ok;
    if (fail_out) *fail_out = fail;
    return ok > 0;
}

bool driver_board_save_config(int board)    { return cfg_board_op_n(board, CFG_OP_SAVE, NULL, NULL); }
bool driver_board_factory_restore(int board){ return cfg_board_op_n(board, CFG_OP_RESTORE, NULL, NULL); }

bool driver_board_save_config_n(int board, int *ok_boards, int *fail_boards)
{ return cfg_board_op_n(board, CFG_OP_SAVE, ok_boards, fail_boards); }
bool driver_board_factory_restore_n(int board, int *ok_boards, int *fail_boards)
{ return cfg_board_op_n(board, CFG_OP_RESTORE, ok_boards, fail_boards); }

/* Send one board's frame rebuilt from the shadow, refresh feedback cache. */
static bool board_resend(int board)
{
    int b = board * 3;
    host_SMS_t frame;
    SMS_host_t rx;
    frame.start = START_FIELD;
    frame.mode  = MODE_FIELD;
    servo_cmd_sub_t *sub[3] = { &frame.s1, &frame.s2, &frame.s3 };
    for (int j = 0; j < 3; j++) {
        sub[j]->mode     = sh_mode[b + j];
        sub[j]->position = sh_posdd[b + j];
        sub[j]->torque   = sh_cur[b + j];
        sub[j]->kp = 0;
        sub[j]->kd = 0;
    }
    frame.check_sum = 0;

    if (spi_xfer((uint8_t)board, sizeof frame, (uint8_t *)&frame, (uint8_t *)&rx) != ESP_OK)
        return false;
    /* pending config reply, not feedback (see driver_board_sync_write) -
     * send the frame once more and read the real feedback behind it. */
    if (rx.status == START_CONFIG) {
        if (spi_xfer((uint8_t)board, sizeof frame, (uint8_t *)&frame, (uint8_t *)&rx) != ESP_OK)
            return false;
        if (rx.status == START_CONFIG) return true;   /* still not feedback */
    }

    servo_fb_sub_t *fb[3] = { &rx.s1, &rx.s2, &rx.s3 };
    for (int j = 0; j < 3; j++) {
        fb_position[b + j] = (uint16_t)((float)fb[j]->position * 1024.0f / db_scale_dd);
        fb_posdd[b + j]    = fb[j]->position;
        fb_current[b + j]  = fb[j]->torque;
        fb_temp_dc[b + j]  = (int16_t)(fb[j]->res & 0xFFFFu);
    }
    return true;
}

bool driver_board_direct(int servo, uint16_t mode, float pos_deg, int16_t current_mA)
{
    if (servo < 1 || servo > 12) return false;
    if (pos_deg < 0)   pos_deg = 0;
    if (pos_deg > db_scale_dd/10.0f) pos_deg = db_scale_dd/10.0f;

    int idx = db_phys(servo) - 1;                  /* logical -> physical */
    sh_mode[idx]  = mode;
    sh_posdd[idx] = (uint16_t)(pos_deg * 10.0f);   /* RAW angle, no flip */
    sh_cur[idx]   = current_mA;
    return board_resend(idx / 3);
}

bool driver_board_poll(int servo)
{
    if (servo < 1 || servo > 12) return false;
    return board_resend((db_phys(servo) - 1) / 3);
}

int16_t driver_board_present_current(int ch)
{
    if (ch < 1 || ch > 12) return 0;
    return fb_current[db_phys(ch) - 1];
}

float driver_board_present_temperature(int ch)
{
    if (ch < 1 || ch > 12) return 0.0f;
    return (float)fb_temp_dc[db_phys(ch) - 1] / 10.0f;
}

uint16_t driver_board_present_position(int ch)
{
    if (ch < 1 || ch > 12) return 0;
    return fb_position[db_phys(ch) - 1];
}

/* Raw AT32 present angle in deci-degrees (0.1 deg per count), straight from the
 * feedback frame with no rescaling. driver_board_present_position() quantises
 * the same reading to 1024 SCS ticks (~0.26 deg); use this one when resolution
 * matters, e.g. differentiating position to get slew rate.                   */
uint16_t driver_board_present_posdd(int ch)
{
    if (ch < 1 || ch > 12) return 0;
    return fb_posdd[db_phys(ch) - 1];
}
