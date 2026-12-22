/* bus6.h - SPI link to the arm's TWO motor modules (6 motors) on the MP4 ESP32 CORE.
 *
 *   module 0 = BASE  module: motors 1, 2, 3   (turn, shoulder ring, elbow horn - inner shaft)
 *   module 1 = WRIST module: motors 4, 5, 6   (wrist roll, finger A ring, finger B inner shaft)
 * Any two of CN3..CN6: at power-on bus6_init() asks all four which ones answer. The base is BUS6_CN_BASE_PREF if it
 * answers (changed with bus6_swap(), saved), else the lower connector.
 * (Saved in NVS "arm6bus", used again if a module does not answer at power-on.)
 * Which motor drives which joint can be changed in the calibration (map), so plugging them the other way round only
 * needs a new map, not a new build.
 *
 * Same wire protocol as the dog (minipupperesp/main/driver_board.c) and roboarm/main/arm_bus.c: 36-byte frames,
 * angles in 0.1 deg (0 .. the motor's range, 310 deg by default), "torque" = current cap in mA in position mode.
 * Wiring: SPI2  MOSI 6  MISO 17  CLK 16,  CS: CN3 15, CN4 7, CN5 4, CN6 5.                         */
#ifndef BUS6_H
#define BUS6_H
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define BUS6_CN_BASE   6      /* when nothing answers at power-on: base (bottom) module on CN6, */
#define BUS6_CN_WRIST  3      /* the wrist / gripper module on CN3                              */
#define BUS6_CN_BASE_PREF 6   /* the base's connector, unless bus6_swap() saved another */

#define BUS6_LIMP      0
#define BUS6_POSITION  1

typedef struct {
    float deg[3];       /* measured raw angle of the module's motor 1..3, deg */
    int   mA[3];
    float tempC[3];
} bus6_fb_t;

void bus6_init(void);
int  bus6_cn(int module);      /* the connector (3..6) module 0 (base) / 1 (wrist) was found on */
void bus6_swap(void);          /* base <-> wrist (call with the motors limp); remembered */
/* one frame to module 0 (base) or 1 (wrist). mode BUS6_*, goal raw deg, current cap per motor. true = it answered. */
bool bus6_xfer(int module, int mode, const float goal_deg[3], const int cur_mA[3], bus6_fb_t *fb);

/* the AT32's own parameters (ids as in driver_board.h: 3 = range_position_deg ...), motor 1..6 */
bool bus6_get_param(int motor, int id, float *out);
bool bus6_set_param(int motor, int id, float value);
bool bus6_save_params(int module);

#ifdef __cplusplus
}
#endif
#endif
