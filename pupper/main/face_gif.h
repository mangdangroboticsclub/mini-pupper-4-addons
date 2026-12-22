/*
 * face_gif -- loop one embedded GIF on the robot's face screen.
 *
 * The ST7789 320x240 panel on SPI3 (same wiring as the main firmware,
 * mpx/main/display/display_hw.c), driven directly through esp_lcd: no LVGL
 * and no PSRAM. The GIF (main/face.gif, embedded with EMBED_FILES) is
 * decoded one line at a time by gif_decode.c and streamed to the panel,
 * so the whole thing needs about 21 KB of internal RAM (+4 KB task stack).
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Bring the panel up and start the task that loops the face GIF.
 *  Safe to call once at boot; a second call does nothing. If the panel
 *  cannot be brought up the error is logged and returned, and the rest
 *  of the firmware carries on without a face. */
esp_err_t face_gif_start(void);

/** Pause (true) or resume (false) the animation. The last frame stays up. */
void face_gif_pause(bool pause);

/** One line of text along the bottom of the screen, over the face (e.g. "Mangdang: 192.168.1.23").
 *  "" = none. The part after ": " is drawn yellow. Safe from any task. */
void face_gif_set_text(const char *text);

/** Eye mood: 0 = normal, 1 = evil (angry red squint), 2 = evil with the robot upside down (the slant is drawn on the
 *  other edge so it still looks angry), 3 = happy (yellow ^ ^ arcs, bobbing), 4 = nervous (small darting eyes,
 *  trembling, a sweat drop), 5 = determined (a yellow squint), 6 = squeezed shut (> <), 7 = glitch (the eyes'
 *  rows jump sideways, colour flicker), 8 = off (black), 9 = loading spinner, 10 = progress bar filling to 100 % in
 *  2.3 s (9 and 10 also show "system: rebooting..." on the bottom line, the real line comes back after),
 *  11 = googly eyes (the pupils slosh with face_gif_imu()), 12 = cobra (the Mini Pupper eyes, narrower, lime <-> teal,
 *  leaning with the body via face_gif_imu()), 13 = the Maneki-neko picture (a lucky cat, its right paw raised),
 *  14 = the same with the paw beckoning (one beckon every 1.15 s, from when 14 is set - the Maneki-neko move).
 *  15 = chase (the eyes squint and dart to the side, quivering - the Chase-tail move), 16 = dizzy (each eye orbits a
 *  small circle), 17 = love-struck (pink hearts beating lub-dub), 18 = shifty (half-lidded, sliding left - right),
 *  19 = shock (the eyes pop 1.3x bigger and tremble), 20 = drowsy (the lids droop slowly), 21 = asleep (shut to a line),
 *  22 = looking down, 23 = round eyes (two yellow circles, they blink), 24 = one big yellow O (pops in, wobbles; back to 23 it splits into two eyes),
 *  25 = dizzy round eyes (each orbits a small circle), 26 = a big yellow letter E, written bar by bar (one every 0.33 s) - the LOVE letters.
 *  Evil and determined fade in and out over 0.4 s.
 *  Safe from any task. */
void face_gif_set_evil(int mode);

/** The IMU for the googly eyes: accelerometer (g) and yaw rate gz (deg/s), x left, y forward, z down - as
 *  pupper_telem_imu() gives them. Call it often (every 10-30 ms) while they are up; safe from any task. */
void face_gif_imu(float ax, float ay, float az, float gz);

#ifdef __cplusplus
}
#endif
