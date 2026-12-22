/* servos.c - see servos.h */
#include "servos.h"
#include "driver_board.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

#define TAG "SERVO"

static float    s_off[13];
static float    s_cmd[13];
static uint16_t s_goal[13];
static int      s_cur = SV_CUR_MA;
static float    s_full = 310.0f;

static void nvs_rd_float(nvs_handle_t h, const char *k, float *v)
{
    float x; size_t n = sizeof x;
    if (nvs_get_blob(h, k, &x, &n) == ESP_OK && n == sizeof x && isfinite(x)) *v = x;
}

void servos_reload_offsets(void)
{
    nvs_handle_t h;
    if (nvs_open("parameter", NVS_READONLY, &h) != ESP_OK) return;
    for (int i = 1; i <= 12; i++) { char k[12]; snprintf(k, sizeof k, "offset%d", i); nvs_rd_float(h, k, &s_off[i]); }
    nvs_close(h);
}

/* minipupperesp guard_apply(): range_position_deg = full - 2 g on every board, and the host scale to match */
static void guard_apply(float g)
{
    const float cpd = 4096.0f / s_full, rng = s_full - 2.0f * g;
    int ok = 0;
    for (int sid = 1; sid <= 12; sid++)
        if (driver_board_set_param(sid, 1, g * cpd) && driver_board_set_param(sid, 2, 4096.0f - g * cpd) &&
            driver_board_set_param(sid, 3, rng)) ok++;
    driver_board_set_scale_dd(rng * 10.0f);
    ESP_LOGI(TAG, "guard %.1f deg sent to %d of 12 servos (range %.1f)", (double)g, ok, (double)rng);
}

void servos_init(void)
{
    for (int i = 0; i <= 12; i++) { s_off[i] = 0.0f; s_cmd[i] = 0.0f; s_goal[i] = 511; }
    servos_reload_offsets();
    driver_board_init();
    vTaskDelay(pdMS_TO_TICKS(1000));              /* the servo power rails settle */
    float g = 0.0f;
    nvs_handle_t h;
    if (nvs_open("parameter", NVS_READONLY, &h) == ESP_OK) {
        nvs_rd_float(h, "fullrng", &s_full);
        nvs_rd_float(h, "guard", &g);
        nvs_close(h);
    }
    if (g > 0.0f && 2.0f * g < s_full) guard_apply(g);
    ESP_LOGI(TAG, "offsets: %.1f %.1f %.1f | %.1f %.1f %.1f | %.1f %.1f %.1f | %.1f %.1f %.1f, scale %.0f deg",
             (double)s_off[1], (double)s_off[2], (double)s_off[3], (double)s_off[4], (double)s_off[5], (double)s_off[6],
             (double)s_off[7], (double)s_off[8], (double)s_off[9], (double)s_off[10], (double)s_off[11], (double)s_off[12],
             (double)(driver_board_get_scale_dd() / 10.0f));
    /* first frame: the stand (all centred on the calibration), so the legs do not jump when motion starts */
    float z[13] = { 0 };
    servos_set_deg(z);
    servos_flush();
}

void servos_set_deg(const float d[13])
{
    const float scale = driver_board_get_scale_dd();
    for (int i = 1; i <= 12; i++) {
        s_cmd[i] = d[i];
        int sig = 511 + (int)((d[i] + s_off[i]) * 10240.0f / scale);
        if (sig < 0) sig = 0;
        if (sig > 1023) sig = 1023;
        s_goal[i] = (uint16_t)sig;
    }
}

void servos_flush(void)
{
    static int64_t last = 0;
    while (esp_timer_get_time() - last < 5000) vTaskDelay(1);
    last = esp_timer_get_time();
    uint16_t pos[12], cur[12];
    for (int i = 0; i < 12; i++) { pos[i] = s_goal[i + 1]; cur[i] = (uint16_t)s_cur; }
    driver_board_sync_write(pos, cur);
}

void  servos_set_cur(int mA) { s_cur = mA < 0 ? 0 : mA > 2000 ? 2000 : mA; }
float servos_offset(int id) { return id >= 1 && id <= 12 ? s_off[id] : 0.0f; }
void  servos_set_offset(int id, float deg) { if (id >= 1 && id <= 12 && deg > -90.0f && deg < 90.0f) s_off[id] = deg; }

bool servos_save_offsets(void)
{
    nvs_handle_t h;
    if (nvs_open("parameter", NVS_READWRITE, &h) != ESP_OK) return false;
    bool ok = true;
    for (int i = 1; i <= 12; i++) {
        char k[12]; snprintf(k, sizeof k, "offset%d", i);
        ok &= nvs_set_blob(h, k, &s_off[i], sizeof(float)) == ESP_OK;
    }
    ok &= nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

/* driver_board_sync_write() sends dd = scale - sig * scale / 1024; so sig = (scale - dd) * 1024 / scale and the
 * servo_write() angle is (sig - 511) * scale / 10240 */
float servos_meas_raw_deg(int id) { return id >= 1 && id <= 12 ? (float)driver_board_present_posdd(id) / 10.0f : 0.0f; }
float servos_meas_ik_deg(int id)
{
    if (id < 1 || id > 12) return 0.0f;
    const float scale = driver_board_get_scale_dd(), dd = (float)driver_board_present_posdd(id);
    const float sig = (scale - dd) * 1024.0f / scale;
    return (sig - 511.0f) * scale / 10240.0f - s_off[id];
}
int   servos_meas_mA(int id) { return id >= 1 && id <= 12 ? driver_board_present_current(id) : 0; }
float servos_meas_tempC(int id) { return id >= 1 && id <= 12 ? driver_board_present_temperature(id) : 0.0f; }
float servos_cmd_ik_deg(int id) { return id >= 1 && id <= 12 ? s_cmd[id] : 0.0f; }
float servos_scale_deg(void) { return driver_board_get_scale_dd() / 10.0f; }
