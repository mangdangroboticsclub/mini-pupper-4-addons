/* pupperarm / arm - firmware for the board that drives PUPPER ARM 6 (an MP4 ESP32 CORE riding on the arm).
 *
 *   bus6    SPI frames to the two motor modules: base + wrist on any two of CN3..CN6 (found at power-on)
 *   ctrl    200 Hz control: follows the dog's targets through the limits, calibration, faults
 *   link    ESP-NOW to the dog: finds it on its channel, pairs, follows, reports 25x a second
 *   face    the screen, if one is plugged in: eyes + the link line
 *   solo    no dog after 8 s: its own hotspot "pupperarm-arm-XXXX" + a page to test and calibrate the arm alone
 * With the dog, everything (calibration too) is on the dog's page.                          */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "bus6.h"
#include "ctrl.h"
#include "link.h"
#include "face_gif.h"

void app_main(void)
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    face_gif_start();                /* own task; the arm works without a screen */
    face_gif_set_text("ARM: starting");
    bus6_init();
    vTaskDelay(pdMS_TO_TICKS(300));  /* the motor boards boot */
    ctrl_start();                    /* control task, core 1 */
    link_start();                    /* ESP-NOW, core 0 */
    ESP_LOGI("BOOT", "pupperarm arm board ready");
}
