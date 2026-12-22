/* pupperarm / pupper - firmware for the Mini Pupper that carries PUPPER ARM 6.
 *
 *   servos   the 12 leg servos: your minipupperesp calibration (NVS "parameter"), output, feedback
 *   motion   15 ms task: stand / walk (Stanford gait) / dances / tap-to-pick / servo studio / limp
 *   body     body pose -> paw targets;  moves: the dances and the arm's show-off animations
 *   arm      ESP-NOW to the arm board: pairing, targets, IK, round-trip time, the arm's state
 *   net      its own hotspot "pupperarm-XXXX" (password "pupperarm"), channel 6;  web: the page + JSON API
 *   face     the eyes on the screen + a status line                                                               */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "servos.h"
#include "motion.h"
#include "arm.h"
#include "net.h"
#include "web.h"
#include "face_gif.h"

void app_main(void)
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    face_gif_start();
    face_gif_set_text("pupperarm: starting");
    servos_init();                    /* calibration, the 4 leg boards, the stand */
    net_start();                      /* hotspot on channel 6 */
    arm_start();                      /* ESP-NOW: HELLO until the arm answers */
    motion_start();                   /* 15 ms motion task, core 1 */
    web_start();
    ESP_LOGI("BOOT", "pupperarm dog ready: join \"%s\" (password \"%s\"), open http://192.168.4.1", net_ssid(), NET_PASS);
}
