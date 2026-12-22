idf_component_register(SRCS "main.c" "servos.c" "driver_board.c" "stanford_gait.c" "stanford_kinematics.c"
                            "body.c" "motion.c" "moves.c" "arm.c" "net.c" "web.c" "face_gif.c" "gif_decode.c"
                       INCLUDE_DIRS "."
                       EMBED_TXTFILES "index.html"
                       EMBED_FILES "face.gif"
                       PRIV_REQUIRES common esp_lcd esp_wifi esp_event esp_netif nvs_flash esp_http_server
                                     esp_driver_gpio esp_driver_spi esp_timer)
