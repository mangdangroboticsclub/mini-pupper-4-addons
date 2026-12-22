idf_component_register(SRCS "main.c" "bus6.c" "ctrl.c" "link.c" "solo.c" "face_gif.c" "gif_decode.c"
                       INCLUDE_DIRS "."
                       EMBED_FILES "face.gif"
                       EMBED_TXTFILES "solo.html"
                       PRIV_REQUIRES common esp_lcd esp_wifi esp_event esp_netif nvs_flash esp_http_server
                                     esp_driver_gpio esp_driver_spi esp_timer)
