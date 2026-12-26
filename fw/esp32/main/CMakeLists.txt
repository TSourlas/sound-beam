set(COMMON ${CMAKE_CURRENT_LIST_DIR}/../../common)
idf_component_register(
    SRCS main.c bt_audio.c rp_link.c setup_web.c fw_update.c settings.c
         ${COMMON}/proto/beam_link.c
    INCLUDE_DIRS . ${COMMON}/proto ${COMMON}/board
    EMBED_TXTFILES index.html
    REQUIRES bt esp_driver_i2s esp_driver_uart esp_wifi esp_netif esp_event esp_http_server
             app_update nvs_flash esp_timer mbedtls)
