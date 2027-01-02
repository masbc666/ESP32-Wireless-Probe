idf_component_register(
    SRCS "wl_frame.c" "wireless_link.c"
    INCLUDE_DIRS "include"
    REQUIRES board_config esp_wifi nvs_flash esp_netif esp_event esp_timer
    LDFRAGMENTS "linker.lf"
)
