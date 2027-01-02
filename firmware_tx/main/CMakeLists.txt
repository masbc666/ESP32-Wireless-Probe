idf_component_register(
    SRCS
        "main.c"
        "app_settings.c"
        "app_state.c"
        "usb_dap_mode.c"
        "usb_cdc_mode.c"
        "display_i80.c"
        "touch_cst816d.c"
        "ui_lvgl.c"
    INCLUDE_DIRS "."
    REQUIRES
        board_config
        dap_common
        wireless_link
        cherryusb
        lvgl
        driver
        esp_driver_uart
        esp_lcd
        esp_timer
        nvs_flash
    LDFRAGMENTS "linker.lf"
)
