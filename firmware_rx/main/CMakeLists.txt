idf_component_register(
    SRCS
        "main.c"
        "dap_gpio.c"
        "dap_swd.c"
        "dap_jtag.c"
        "dap_protocol.c"
        "usb_host_bridge.c"
    INCLUDE_DIRS "."
    REQUIRES
        board_config
        dap_common
        wireless_link
        esp_driver_gpio
        esp_driver_uart
        esp_timer
        usb
        usb_host_cdc_acm
        usb_host_ch34x_vcp
        usb_host_cp210x_vcp
        usb_host_ftdi_vcp
    LDFRAGMENTS "linker.lf"
)
