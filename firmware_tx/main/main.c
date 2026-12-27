#include "app_settings.h"
#include "app_state.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ui_lvgl.h"
#include "usb_cdc_mode.h"
#include "usb_dap_mode.h"
#include "wireless_link.h"

static const char *TAG = "tx_main";

static probe_mode_t s_boot_mode;
static volatile bool s_switch_req;
static volatile probe_mode_t s_switch_target;

static void on_target_status(const probe_usb_target_info_t *info)
{
    app_state_set_target(info);
}

static void on_mode_switch_requested(probe_mode_t next_mode)
{
    s_switch_target = next_mode;
    s_switch_req = true;
}

static void sys_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (s_switch_req) {
            const probe_mode_t next = s_switch_target;
            ESP_LOGI(TAG, "Switching probe mode -> %s", (next == PROBE_MODE_DAP) ? "DAP/JTAG" : "USB_ISP");
            (void)app_settings_save_mode(next);
            (void)wl_sys_set_mode(next, 600);
            if (s_boot_mode == PROBE_MODE_DAP) {
                usb_dap_mode_stop();
            } else {
                usb_cdc_mode_stop();
            }
            vTaskDelay(pdMS_TO_TICKS(250));
            esp_restart();
        }

        (void)wl_sys_ping(s_boot_mode, NULL);
        app_state_set_link(wl_is_peer_online(), wl_get_last_rssi());
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== ESP32-S3 Wireless Probe Transmitter v3.0 (IDF 6.1.1) ===");

    ESP_ERROR_CHECK(app_settings_init());
    app_settings_t cfg;
    app_settings_load(&cfg);
    s_boot_mode = cfg.mode;

    app_state_init(cfg.mode, cfg.dap_packet_size, cfg.dap_compat, cfg.lcd_flipped);
    app_state_set_switch_cb(on_mode_switch_requested);

    (void)ui_lvgl_init();

    const wl_callbacks_t cbs = {
        .on_dap_abort = NULL,
        .on_sys_mode = NULL,
        .on_sys_target_status = on_target_status,
        .on_cdc_data = usb_cdc_mode_on_uplink_data,
        .get_cdc_credits = usb_cdc_mode_get_credits,
        .on_cdc_ctrl = NULL,
    };
    if (wl_init(WL_ROLE_TRANSMITTER, &cbs) != ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW init failed; USB remains available");
    } else {
        (void)wl_sys_set_mode(s_boot_mode, 400);
    }

    if (s_boot_mode == PROBE_MODE_DAP) {
        ESP_ERROR_CHECK(usb_dap_mode_start(cfg.dap_packet_size, cfg.dap_compat));
    } else {
        ESP_ERROR_CHECK(usb_cdc_mode_start());
    }

    xTaskCreatePinnedToCore(sys_task, "tx_sys", 4096, NULL, 3, NULL, 0);
    ESP_LOGI(TAG, "Transmitter ready in mode: %s",
             (s_boot_mode == PROBE_MODE_DAP) ? "DAP/JTAG" : "USB_ISP");
}
