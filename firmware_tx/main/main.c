#include <string.h>

#include "app_settings.h"
#include "app_state.h"
#include "display_i80.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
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
static volatile bool s_clk_sync_req;
static volatile bool s_clk_sync_val;
static TaskHandle_t s_sys_task;

static void on_target_status(const probe_usb_target_info_t *info)
{
    app_state_set_target(info);
}

static void on_mode_switch_requested(probe_mode_t next_mode)
{
    s_switch_target = next_mode;
    s_switch_req = true;
    if (s_sys_task) {
        xTaskNotifyGive(s_sys_task);
    }
}

static void on_dap_clk_sync_requested(bool fast_clk)
{
    s_clk_sync_val = fast_clk;
    s_clk_sync_req = true;
    if (s_sys_task) {
        xTaskNotifyGive(s_sys_task);
    }
}

static void console_cmd_task(void *arg)
{
    (void)arg;
    (void)uart_driver_install(UART_NUM_0, 512, 0, 0, NULL, 0);
    char line[64];
    size_t pos = 0;

    for (;;) {
        uint8_t ch = 0;
        if (uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(50)) <= 0) {
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (pos == 0) continue;
            line[pos] = '\0';
            pos = 0;
            if (strcmp(line, "MODE ISP") == 0) {
                app_state_set_switching(true);
                on_mode_switch_requested(PROBE_MODE_USB_ISP);
            } else if (strcmp(line, "MODE DAP") == 0) {
                app_state_set_switching(true);
                on_mode_switch_requested(PROBE_MODE_DAP);
            } else if (strcmp(line, "FLIP") == 0) {
                ui_lvgl_request_flip();
            } else if (strcmp(line, "PKT 64") == 0 || strcmp(line, "PKT 256") == 0 || strcmp(line, "PKT 1024") == 0) {
                const uint16_t sz = (strcmp(line, "PKT 64") == 0) ? 64U :
                                    (strcmp(line, "PKT 256") == 0) ? 256U : 1024U;
                const esp_err_t err = app_settings_save_dap_mode(sz, false);
                bool live_ok = true;
                if (s_boot_mode == PROBE_MODE_DAP) {
                    live_ok = usb_dap_mode_set_packet_size(sz, false);
                }
                ESP_LOGI(TAG, "[CMD] pkt=%u saved=%s live=%d", (unsigned)sz, esp_err_to_name(err), live_ok ? 1 : 0);
            } else if (strcmp(line, "CLK HI") == 0 || strcmp(line, "CLK LO") == 0) {
                const bool fast = (strcmp(line, "CLK HI") == 0);
                app_state_set_dap_fast_clk(fast);
                const esp_err_t err = app_settings_save_dap_fast_clk(fast);
                on_dap_clk_sync_requested(fast);
                ESP_LOGI(TAG, "[CMD] clk=%s saved=%s", fast ? "HI" : "LO", esp_err_to_name(err));
            } else if (strcmp(line, "STATUS") == 0) {
                app_state_snapshot_t st;
                app_state_get(&st);
                ESP_LOGI(TAG, "[CMD] mode=%s clk=%s rate=%u link=%d rssi=%d flip=%d tgt=%s(%04X:%04X) baud=%lu dtr=%d rts=%d tx=%lu rx=%lu heap=%lu min=%lu blk=%lu",
                         st.mode == PROBE_MODE_DAP ? "DAP" : "ISP",
                         st.dap_fast_clk ? "HI" : "LO",
                         (unsigned)wl_get_rate_tier(),
                         st.link_online ? 1 : 0, (int)st.rssi, st.lcd_flipped ? 1 : 0,
                         st.target.label, st.target.vid, st.target.pid,
                         (unsigned long)st.baud_rate, st.dtr ? 1 : 0, st.rts ? 1 : 0,
                         (unsigned long)st.tx_bytes, (unsigned long)st.rx_bytes,
                         (unsigned long)esp_get_free_heap_size(),
                         (unsigned long)esp_get_minimum_free_heap_size(),
                         (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
            }
        } else if (pos < sizeof(line) - 1) {
            line[pos++] = (char)ch;
        }
    }
}

static void sys_task(void *arg)
{
    (void)arg;
    bool prev_online = false;
    uint8_t prev_peer_boot = 0U;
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

        if (s_clk_sync_req) {
            const bool fast = s_clk_sync_val;
            s_clk_sync_req = false;
            const esp_err_t cerr = wl_sys_set_dap_fast_clk(fast, 600);
            ESP_LOGI(TAG, "Synced DAP clock -> %s (%s)", fast ? "HI" : "LO", esp_err_to_name(cerr));
        }

        (void)wl_sys_ping(s_boot_mode, NULL);
        const bool online = wl_is_peer_online();
        const uint8_t pboot = wl_get_peer_boot_id();
        if (s_boot_mode == PROBE_MODE_USB_ISP && online &&
            (!prev_online || (pboot != 0U && prev_peer_boot != 0U && pboot != prev_peer_boot))) {
            ESP_LOGI(TAG, "RX online/reboot detected (boot %u -> %u); resyncing CDC ctrl",
                     (unsigned)prev_peer_boot, (unsigned)pboot);
            usb_cdc_mode_on_peer_reconnected();
        }
        prev_online = online;
        if (pboot != 0U) {
            prev_peer_boot = pboot;
        }
        app_state_set_link(online, wl_get_last_rssi());
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== ESP32-S3 Wireless Probe Transmitter v3.3 (IDF 6.1.1) ===");

    ESP_ERROR_CHECK(app_settings_init());
    app_settings_t cfg;
    app_settings_load(&cfg);
    s_boot_mode = cfg.mode;

    app_state_init(cfg.mode, cfg.dap_packet_size, cfg.dap_compat, cfg.dap_fast_clk, cfg.lcd_flipped);
    app_state_set_switch_cb(on_mode_switch_requested);
    app_state_set_clk_sync_cb(on_dap_clk_sync_requested);

    (void)ui_lvgl_init();

    const wl_callbacks_t cbs = {
        .on_dap_abort = NULL,
        .on_sys_mode = NULL,
        .on_sys_dap_fast_clk = NULL,
        .on_sys_target_status = on_target_status,
        .on_cdc_data = usb_cdc_mode_on_uplink_data,
        .get_cdc_credits = usb_cdc_mode_get_credits,
        .on_cdc_ctrl = NULL,
    };
    if (wl_init(WL_ROLE_TRANSMITTER, &cbs) != ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW init failed; USB remains available");
    } else {
        wl_sys_set_local_dap_pkt_size(cfg.dap_packet_size);
        (void)wl_sys_set_mode(s_boot_mode, 400);
        (void)wl_sys_set_dap_fast_clk(cfg.dap_fast_clk, 400);
    }

    if (s_boot_mode == PROBE_MODE_DAP) {
        ESP_ERROR_CHECK(usb_dap_mode_start(cfg.dap_packet_size, cfg.dap_compat));
    } else {
        ESP_ERROR_CHECK(usb_cdc_mode_start());
    }

    xTaskCreatePinnedToCore(sys_task, "tx_sys", 4096, NULL, 3, &s_sys_task, 0);
    xTaskCreatePinnedToCore(console_cmd_task, "tx_cmd", 3072, NULL, 2, NULL, 0);
    ESP_LOGI(TAG, "Transmitter ready in mode: %s",
             (s_boot_mode == PROBE_MODE_DAP) ? "DAP/JTAG" : "USB_ISP");
}
