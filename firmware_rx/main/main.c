#include <string.h>

#include "dap_defs.h"
#include "dap_protocol.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "probe_types.h"
#include "usb_host_bridge.h"
#include "wireless_link.h"

static const char *TAG = "rx_main";

static volatile probe_mode_t s_mode = PROBE_MODE_DAP;
static volatile bool s_mode_dirty;
static TaskHandle_t s_hb_task;

static void on_dap_abort(void)
{
    dap_protocol_abort_transfer();
}

static void on_sys_mode(probe_mode_t mode)
{
    if (mode != s_mode) {
        s_mode = mode;
        s_mode_dirty = true;
    }
    if (s_hb_task) {
        xTaskNotifyGive(s_hb_task);
    }
}

static void dap_rx_task(void *arg)
{
    (void)arg;
    static uint8_t req[DAP_PACKET_SIZE];
    static uint8_t resp[DAP_PACKET_SIZE];

    for (;;) {
        uint16_t req_len = sizeof(req);
        uint8_t seq = 0;
        uint8_t gen = 0;
        if (wl_dap_recv_request(req, &req_len, &seq, &gen, portMAX_DELAY) != ESP_OK) {
            continue;
        }
        if (req_len == 0U) {
            continue;
        }
        if (req[0] == ID_DAP_TransferAbort) {
            dap_protocol_abort_transfer();
            continue;
        }
        if (s_mode != PROBE_MODE_DAP) {
            resp[0] = req[0];
            resp[1] = DAP_ERROR;
            (void)wl_dap_send_response(resp, 2U, seq, gen);
            continue;
        }

        const uint16_t resp_len = dap_protocol_execute(req, req_len, resp);
        if (resp_len > 0U) {
            (void)wl_dap_send_response(resp, resp_len, seq, gen);
        }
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
            if (strcmp(line, "LOOPBACK ON") == 0) {
                usb_host_bridge_set_loopback(true);
            } else if (strcmp(line, "LOOPBACK OFF") == 0) {
                usb_host_bridge_set_loopback(false);
            } else if (strcmp(line, "STATUS") == 0) {
                probe_usb_target_info_t info;
                usb_host_bridge_get_target_info(&info);
                wl_stats_t ws;
                wl_get_stats(&ws);
                ESP_LOGI(TAG, "[CMD] mode=%s loopback=%d tgt=%s(%04X:%04X) tx_ok=%lu retry=%lu fail=%lu rx_ok=%lu crc=%lu dup=%lu",
                         s_mode == PROBE_MODE_DAP ? "DAP" : "ISP",
                         usb_host_bridge_is_loopback() ? 1 : 0,
                         info.label, info.vid, info.pid,
                         (unsigned long)ws.tx_ok, (unsigned long)ws.tx_retry, (unsigned long)ws.tx_fail,
                         (unsigned long)ws.rx_ok, (unsigned long)ws.rx_crc_err, (unsigned long)ws.rx_drop_dup);
            }
        } else if (pos < sizeof(line) - 1) {
            line[pos++] = (char)ch;
        }
    }
}

static void heartbeat_task(void *arg)
{
    (void)arg;
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1500));
        if (s_mode_dirty) {
            s_mode_dirty = false;
            if (s_mode == PROBE_MODE_USB_ISP) {
                dap_protocol_disable_port();
                usb_host_bridge_set_enabled(true);
                ESP_LOGI(TAG, "Switched to mode: USB_ISP");
            } else {
                usb_host_bridge_set_enabled(false);
                dap_protocol_clear_abort();
                ESP_LOGI(TAG, "Switched to mode: DAP/JTAG");
            }
        }
        probe_usb_target_info_t info;
        usb_host_bridge_get_target_info(&info);
        (void)wl_sys_ping(s_mode, &info);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== ESP32-S3 Wireless Probe Receiver v3.2 (IDF 6.1.1) ===");

    dap_protocol_init();

    const wl_callbacks_t cbs = {
        .on_dap_abort = on_dap_abort,
        .on_sys_mode = on_sys_mode,
        .on_sys_target_status = NULL,
        .on_cdc_data = usb_host_bridge_on_downlink_data,
        .get_cdc_credits = usb_host_bridge_get_credits,
        .on_cdc_ctrl = usb_host_bridge_on_ctrl,
    };
    wl_dap_set_abort_poll(dap_protocol_abort_requested);

    ESP_ERROR_CHECK(wl_init(WL_ROLE_RECEIVER, &cbs));

    if (usb_host_bridge_init() != ESP_OK) {
        ESP_LOGW(TAG, "USB Host bridge init failed; DAP/JTAG remains active");
    }
    usb_host_bridge_set_enabled(false);

    /* Pin DAP/JTAG bit-bang engine exclusively to Core 1 for deterministic timing */
    xTaskCreatePinnedToCore(dap_rx_task, "dap_rx", 8192, NULL, 18, NULL, 1);
    xTaskCreatePinnedToCore(heartbeat_task, "rx_hb", 3072, NULL, 3, &s_hb_task, 0);
    xTaskCreatePinnedToCore(console_cmd_task, "rx_cmd", 3072, NULL, 2, NULL, 0);

    ESP_LOGI(TAG, "Receiver ready: SWD(IO33/34/48) JTAG(IO38-42/48) USB-Host(IO19/20)");
}
