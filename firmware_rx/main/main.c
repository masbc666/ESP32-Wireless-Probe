#include <string.h>

#include "dap_defs.h"
#include "dap_gpio.h"
#include "dap_protocol.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "probe_types.h"
#include "usb_host_bridge.h"
#include "wireless_link.h"

static const char *TAG = "rx_main";

static volatile probe_mode_t s_mode = PROBE_MODE_DAP;
static volatile bool s_mode_dirty;
static volatile bool s_dap_mode_dirty;
static volatile bool s_dap_fast_clk = true;
static volatile bool s_clk_dirty;
static volatile uint16_t s_dap_pkt_size = DAP_PACKET_SIZE;
static volatile bool s_pkt_size_dirty;
static TaskHandle_t s_hb_task;

static void on_dap_abort(void)
{
    dap_protocol_abort_transfer();
}

static void on_sys_mode(probe_mode_t mode)
{
    if (mode != PROBE_MODE_DAP && mode != PROBE_MODE_USB_ISP) {
        return;
    }
    if (mode != s_mode) {
        s_mode = mode;
        s_mode_dirty = true;
        s_dap_mode_dirty = true;
        if (mode == PROBE_MODE_USB_ISP) {
            /* Wake/abort any long-running Core 1 SWJ_Pins/Transfer promptly;
             * actual port disable & GPIO reconfiguration still run serialized on Core 1. */
            dap_protocol_abort_transfer();
        }
    }
    if (s_hb_task) {
        xTaskNotifyGive(s_hb_task);
    }
}

static void on_sys_dap_fast_clk(bool fast_clk)
{
    if (fast_clk != s_dap_fast_clk) {
        s_dap_fast_clk = fast_clk;
        s_clk_dirty = true;
        if (s_hb_task) {
            xTaskNotifyGive(s_hb_task);
        }
    }
}

static void on_sys_dap_pkt_size(uint16_t pkt_size)
{
    if ((pkt_size == 64U || pkt_size == 256U || pkt_size == 1024U) && pkt_size != s_dap_pkt_size) {
        s_dap_pkt_size = pkt_size;
        s_pkt_size_dirty = true;
        if (s_hb_task) {
            xTaskNotifyGive(s_hb_task);
        }
    }
}

static void on_queued_resp_cb(const uint8_t *resp, uint16_t resp_len,
                              uint8_t seq, uint8_t gen, void *ctx)
{
    (void)ctx;
    (void)wl_dap_send_response(resp, resp_len, seq, gen);
}

static void dap_apply_pending_cfg(void)
{
    if (s_dap_mode_dirty) {
        s_dap_mode_dirty = false;
        if (s_mode == PROBE_MODE_USB_ISP) {
            dap_protocol_disable_port();
        } else {
            dap_protocol_clear_abort();
        }
    }
    if (s_clk_dirty) {
        s_clk_dirty = false;
        dap_gpio_set_fast_mode(s_dap_fast_clk);
        ESP_LOGI(TAG, "DAP clock mode -> %s", s_dap_fast_clk ? "HIGH-SPEED" : "LOW-SPEED");
    }
    if (s_pkt_size_dirty) {
        s_pkt_size_dirty = false;
        dap_protocol_set_info(NULL, s_dap_pkt_size);
    }
}

static void dap_rx_task(void *arg)
{
    (void)arg;
    static uint8_t req[DAP_PACKET_SIZE];
    static uint8_t resp[DAP_PACKET_SIZE];

    for (;;) {
        dap_apply_pending_cfg();
        uint16_t req_len = sizeof(req);
        uint8_t seq = 0;
        uint8_t gen = 0;
        bool is_queued = false;
        if (wl_dap_recv_request(req, &req_len, &seq, &gen, &is_queued, pdMS_TO_TICKS(50)) != ESP_OK) {
            continue;
        }
        dap_apply_pending_cfg();
        if (req_len == 0U) {
            continue;
        }
        if (req[0] == ID_DAP_TransferAbort) {
            dap_protocol_abort_transfer();
            dap_protocol_queue_clear();
            continue;
        }
        if (s_mode != PROBE_MODE_DAP) {
            dap_protocol_queue_clear();
            resp[0] = req[0];
            resp[1] = DAP_ERROR;
            (void)wl_dap_send_response(resp, 2U, seq, gen);
            continue;
        }
        if (is_queued && dap_protocol_queue_push(req, req_len, seq, gen)) {
            continue;
        }
        dap_protocol_clear_abort();
        if (dap_protocol_queue_count() > 0U) {
            dap_protocol_queue_flush(on_queued_resp_cb, NULL);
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
                ESP_LOGI(TAG, "[CMD] mode=%s clk=%s rate=%u loopback=%d tgt=%s(%04X:%04X) tx_ok=%lu retry=%lu fail=%lu rx_ok=%lu crc=%lu dup=%lu heap=%lu min=%lu",
                         s_mode == PROBE_MODE_DAP ? "DAP" : "ISP",
                         dap_gpio_get_fast_mode() ? "HI" : "LO",
                         (unsigned)wl_get_rate_tier(),
                         usb_host_bridge_is_loopback() ? 1 : 0,
                         info.label, info.vid, info.pid,
                         (unsigned long)ws.tx_ok, (unsigned long)ws.tx_retry, (unsigned long)ws.tx_fail,
                         (unsigned long)ws.rx_ok, (unsigned long)ws.rx_crc_err, (unsigned long)ws.rx_drop_dup,
                         (unsigned long)esp_get_free_heap_size(),
                         (unsigned long)esp_get_minimum_free_heap_size());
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
                usb_host_bridge_set_enabled(true);
                ESP_LOGI(TAG, "Switched to mode: USB_ISP");
            } else {
                usb_host_bridge_set_enabled(false);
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
    ESP_LOGI(TAG, "=== ESP32-S3 Wireless Probe Receiver v3.3 (IDF 6.1.1) ===");

    dap_protocol_init();

    const wl_callbacks_t cbs = {
        .on_dap_abort = on_dap_abort,
        .on_sys_mode = on_sys_mode,
        .on_sys_dap_fast_clk = on_sys_dap_fast_clk,
        .on_sys_dap_pkt_size = on_sys_dap_pkt_size,
        .on_sys_target_status = NULL,
        .on_cdc_data = usb_host_bridge_on_downlink_data,
        .get_cdc_credits = usb_host_bridge_get_credits,
        .on_cdc_ctrl = usb_host_bridge_on_ctrl,
    };
    wl_dap_set_abort_poll(dap_protocol_abort_requested);

    ESP_ERROR_CHECK(wl_init(WL_ROLE_RECEIVER, &cbs));
    {
        uint8_t tx_mac[6] = {0};
        char ser[13];
        wl_get_peer_mac(tx_mac);
        snprintf(ser, sizeof(ser), "%02X%02X%02X%02X%02X%02X",
                 tx_mac[0], tx_mac[1], tx_mac[2], tx_mac[3], tx_mac[4], tx_mac[5]);
        dap_protocol_set_info(ser, DAP_PACKET_SIZE);
    }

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
