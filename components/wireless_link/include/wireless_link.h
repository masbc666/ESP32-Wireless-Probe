#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "probe_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WL_MAX_PAYLOAD_LEN 1440U

typedef enum {
    WL_ROLE_TRANSMITTER = 0,
    WL_ROLE_RECEIVER,
} wl_role_t;

/* CDC control commands carried on CH_CDC_CTRL */
#define WL_CDC_CTRL_LINE_CODING 0x01U /* payload: probe_line_coding_t */
#define WL_CDC_CTRL_LINE_STATE  0x02U /* payload: probe_line_state_t */
#define WL_CDC_CTRL_SEND_BREAK  0x03U /* payload: uint16_t duration_ms (LE) */

typedef struct {
    uint32_t tx_ok;
    uint32_t tx_retry;
    uint32_t tx_fail;
    uint32_t rx_ok;
    uint32_t rx_crc_err;
    uint32_t rx_drop_dup;
    uint32_t rx_drop_stale;
    uint32_t rx_drop_peer;
} wl_stats_t;

typedef struct {
    /* Called inside Wi-Fi RX task context — MUST be fast & non-blocking! */
    void (*on_dap_abort)(void);
    void (*on_sys_mode)(probe_mode_t mode);
    void (*on_sys_dap_fast_clk)(bool fast_clk);
    void (*on_sys_dap_pkt_size)(uint16_t pkt_size);
    void (*on_sys_target_status)(const probe_usb_target_info_t *info);
    /* Called inside Wi-Fi RX task context for accepted ordered CDC data chunks.
     * Return true if the full chunk was accepted, false if buffer space was
     * insufficient (triggers WL_ACK_NACK_BUSY without advancing expect_seq).
     * Always write remaining RX credit count to *credits_out. */
    bool (*on_cdc_data)(const uint8_t *data, uint16_t len, uint8_t *credits_out);
    /* Return current RX credit count (called when sending heartbeat/credit ACK). */
    uint8_t (*get_cdc_credits)(void);
    /* Called inside Wi-Fi RX task context for CDC control commands.
     * Return true if accepted/enqueued, false if busy (triggers retry). */
    bool (*on_cdc_ctrl)(uint8_t cmd, const uint8_t *payload, uint16_t len);
} wl_callbacks_t;

/**
 * @brief Initialize Wi-Fi STA + ESP-NOW v2 link with static peer pairing.
 */
esp_err_t wl_init(wl_role_t role, const wl_callbacks_t *cbs);

bool wl_is_peer_online(void);
int8_t wl_get_last_rssi(void);
uint8_t wl_get_rate_tier(void);
void wl_get_stats(wl_stats_t *out);
void wl_get_local_mac(uint8_t mac_out[6]);
void wl_get_peer_mac(uint8_t mac_out[6]);
uint8_t wl_get_peer_boot_id(void);

/* ---- CH_SYS ---- */
esp_err_t wl_sys_ping(probe_mode_t local_mode, const probe_usb_target_info_t *target_info);
esp_err_t wl_sys_set_mode(probe_mode_t mode, uint32_t timeout_ms);
esp_err_t wl_sys_set_dap_fast_clk(bool fast_clk, uint32_t timeout_ms);
void wl_sys_set_local_dap_pkt_size(uint16_t pkt_size);
esp_err_t wl_sys_send_target_status(const probe_usb_target_info_t *info);
esp_err_t wl_sys_send_credit_update(uint8_t credits);

/* ---- CH_DAP ---- */
void wl_dap_set_rx_notify_task(TaskHandle_t task);
esp_err_t wl_dap_send_request(const uint8_t *req, uint16_t req_len,
                              uint8_t gen, uint8_t *seq_out);
esp_err_t wl_dap_enqueue_request(const uint8_t *req, uint16_t req_len,
                                 uint8_t gen, uint8_t *seq_out,
                                 uint32_t timeout_ms);
esp_err_t wl_dap_resend_request(const uint8_t *req, uint16_t req_len,
                                uint8_t seq, uint8_t gen, bool queued);
esp_err_t wl_dap_recv_response(uint8_t *resp, uint16_t *resp_len,
                               uint8_t *seq_out, uint8_t *gen_out,
                               TickType_t timeout);
esp_err_t wl_dap_exchange(const uint8_t *req, uint16_t req_len,
                          uint8_t *resp, uint16_t *resp_len,
                          uint8_t gen, uint32_t timeout_ms);
esp_err_t wl_dap_send_abort(uint8_t gen);
esp_err_t wl_dap_recv_request(uint8_t *req, uint16_t *req_len,
                              uint8_t *seq, uint8_t *gen,
                              bool *queued_out, TickType_t timeout);
esp_err_t wl_dap_send_response(const uint8_t *resp, uint16_t resp_len,
                               uint8_t seq, uint8_t gen);
void wl_dap_set_abort_poll(bool (*fn)(void));

/* ---- CH_CDC_DATA / CH_CDC_CTRL ---- */
esp_err_t wl_cdc_send_data(const uint8_t *data, uint16_t len, uint32_t timeout_ms);
esp_err_t wl_cdc_flush(uint32_t timeout_ms);
esp_err_t wl_cdc_send_ctrl(uint8_t cmd, const void *payload, uint16_t len, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
