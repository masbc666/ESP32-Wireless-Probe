#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "probe_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_DAP_STATE_READY = 0,
    APP_DAP_STATE_SETUP,
    APP_DAP_STATE_ACTIVE,
} app_dap_state_t;

typedef struct {
    probe_mode_t mode;
    uint16_t dap_packet_size;
    bool dap_compat;
    bool dap_fast_clk;
    app_dap_state_t dap_state;
    bool link_online;
    int8_t rssi;
    probe_usb_target_info_t target;
    uint32_t baud_rate;
    bool dtr;
    bool rts;
    uint32_t tx_bytes;
    uint32_t rx_bytes;
    bool lcd_flipped;
    bool switching_mode;
} app_state_snapshot_t;

void app_state_init(probe_mode_t mode, uint16_t pkt_size, bool compat, bool dap_fast_clk, bool lcd_flipped);
void app_state_get(app_state_snapshot_t *out);
void app_state_set_dap_mode(uint16_t pkt_size, bool compat);
void app_state_set_dap_fast_clk(bool fast_clk);
void app_state_request_dap_clk_sync(bool fast_clk);
void app_state_set_clk_sync_cb(void (*cb)(bool fast_clk));
void app_state_set_dap_state(app_dap_state_t st);
void app_state_set_link(bool online, int8_t rssi);
void app_state_set_target(const probe_usb_target_info_t *info);
void app_state_set_serial_cfg(uint32_t baud_rate, bool dtr, bool rts);
void app_state_add_serial_bytes(uint32_t tx_add, uint32_t rx_add);
void app_state_set_flipped(bool flipped);
void app_state_set_switching(bool switching);
void app_state_request_mode_switch(probe_mode_t new_mode);
void app_state_set_switch_cb(void (*cb)(probe_mode_t new_mode));

#ifdef __cplusplus
}
#endif
