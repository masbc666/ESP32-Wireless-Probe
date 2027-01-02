#include "app_state.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static app_state_snapshot_t s_st;
static void (*s_switch_cb)(probe_mode_t);
static void (*s_clk_sync_cb)(bool);

void app_state_init(probe_mode_t mode, uint16_t pkt_size, bool compat, bool dap_fast_clk, bool lcd_flipped)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    memset(&s_st, 0, sizeof(s_st));
    s_st.mode = mode;
    s_st.dap_packet_size = pkt_size;
    s_st.dap_compat = compat;
    s_st.dap_fast_clk = dap_fast_clk;
    s_st.dap_state = APP_DAP_STATE_READY;
    s_st.rssi = -127;
    s_st.baud_rate = 115200U;
    strncpy(s_st.target.label, "NO TARGET", sizeof(s_st.target.label) - 1U);
    s_st.lcd_flipped = lcd_flipped;
    portEXIT_CRITICAL_SAFE(&s_mux);
}

void app_state_get(app_state_snapshot_t *out)
{
    if (!out) return;
    portENTER_CRITICAL_SAFE(&s_mux);
    *out = s_st;
    portEXIT_CRITICAL_SAFE(&s_mux);
}

void app_state_set_dap_mode(uint16_t pkt_size, bool compat)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    s_st.dap_packet_size = pkt_size;
    s_st.dap_compat = compat;
    portEXIT_CRITICAL_SAFE(&s_mux);
}

void app_state_set_dap_fast_clk(bool fast_clk)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    s_st.dap_fast_clk = fast_clk;
    portEXIT_CRITICAL_SAFE(&s_mux);
}

void app_state_set_clk_sync_cb(void (*cb)(bool fast_clk))
{
    s_clk_sync_cb = cb;
}

void app_state_request_dap_clk_sync(bool fast_clk)
{
    if (s_clk_sync_cb) {
        s_clk_sync_cb(fast_clk);
    }
}

void app_state_set_dap_state(app_dap_state_t st)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    s_st.dap_state = st;
    portEXIT_CRITICAL_SAFE(&s_mux);
}

void app_state_set_link(bool online, int8_t rssi)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    s_st.link_online = online;
    s_st.rssi = rssi;
    portEXIT_CRITICAL_SAFE(&s_mux);
}

void app_state_set_target(const probe_usb_target_info_t *info)
{
    if (!info) return;
    portENTER_CRITICAL_SAFE(&s_mux);
    s_st.target = *info;
    s_st.target.label[sizeof(s_st.target.label) - 1U] = '\0';
    if (s_st.target.label[0] == '\0') {
        strncpy(s_st.target.label, info->connected ? "USB SER" : "NO TARGET", sizeof(s_st.target.label) - 1U);
    }
    portEXIT_CRITICAL_SAFE(&s_mux);
}

void app_state_set_serial_cfg(uint32_t baud_rate, bool dtr, bool rts)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    s_st.baud_rate = baud_rate;
    s_st.dtr = dtr;
    s_st.rts = rts;
    portEXIT_CRITICAL_SAFE(&s_mux);
}

void app_state_add_serial_bytes(uint32_t tx_add, uint32_t rx_add)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    s_st.tx_bytes += tx_add;
    s_st.rx_bytes += rx_add;
    portEXIT_CRITICAL_SAFE(&s_mux);
}

void app_state_set_flipped(bool flipped)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    s_st.lcd_flipped = flipped;
    portEXIT_CRITICAL_SAFE(&s_mux);
}

void app_state_set_switching(bool switching)
{
    portENTER_CRITICAL_SAFE(&s_mux);
    s_st.switching_mode = switching;
    portEXIT_CRITICAL_SAFE(&s_mux);
}

void app_state_set_switch_cb(void (*cb)(probe_mode_t new_mode))
{
    s_switch_cb = cb;
}

void app_state_request_mode_switch(probe_mode_t new_mode)
{
    if (s_switch_cb) {
        s_switch_cb(new_mode);
    }
}
