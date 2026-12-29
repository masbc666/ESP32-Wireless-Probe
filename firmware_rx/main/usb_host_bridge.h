#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "probe_types.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t usb_host_bridge_init(void);
void usb_host_bridge_set_enabled(bool enabled);
void usb_host_bridge_set_loopback(bool enabled);
bool usb_host_bridge_is_loopback(void);
void usb_host_bridge_get_target_info(probe_usb_target_info_t *out);

/* Called from wireless_link RX callbacks (must be fast & non-blocking) */
bool usb_host_bridge_on_downlink_data(const uint8_t *data, uint16_t len, uint8_t *credits_out);
uint8_t usb_host_bridge_get_credits(void);
bool usb_host_bridge_on_ctrl(uint8_t cmd, const uint8_t *payload, uint16_t len);

#ifdef __cplusplus
}
#endif
