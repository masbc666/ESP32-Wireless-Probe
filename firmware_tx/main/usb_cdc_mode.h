#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t usb_cdc_mode_start(void);
void usb_cdc_mode_stop(void);
void usb_cdc_mode_on_peer_reconnected(void);
bool usb_cdc_mode_on_uplink_data(const uint8_t *data, uint16_t len, uint8_t *credits_out);
uint8_t usb_cdc_mode_get_credits(void);

#ifdef __cplusplus
}
#endif
