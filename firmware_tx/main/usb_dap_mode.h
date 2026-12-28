#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t usb_dap_mode_start(uint16_t packet_size, bool compat);
void usb_dap_mode_stop(void);
bool usb_dap_mode_cycle_packet_size(uint16_t *new_size, bool *new_compat);
bool usb_dap_mode_set_packet_size(uint16_t packet_size, bool compat);
bool usb_dap_mode_are_controls_locked(void);
bool usb_dap_mode_is_size_locked(void);

#ifdef __cplusplus
}
#endif
