#pragma once

#include <stdint.h>

#include "dap_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

void dap_swd_swj_sequence(uint32_t bit_count, const uint8_t *data);
void dap_swd_sequence(uint8_t info, const uint8_t *swdo, uint8_t *swdi);
uint8_t dap_swd_transfer(uint8_t request, uint32_t *data,
                         const dap_transfer_config_t *config,
                         uint32_t *timestamp);
uint8_t dap_swd_write_abort(uint32_t value, const dap_transfer_config_t *config);

#ifdef __cplusplus
}
#endif
