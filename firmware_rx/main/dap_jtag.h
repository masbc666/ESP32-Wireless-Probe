#pragma once

#include <stdint.h>

#include "dap_defs.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t count;
    uint8_t index;
    uint8_t ir_length[JTAG_DEV_COUNT_MAX];
    uint16_t ir_before[JTAG_DEV_COUNT_MAX];
    uint16_t ir_after[JTAG_DEV_COUNT_MAX];
    uint8_t cur_ir;
} dap_jtag_config_t;

void dap_jtag_reset_config(dap_jtag_config_t *jcfg);
void dap_jtag_configure(dap_jtag_config_t *jcfg, uint8_t count, const uint8_t *ir_lengths);
void dap_jtag_swj_sequence(uint32_t bit_count, const uint8_t *data);
void dap_jtag_sequence(uint8_t info, const uint8_t *tdi, uint8_t *tdo);
uint32_t dap_jtag_idcode(dap_jtag_config_t *jcfg, uint8_t index);
uint8_t dap_jtag_transfer(dap_jtag_config_t *jcfg, uint8_t request, uint32_t *data,
                          const dap_transfer_config_t *tcfg, uint32_t *timestamp);
void dap_jtag_write_abort(dap_jtag_config_t *jcfg, uint32_t value);

#ifdef __cplusplus
}
#endif
