#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void dap_protocol_init(void);
void dap_protocol_disable_port(void);
void dap_protocol_abort_transfer(void);
void dap_protocol_clear_abort(void);
bool dap_protocol_abort_requested(void);
uint16_t dap_protocol_execute(const uint8_t *request, uint16_t request_len, uint8_t *response);

#ifdef __cplusplus
}
#endif
