#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*dap_queue_resp_cb_t)(const uint8_t *resp, uint16_t resp_len,
                                    uint8_t seq, uint8_t gen, void *ctx);

void dap_protocol_init(void);
void dap_protocol_set_info(const char *serial_str, uint16_t packet_size);
void dap_protocol_disable_port(void);
void dap_protocol_abort_transfer(void);
void dap_protocol_clear_abort(void);
bool dap_protocol_abort_requested(void);
uint16_t dap_protocol_execute(const uint8_t *request, uint16_t request_len, uint8_t *response);
bool dap_protocol_queue_push(const uint8_t *req, uint16_t req_len, uint8_t seq, uint8_t gen);
void dap_protocol_queue_flush(dap_queue_resp_cb_t cb, void *ctx);
void dap_protocol_queue_clear(void);
uint8_t dap_protocol_queue_count(void);

#ifdef __cplusplus
}
#endif
