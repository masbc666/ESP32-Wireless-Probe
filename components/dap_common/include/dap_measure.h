#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DAP_MEASURE_INVALID = 0,
    DAP_MEASURE_INCOMPLETE,
    DAP_MEASURE_COMPLETE,
} dap_measure_state_t;

/**
 * @brief Measure the byte length of a CMSIS-DAP request packet (SWD + JTAG + Execute/Queue).
 *        Used by USB compatibility packet coalescing to assemble full DAP packets from 64B chunks.
 */
dap_measure_state_t dap_measure_request(const uint8_t *request,
                                        uint16_t available,
                                        uint16_t packet_limit,
                                        uint16_t *needed);

#ifdef __cplusplus
}
#endif
