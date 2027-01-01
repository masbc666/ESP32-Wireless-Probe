#include "dap_measure.h"

#include "dap_defs.h"

static dap_measure_state_t measure_fixed(uint16_t fixed_len, uint16_t available,
                                         uint16_t packet_limit, uint16_t *needed)
{
    if (fixed_len > packet_limit) {
        *needed = packet_limit;
        return DAP_MEASURE_INVALID;
    }
    *needed = fixed_len;
    return (available >= fixed_len) ? DAP_MEASURE_COMPLETE : DAP_MEASURE_INCOMPLETE;
}

static dap_measure_state_t measure_length(uint32_t length, uint16_t available,
                                          uint16_t packet_limit, uint16_t *needed)
{
    if (length > packet_limit) {
        *needed = packet_limit;
        return DAP_MEASURE_INVALID;
    }
    *needed = (uint16_t)length;
    return (available >= length) ? DAP_MEASURE_COMPLETE : DAP_MEASURE_INCOMPLETE;
}

static dap_measure_state_t measure_transfer(const uint8_t *req, uint16_t available,
                                            uint16_t packet_limit, uint16_t *needed)
{
    if (available < 3U) {
        *needed = 3U;
        return DAP_MEASURE_INCOMPLETE;
    }

    uint32_t length = 3U;
    uint8_t count = req[2];
    while (count-- != 0U) {
        if (length >= packet_limit) {
            *needed = packet_limit;
            return DAP_MEASURE_INVALID;
        }
        if (available <= length) {
            *needed = (uint16_t)(length + 1U);
            return DAP_MEASURE_INCOMPLETE;
        }
        const uint8_t val = req[length++];
        if (((val & DAP_TRANSFER_RnW) == 0U) ||
            ((val & (DAP_TRANSFER_RnW | DAP_TRANSFER_MATCH_VALUE)) ==
             (DAP_TRANSFER_RnW | DAP_TRANSFER_MATCH_VALUE))) {
            length += 4U;
        }
        if (length > packet_limit) {
            *needed = packet_limit;
            return DAP_MEASURE_INVALID;
        }
    }

    return measure_length(length, available, packet_limit, needed);
}

static dap_measure_state_t measure_transfer_block(const uint8_t *req, uint16_t available,
                                                  uint16_t packet_limit, uint16_t *needed)
{
    if (available < 5U) {
        *needed = 5U;
        return DAP_MEASURE_INCOMPLETE;
    }
    const uint16_t count = (uint16_t)req[2] | ((uint16_t)req[3] << 8);
    const uint8_t val = req[4];
    uint32_t length = 5U;
    if ((val & DAP_TRANSFER_RnW) == 0U) {
        length += (uint32_t)count * 4U;
    }
    return measure_length(length, available, packet_limit, needed);
}

static dap_measure_state_t measure_swj_sequence(const uint8_t *req, uint16_t available,
                                                uint16_t packet_limit, uint16_t *needed)
{
    if (available < 2U) {
        *needed = 2U;
        return DAP_MEASURE_INCOMPLETE;
    }
    uint32_t bit_count = req[1];
    if (bit_count == 0U) {
        bit_count = 256U;
    }
    return measure_length(2U + ((bit_count + 7U) / 8U), available, packet_limit, needed);
}

static dap_measure_state_t measure_swd_sequence(const uint8_t *req, uint16_t available,
                                                uint16_t packet_limit, uint16_t *needed)
{
    if (available < 2U) {
        *needed = 2U;
        return DAP_MEASURE_INCOMPLETE;
    }

    uint32_t length = 2U;
    uint8_t count = req[1];
    while (count-- != 0U) {
        if (length >= packet_limit) {
            *needed = packet_limit;
            return DAP_MEASURE_INVALID;
        }
        if (available <= length) {
            *needed = (uint16_t)(length + 1U);
            return DAP_MEASURE_INCOMPLETE;
        }
        const uint8_t info = req[length++];
        if ((info & SWD_SEQUENCE_DIN) == 0U) {
            uint32_t bits = info & SWD_SEQUENCE_CLK;
            if (bits == 0U) {
                bits = 64U;
            }
            length += (bits + 7U) / 8U;
        }
        if (length > packet_limit) {
            *needed = packet_limit;
            return DAP_MEASURE_INVALID;
        }
    }

    return measure_length(length, available, packet_limit, needed);
}

static dap_measure_state_t measure_jtag_sequence(const uint8_t *req, uint16_t available,
                                                 uint16_t packet_limit, uint16_t *needed)
{
    if (available < 2U) {
        *needed = 2U;
        return DAP_MEASURE_INCOMPLETE;
    }

    uint32_t length = 2U;
    uint8_t count = req[1];
    while (count-- != 0U) {
        if (length >= packet_limit) {
            *needed = packet_limit;
            return DAP_MEASURE_INVALID;
        }
        if (available <= length) {
            *needed = (uint16_t)(length + 1U);
            return DAP_MEASURE_INCOMPLETE;
        }
        const uint8_t info = req[length++];
        uint32_t bits = info & JTAG_SEQUENCE_TCK;
        if (bits == 0U) {
            bits = 64U;
        }
        length += (bits + 7U) / 8U;
        if (length > packet_limit) {
            *needed = packet_limit;
            return DAP_MEASURE_INVALID;
        }
    }

    return measure_length(length, available, packet_limit, needed);
}

static dap_measure_state_t measure_jtag_configure(const uint8_t *req, uint16_t available,
                                                  uint16_t packet_limit, uint16_t *needed)
{
    if (available < 2U) {
        *needed = 2U;
        return DAP_MEASURE_INCOMPLETE;
    }
    return measure_length(2U + (uint32_t)req[1], available, packet_limit, needed);
}

static dap_measure_state_t dap_measure_one(const uint8_t *request,
                                        uint16_t available,
                                        uint16_t packet_limit,
                                        uint16_t *needed);

static dap_measure_state_t measure_execute_commands(const uint8_t *req, uint16_t available,
                                                    uint16_t packet_limit, uint16_t *needed)
{
    if (available < 2U) {
        *needed = 2U;
        return DAP_MEASURE_INCOMPLETE;
    }

    uint32_t length = 2U;
    uint8_t count = req[1];
    while (count-- != 0U) {
        if (length >= packet_limit) {
            *needed = packet_limit;
            return DAP_MEASURE_INVALID;
        }
        if (available <= length) {
            *needed = (uint16_t)(length + 1U);
            return DAP_MEASURE_INCOMPLETE;
        }
        uint16_t sub_needed = 0;
        const uint16_t sub_limit = (uint16_t)(packet_limit - length);
        const dap_measure_state_t st =
            dap_measure_one(&req[length], (uint16_t)(available - length), sub_limit, &sub_needed);
        const uint32_t total = length + sub_needed;
        if (total > packet_limit) {
            *needed = packet_limit;
            return DAP_MEASURE_INVALID;
        }
        *needed = (uint16_t)total;
        if (st != DAP_MEASURE_COMPLETE) {
            return st;
        }
        length = total;
    }

    return measure_length(length, available, packet_limit, needed);
}

static dap_measure_state_t dap_measure_one(const uint8_t *request,
                                        uint16_t available,
                                        uint16_t packet_limit,
                                        uint16_t *needed)
{
    if (!request || !needed || packet_limit == 0U) {
        return DAP_MEASURE_INVALID;
    }
    if (available == 0U) {
        *needed = 1U;
        return DAP_MEASURE_INCOMPLETE;
    }

    switch (request[0]) {
    case ID_DAP_Info:
    case ID_DAP_Connect:
    case ID_DAP_SWD_Configure:
    case ID_DAP_JTAG_IDCODE:
        return measure_fixed(2U, available, packet_limit, needed);
    case ID_DAP_HostStatus:
    case ID_DAP_Delay:
        return measure_fixed(3U, available, packet_limit, needed);
    case ID_DAP_Disconnect:
    case ID_DAP_ResetTarget:
    case ID_DAP_TransferAbort:
        return measure_fixed(1U, available, packet_limit, needed);
    case ID_DAP_TransferConfigure:
    case ID_DAP_WriteABORT:
        return measure_fixed(6U, available, packet_limit, needed);
    case ID_DAP_Transfer:
        return measure_transfer(request, available, packet_limit, needed);
    case ID_DAP_TransferBlock:
        return measure_transfer_block(request, available, packet_limit, needed);
    case ID_DAP_SWJ_Pins:
        return measure_fixed(7U, available, packet_limit, needed);
    case ID_DAP_SWJ_Clock:
        return measure_fixed(5U, available, packet_limit, needed);
    case ID_DAP_SWJ_Sequence:
        return measure_swj_sequence(request, available, packet_limit, needed);
    case ID_DAP_SWD_Sequence:
        return measure_swd_sequence(request, available, packet_limit, needed);
    case ID_DAP_JTAG_Sequence:
        return measure_jtag_sequence(request, available, packet_limit, needed);
    case ID_DAP_JTAG_Configure:
        return measure_jtag_configure(request, available, packet_limit, needed);
    case ID_DAP_ExecuteCommands:
    case ID_DAP_QueueCommands:
        /* Nested compound commands are invalid */
        *needed = packet_limit;
        return DAP_MEASURE_INVALID;
    default:
        return measure_fixed(1U, available, packet_limit, needed);
    }
}

dap_measure_state_t dap_measure_request(const uint8_t *request,
                                        uint16_t available,
                                        uint16_t packet_limit,
                                        uint16_t *needed)
{
    if (!request || !needed || packet_limit == 0U) {
        return DAP_MEASURE_INVALID;
    }
    if (available == 0U) {
        *needed = 1U;
        return DAP_MEASURE_INCOMPLETE;
    }
    if (request[0] == ID_DAP_ExecuteCommands || request[0] == ID_DAP_QueueCommands) {
        return measure_execute_commands(request, available, packet_limit, needed);
    }
    return dap_measure_one(request, available, packet_limit, needed);
}
