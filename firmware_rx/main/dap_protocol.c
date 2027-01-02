#include "dap_protocol.h"

#include <string.h>

#include "dap_defs.h"
#include "dap_gpio.h"
#include "dap_jtag.h"
#include "dap_swd.h"
#include "esp_rom_sys.h"

#define DAP_QUEUE_MAX_SLOTS 7U

typedef struct {
    uint16_t len;
    uint8_t seq;
    uint8_t gen;
    uint8_t data[DAP_PACKET_SIZE];
} dap_queued_cmd_t;

static uint8_t s_active_port;
static dap_transfer_config_t s_tcfg;
static dap_jtag_config_t s_jcfg;
static volatile bool s_transfer_abort;
static dap_queued_cmd_t s_q_items[DAP_QUEUE_MAX_SLOTS];
static uint8_t s_q_count;
static char s_serial_str[13] = "000000000000";
static uint16_t s_packet_size = DAP_PACKET_SIZE;

void dap_protocol_set_info(const char *serial_str, uint16_t packet_size)
{
    if (serial_str && serial_str[0] != '\0') {
        strncpy(s_serial_str, serial_str, sizeof(s_serial_str) - 1U);
        s_serial_str[sizeof(s_serial_str) - 1U] = '\0';
    }
    if (packet_size == 64U || packet_size == 256U || packet_size == 1024U) {
        s_packet_size = packet_size;
    }
}

static inline uint32_t read_u32(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static inline void write_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static bool append_u32(uint8_t *resp, uint16_t *out, uint16_t resp_cap, uint32_t v)
{
    if ((*out + 4U) > resp_cap) {
        return false;
    }
    write_u32(&resp[*out], v);
    *out = (uint16_t)(*out + 4U);
    return true;
}

static uint16_t make_info_str(const char *s, uint8_t *resp, uint16_t resp_cap)
{
    const size_t len = strlen(s) + 1U;
    if ((2U + len) > resp_cap) {
        return 0U;
    }
    resp[0] = ID_DAP_Info;
    resp[1] = (uint8_t)len;
    memcpy(&resp[2], s, len);
    return (uint16_t)(2U + len);
}

static uint8_t transfer_once(uint8_t req_val, uint32_t *data, uint32_t *timestamp)
{
    if (s_active_port == DAP_PORT_SWD) {
        return dap_swd_transfer(req_val, data, &s_tcfg, timestamp);
    }
    if (s_active_port == DAP_PORT_JTAG) {
        return dap_jtag_transfer(&s_jcfg, req_val, data, &s_tcfg, timestamp);
    }
    return DAP_TRANSFER_ERROR;
}

static uint8_t transfer_retry(uint8_t req_val, uint32_t *data, uint32_t *timestamp)
{
    uint16_t retry = s_tcfg.retry_count;
    uint8_t ack;
    do {
        ack = transfer_once(req_val, data, timestamp);
    } while ((ack == DAP_TRANSFER_WAIT) && (retry-- != 0U) && !s_transfer_abort);
    return ack;
}

/* ARM SWD pipelines only AP reads; ARM JTAG-DP pipelines BOTH DPACC and APACC reads. */
static inline bool is_pipelined_read(uint8_t req_val)
{
    return (req_val & DAP_TRANSFER_APnDP) || (s_active_port == DAP_PORT_JTAG);
}

static uint8_t read_register(uint8_t req_val, uint32_t *data, uint32_t *timestamp)
{
    uint8_t ack = transfer_retry(req_val, data, timestamp);
    if ((ack == DAP_TRANSFER_OK) && is_pipelined_read(req_val)) {
        ack = transfer_retry((uint8_t)(DP_RDBUFF | DAP_TRANSFER_RnW), data, timestamp);
    }
    return ack;
}

static uint16_t cmd_info(const uint8_t *req, uint16_t req_len, uint8_t *resp, uint16_t resp_cap, uint16_t *consumed)
{
    if (resp_cap < 2U) {
        *consumed = 0U;
        return 0U;
    }
    if (req_len < 2U) {
        *consumed = req_len;
        resp[0] = ID_DAP_Info;
        resp[1] = 0U;
        return 2U;
    }
    *consumed = 2U;
    switch (req[1]) {
    case DAP_ID_VENDOR:
        return make_info_str(DAP_VENDOR_NAME, resp, resp_cap);
    case DAP_ID_PRODUCT:
        return make_info_str(DAP_PRODUCT_NAME, resp, resp_cap);
    case DAP_ID_SER_NUM:
        return make_info_str(s_serial_str, resp, resp_cap);
    case DAP_ID_DAP_FW_VER:
        return make_info_str(DAP_FW_VERSION, resp, resp_cap);
    case DAP_ID_CAPABILITIES:
        if (resp_cap < 3U) {
            return 0U;
        }
        resp[0] = ID_DAP_Info;
        resp[1] = 1U;
        resp[2] = DAP_CAP_SWD | DAP_CAP_JTAG | DAP_CAP_ATOMIC_COMMANDS;
        return 3U;
    case DAP_ID_TIMESTAMP_CLOCK:
        if (resp_cap < 6U) {
            return 0U;
        }
        resp[0] = ID_DAP_Info;
        resp[1] = 4U;
        write_u32(&resp[2], DAP_TIMESTAMP_CLOCK_HZ);
        return 6U;
    case DAP_ID_PACKET_COUNT:
        if (resp_cap < 3U) {
            return 0U;
        }
        resp[0] = ID_DAP_Info;
        resp[1] = 1U;
        resp[2] = DAP_PACKET_QUEUE_COUNT;
        return 3U;
    case DAP_ID_PACKET_SIZE:
        if (resp_cap < 4U) {
            return 0U;
        }
        resp[0] = ID_DAP_Info;
        resp[1] = 2U;
        resp[2] = (uint8_t)(s_packet_size & 0xFFU);
        resp[3] = (uint8_t)((s_packet_size >> 8) & 0xFFU);
        return 4U;
    default:
        resp[0] = ID_DAP_Info;
        resp[1] = 0U;
        return 2U;
    }
}

static uint16_t cmd_connect(const uint8_t *req, uint16_t req_len, uint8_t *resp, uint16_t resp_cap, uint16_t *consumed)
{
    if (resp_cap < 2U) {
        *consumed = 0U;
        return 0U;
    }
    if (req_len < 2U) {
        *consumed = req_len;
        resp[0] = ID_DAP_Connect;
        resp[1] = DAP_PORT_DISABLED;
        return 2U;
    }
    uint8_t port = req[1];
    if (port == DAP_PORT_AUTODETECT) {
        port = DAP_PORT_SWD;
    }
    resp[0] = ID_DAP_Connect;
    if (port == DAP_PORT_SWD) {
        s_transfer_abort = false;
        s_active_port = DAP_PORT_SWD;
        dap_gpio_setup_swd();
        resp[1] = DAP_PORT_SWD;
    } else if (port == DAP_PORT_JTAG) {
        s_transfer_abort = false;
        s_active_port = DAP_PORT_JTAG;
        s_jcfg.cur_ir = 0xFFU;
        dap_gpio_setup_jtag();
        resp[1] = DAP_PORT_JTAG;
    } else {
        s_transfer_abort = false;
        s_active_port = DAP_PORT_DISABLED;
        dap_gpio_disable_all();
        resp[1] = DAP_PORT_DISABLED;
    }
    *consumed = 2U;
    return 2U;
}

static uint16_t cmd_swj_pins(const uint8_t *req, uint16_t req_len, uint8_t *resp, uint16_t resp_cap, uint16_t *consumed)
{
    if (resp_cap < 2U) {
        *consumed = 0U;
        return 0U;
    }
    if (req_len < 7U) {
        *consumed = req_len;
        resp[0] = ID_DAP_SWJ_Pins;
        resp[1] = dap_gpio_read_swj_pins(s_active_port);
        return 2U;
    }
    const uint8_t value = req[1];
    const uint8_t select = req[2];
    uint32_t wait_us = read_u32(&req[3]);
    if (wait_us > 3000000U) {
        wait_us = 3000000U;
    }
    dap_gpio_write_swj_pins(s_active_port, value, select);
    if (wait_us > 0U) {
        /* Poll until pins match or timeout expires */
        uint32_t waited = 0;
        while (waited < wait_us && !s_transfer_abort) {
            if ((dap_gpio_read_swj_pins(s_active_port) & select) == (value & select)) {
                break;
            }
            const uint32_t step = ((wait_us - waited) > 100U) ? 100U : (wait_us - waited);
            esp_rom_delay_us(step);
            waited += step;
        }
    }
    resp[0] = ID_DAP_SWJ_Pins;
    resp[1] = dap_gpio_read_swj_pins(s_active_port);
    *consumed = 7U;
    return 2U;
}

static uint16_t cmd_swj_sequence(const uint8_t *req, uint16_t req_len, uint8_t *resp, uint16_t resp_cap, uint16_t *consumed)
{
    if (resp_cap < 2U) {
        *consumed = 0U;
        return 0U;
    }
    if (req_len < 2U) {
        *consumed = req_len;
        resp[0] = ID_DAP_SWJ_Sequence;
        resp[1] = DAP_ERROR;
        return 2U;
    }
    uint32_t bits = req[1];
    if (bits == 0U) {
        bits = 256U;
    }
    const uint16_t bytes = (uint16_t)((bits + 7U) / 8U);
    if ((uint32_t)(2U + bytes) > req_len) {
        *consumed = req_len;
        resp[0] = ID_DAP_SWJ_Sequence;
        resp[1] = DAP_ERROR;
        return 2U;
    }
    if (s_active_port == DAP_PORT_JTAG) {
        dap_jtag_swj_sequence(bits, &req[2]);
    } else {
        dap_swd_swj_sequence(bits, &req[2]);
    }
    resp[0] = ID_DAP_SWJ_Sequence;
    resp[1] = DAP_OK;
    *consumed = (uint16_t)(2U + bytes);
    return 2U;
}

static uint16_t cmd_swd_sequence(const uint8_t *req, uint16_t req_len, uint8_t *resp, uint16_t resp_cap, uint16_t *consumed)
{
    if (resp_cap < 2U) {
        *consumed = 0U;
        return 0U;
    }
    if (req_len < 2U) {
        *consumed = req_len;
        resp[0] = ID_DAP_SWD_Sequence;
        resp[1] = DAP_ERROR;
        return 2U;
    }
    uint16_t total_in = 2U;
    for (uint8_t i = 0U; i < req[1] && total_in < req_len; i++) {
        const uint8_t info = req[total_in++];
        uint32_t bits = info & SWD_SEQUENCE_CLK;
        if (bits == 0U) {
            bits = 64U;
        }
        const uint16_t bytes = (uint16_t)((bits + 7U) / 8U);
        if ((info & SWD_SEQUENCE_DIN) == 0U) {
            if ((uint32_t)(total_in + bytes) > req_len) {
                total_in = req_len;
                break;
            }
            total_in = (uint16_t)(total_in + bytes);
        }
    }

    uint16_t in = 2U;
    uint16_t out = 2U;
    uint8_t count = req[1];
    resp[0] = ID_DAP_SWD_Sequence;
    resp[1] = (s_active_port == DAP_PORT_SWD) ? DAP_OK : DAP_ERROR;
    if (s_active_port != DAP_PORT_SWD) {
        *consumed = total_in;
        return 2U;
    }

    while ((count-- != 0U) && in < req_len && out < resp_cap) {
        const uint8_t info = req[in++];
        uint32_t bits = info & SWD_SEQUENCE_CLK;
        if (bits == 0U) {
            bits = 64U;
        }
        const uint16_t bytes = (uint16_t)((bits + 7U) / 8U);
        if (info & SWD_SEQUENCE_DIN) {
            if ((uint32_t)(out + bytes) > resp_cap) {
                break;
            }
            dap_swd_sequence(info, NULL, &resp[out]);
            out = (uint16_t)(out + bytes);
        } else {
            if ((uint32_t)(in + bytes) > req_len) {
                break;
            }
            dap_swd_sequence(info, &req[in], NULL);
            in = (uint16_t)(in + bytes);
        }
    }
    dap_swdio_out_en();
    dap_swdio_set();
    *consumed = total_in;
    return out;
}

static uint16_t cmd_jtag_sequence(const uint8_t *req, uint16_t req_len, uint8_t *resp, uint16_t resp_cap, uint16_t *consumed)
{
    if (resp_cap < 2U) {
        *consumed = 0U;
        return 0U;
    }
    if (req_len < 2U) {
        *consumed = req_len;
        resp[0] = ID_DAP_JTAG_Sequence;
        resp[1] = DAP_ERROR;
        return 2U;
    }
    uint16_t total_in = 2U;
    for (uint8_t i = 0U; i < req[1] && total_in < req_len; i++) {
        const uint8_t info = req[total_in++];
        uint32_t bits = info & JTAG_SEQUENCE_TCK;
        if (bits == 0U) {
            bits = 64U;
        }
        const uint16_t bytes = (uint16_t)((bits + 7U) / 8U);
        if ((uint32_t)(total_in + bytes) > req_len) {
            total_in = req_len;
            break;
        }
        total_in = (uint16_t)(total_in + bytes);
    }

    uint16_t in = 2U;
    uint16_t out = 2U;
    uint8_t count = req[1];
    resp[0] = ID_DAP_JTAG_Sequence;
    resp[1] = (s_active_port == DAP_PORT_JTAG) ? DAP_OK : DAP_ERROR;
    if (s_active_port != DAP_PORT_JTAG) {
        *consumed = total_in;
        return 2U;
    }
    s_jcfg.cur_ir = 0xFFU; /* Raw sequence may change IR */

    while ((count-- != 0U) && in < req_len && out < resp_cap) {
        const uint8_t info = req[in++];
        uint32_t bits = info & JTAG_SEQUENCE_TCK;
        if (bits == 0U) {
            bits = 64U;
        }
        const uint16_t bytes = (uint16_t)((bits + 7U) / 8U);
        if ((uint32_t)(in + bytes) > req_len) {
            break;
        }
        if (info & JTAG_SEQUENCE_TDO) {
            if ((uint32_t)(out + bytes) > resp_cap) {
                break;
            }
            dap_jtag_sequence(info, &req[in], &resp[out]);
            out = (uint16_t)(out + bytes);
        } else {
            dap_jtag_sequence(info, &req[in], NULL);
        }
        in = (uint16_t)(in + bytes);
    }
    *consumed = total_in;
    return out;
}

static uint16_t cmd_jtag_configure(const uint8_t *req, uint16_t req_len, uint8_t *resp, uint16_t resp_cap, uint16_t *consumed)
{
    if (resp_cap < 2U) {
        *consumed = 0U;
        return 0U;
    }
    if (req_len < 2U) {
        *consumed = req_len;
        resp[0] = ID_DAP_JTAG_Configure;
        resp[1] = DAP_ERROR;
        return 2U;
    }
    const uint8_t count = req[1];
    if (count > JTAG_DEV_COUNT_MAX || (uint32_t)(2U + count) > req_len) {
        *consumed = req_len;
        resp[0] = ID_DAP_JTAG_Configure;
        resp[1] = DAP_ERROR;
        return 2U;
    }
    dap_jtag_configure(&s_jcfg, count, &req[2]);
    resp[0] = ID_DAP_JTAG_Configure;
    resp[1] = DAP_OK;
    *consumed = (uint16_t)(2U + count);
    return 2U;
}

static uint16_t cmd_jtag_idcode(const uint8_t *req, uint16_t req_len, uint8_t *resp, uint16_t resp_cap, uint16_t *consumed)
{
    if (resp_cap < 2U) {
        *consumed = 0U;
        return 0U;
    }
    if (req_len < 2U || s_active_port != DAP_PORT_JTAG) {
        *consumed = (req_len < 2U) ? req_len : 2U;
        resp[0] = ID_DAP_JTAG_IDCODE;
        resp[1] = DAP_ERROR;
        return 2U;
    }
    if (resp_cap < 6U) {
        *consumed = 0U;
        return 0U;
    }
    const uint32_t id = dap_jtag_idcode(&s_jcfg, req[1]);
    resp[0] = ID_DAP_JTAG_IDCODE;
    resp[1] = DAP_OK;
    write_u32(&resp[2], id);
    *consumed = 2U;
    return 6U;
}

static uint16_t cmd_transfer(const uint8_t *req, uint16_t req_len, uint8_t *resp, uint16_t resp_cap, uint16_t *consumed)
{
    if (resp_cap < 3U) {
        *consumed = 0U;
        return 0U;
    }
    if (req_len < 3U) {
        *consumed = req_len;
        resp[0] = ID_DAP_Transfer;
        resp[1] = 0U;
        resp[2] = DAP_TRANSFER_ERROR;
        return 3U;
    }
    if (s_active_port == DAP_PORT_JTAG) {
        s_jcfg.index = req[1];
    }

    uint16_t in = 3U;
    uint16_t out = 3U;
    uint8_t req_cnt = req[2];
    uint8_t resp_cnt = 0;
    uint8_t resp_val = 0;

    /* Precompute full command input length so early abort/error never misaligns ExecuteCommands */
    uint16_t total_in = 3U;
    {
        uint8_t scan_cnt = req_cnt;
        while ((scan_cnt-- != 0U) && total_in < req_len) {
            const uint8_t srv = req[total_in++];
            if (((srv & DAP_TRANSFER_RnW) == 0U) || ((srv & DAP_TRANSFER_MATCH_VALUE) != 0U)) {
                if ((uint32_t)(total_in + 4U) > req_len) {
                    total_in = req_len;
                    break;
                }
                total_in = (uint16_t)(total_in + 4U);
            }
        }
    }

    resp[0] = ID_DAP_Transfer;
    if (s_active_port == DAP_PORT_DISABLED) {
        resp[1] = 0U;
        resp[2] = 0U;
        *consumed = total_in;
        return 3U;
    }

    while ((req_cnt-- != 0U) && !s_transfer_abort && in < req_len && out < resp_cap) {
        const uint8_t rv = req[in++];
        uint32_t data = 0;
        uint32_t ts = 0;
        uint8_t ack = DAP_TRANSFER_OK;

        if (rv & DAP_TRANSFER_RnW) {
            if (rv & DAP_TRANSFER_MATCH_VALUE) {
                if ((uint32_t)(in + 4U) > req_len) {
                    resp_val = DAP_TRANSFER_ERROR;
                    break;
                }
                const uint32_t match_val = read_u32(&req[in]);
                in = (uint16_t)(in + 4U);
                uint16_t mr = s_tcfg.match_retry;
                do {
                    ack = read_register(rv, &data, &ts);
                } while ((ack == DAP_TRANSFER_OK) &&
                         ((data & s_tcfg.match_mask) != match_val) &&
                         (mr-- != 0U) && !s_transfer_abort);
                if ((ack == DAP_TRANSFER_OK) && ((data & s_tcfg.match_mask) != match_val)) {
                    ack |= DAP_TRANSFER_MISMATCH;
                }
            } else if (is_pipelined_read(rv) && !(rv & DAP_TRANSFER_TIMESTAMP) &&
                       req_cnt > 0U && in < req_len && (out + 8U) <= resp_cap &&
                       ((req[in] & DAP_TRANSFER_RnW) != 0U) &&
                       is_pipelined_read(req[in]) &&
                       !(req[in] & (DAP_TRANSFER_MATCH_VALUE | DAP_TRANSFER_TIMESTAMP))) {
                /* Pipelined consecutive reads: N reads followed by trailing DP_RDBUFF (require out + 8B free) */
                ack = transfer_retry(rv, &data, &ts);
                if (ack != DAP_TRANSFER_OK) {
                    resp_val = ack;
                    break;
                }
                while (req_cnt > 0U && !s_transfer_abort && in < req_len && (out + 8U) <= resp_cap) {
                    const uint8_t cur_rv = req[in];
                    if (((cur_rv & DAP_TRANSFER_RnW) == 0U) ||
                        !is_pipelined_read(cur_rv) ||
                        (cur_rv & (DAP_TRANSFER_MATCH_VALUE | DAP_TRANSFER_TIMESTAMP))) {
                        break;
                    }
                    in++;
                    req_cnt--;
                    ack = transfer_retry(cur_rv, &data, &ts);
                    if (ack != DAP_TRANSFER_OK) {
                        resp_val = ack;
                        break;
                    }
                    if (!append_u32(resp, &out, resp_cap, data)) {
                        resp_val = DAP_TRANSFER_ERROR;
                        ack = DAP_TRANSFER_ERROR;
                        break;
                    }
                    resp_cnt++;
                }
                if (ack == DAP_TRANSFER_OK && !s_transfer_abort) {
                    ack = transfer_retry((uint8_t)(DP_RDBUFF | DAP_TRANSFER_RnW), &data, &ts);
                    resp_val = ack;
                    if (ack == DAP_TRANSFER_OK) {
                        if (append_u32(resp, &out, resp_cap, data)) {
                            resp_cnt++;
                        } else {
                            resp_val = DAP_TRANSFER_ERROR;
                            ack = DAP_TRANSFER_ERROR;
                        }
                    }
                }
                if (ack != DAP_TRANSFER_OK) {
                    break;
                }
                continue;
            } else {
                ack = read_register(rv, &data, &ts);
                if (ack == DAP_TRANSFER_OK && !append_u32(resp, &out, resp_cap, data)) {
                    ack = DAP_TRANSFER_ERROR;
                }
            }
        } else {
            if ((uint32_t)(in + 4U) > req_len) {
                resp_val = DAP_TRANSFER_ERROR;
                break;
            }
            data = read_u32(&req[in]);
            in = (uint16_t)(in + 4U);
            if (rv & DAP_TRANSFER_MATCH_MASK) {
                s_tcfg.match_mask = data;
                ack = DAP_TRANSFER_OK;
            } else {
                ack = transfer_retry(rv, &data, &ts);
            }
        }

        if ((ack == DAP_TRANSFER_OK) && (rv & DAP_TRANSFER_TIMESTAMP)) {
            if (!append_u32(resp, &out, resp_cap, ts)) {
                ack = DAP_TRANSFER_ERROR;
            }
        }
        resp_val = ack;
        if (ack != DAP_TRANSFER_OK) {
            break;
        }
        resp_cnt++;
    }

    resp[1] = resp_cnt;
    resp[2] = resp_val;
    *consumed = total_in;
    return out;
}

static uint16_t cmd_transfer_block(const uint8_t *req, uint16_t req_len, uint8_t *resp, uint16_t resp_cap, uint16_t *consumed)
{
    if (resp_cap < 4U) {
        *consumed = 0U;
        return 0U;
    }
    if (req_len < 5U) {
        *consumed = req_len;
        resp[0] = ID_DAP_TransferBlock;
        resp[1] = 0U;
        resp[2] = 0U;
        resp[3] = DAP_TRANSFER_ERROR;
        return 4U;
    }
    if (s_active_port == DAP_PORT_JTAG) {
        s_jcfg.index = req[1];
    }

    uint16_t req_cnt = (uint16_t)req[2] | ((uint16_t)req[3] << 8);
    const uint8_t rv = req[4];
    uint16_t in = 5U;
    uint16_t out = 4U;
    uint16_t resp_cnt = 0;
    uint8_t resp_val = 0;

    uint16_t total_in = 5U;
    if ((rv & DAP_TRANSFER_RnW) == 0U) {
        const uint32_t wbytes = (uint32_t)req_cnt * 4U;
        total_in = ((uint32_t)(5U + wbytes) > req_len) ? req_len : (uint16_t)(5U + wbytes);
    }

    resp[0] = ID_DAP_TransferBlock;
    if (s_active_port == DAP_PORT_DISABLED) {
        resp[1] = 0U;
        resp[2] = 0U;
        resp[3] = 0U;
        *consumed = total_in;
        return 4U;
    }

    if ((rv & DAP_TRANSFER_RnW) && is_pipelined_read(rv)) {
        /* Pipelined block read (AP on SWD, DP/AP on JTAG-DP): post read #0
         * (discards stale RDBUFF), then issue N-1 reads yielding words 0..N-2,
         * followed by one DP_RDBUFF for word N-1. */
        const uint16_t max_words = (resp_cap > out) ? (uint16_t)((resp_cap - out) / 4U) : 0U;
        const uint16_t count = (req_cnt < max_words) ? req_cnt : max_words;
        if (count > 0U && !s_transfer_abort) {
            uint32_t data = 0;
            uint32_t ts = 0;
            resp_val = transfer_retry(rv, &data, &ts);
            if (resp_val == DAP_TRANSFER_OK) {
                for (uint16_t i = 1U; i < count && !s_transfer_abort; i++) {
                    resp_val = transfer_retry(rv, &data, &ts);
                    if (resp_val != DAP_TRANSFER_OK) {
                        break;
                    }
                    if (!append_u32(resp, &out, resp_cap, data)) {
                        break;
                    }
                    resp_cnt++;
                }
                if (resp_val == DAP_TRANSFER_OK && !s_transfer_abort) {
                    resp_val = transfer_retry((uint8_t)(DP_RDBUFF | DAP_TRANSFER_RnW), &data, &ts);
                    if (resp_val == DAP_TRANSFER_OK && append_u32(resp, &out, resp_cap, data)) {
                        resp_cnt++;
                    }
                }
            }
        }
    } else {
        while ((req_cnt-- != 0U) && !s_transfer_abort && out < resp_cap) {
            uint32_t data = 0;
            uint32_t ts = 0;
            if (rv & DAP_TRANSFER_RnW) {
                resp_val = read_register(rv, &data, &ts);
                if (resp_val == DAP_TRANSFER_OK) {
                    if (!append_u32(resp, &out, resp_cap, data)) {
                        break;
                    }
                }
            } else {
                if ((uint32_t)(in + 4U) > req_len) {
                    resp_val = DAP_TRANSFER_ERROR;
                    break;
                }
                data = read_u32(&req[in]);
                in = (uint16_t)(in + 4U);
                resp_val = transfer_retry(rv, &data, &ts);
            }
            if (resp_val != DAP_TRANSFER_OK) {
                break;
            }
            resp_cnt++;
        }
    }

    resp[1] = (uint8_t)(resp_cnt & 0xFFU);
    resp[2] = (uint8_t)((resp_cnt >> 8) & 0xFFU);
    resp[3] = resp_val;
    *consumed = total_in;
    return out;
}

static uint16_t process_one(const uint8_t *req, uint16_t req_len, uint8_t *resp, uint16_t resp_cap, uint16_t *consumed)
{
    if (req_len == 0U || resp_cap == 0U) {
        *consumed = 0U;
        return 0U;
    }
    switch (req[0]) {
    case ID_DAP_Info:
        return cmd_info(req, req_len, resp, resp_cap, consumed);
    case ID_DAP_HostStatus:
        if (resp_cap < 2U) { *consumed = 0U; return 0U; }
        *consumed = (req_len >= 3U) ? 3U : req_len;
        resp[0] = ID_DAP_HostStatus;
        resp[1] = DAP_OK;
        return 2U;
    case ID_DAP_Connect:
        return cmd_connect(req, req_len, resp, resp_cap, consumed);
    case ID_DAP_Disconnect:
        if (resp_cap < 2U) { *consumed = 0U; return 0U; }
        dap_protocol_queue_clear();
        s_active_port = DAP_PORT_DISABLED;
        dap_gpio_disable_all();
        resp[0] = ID_DAP_Disconnect;
        resp[1] = DAP_OK;
        *consumed = 1U;
        return 2U;
    case ID_DAP_TransferConfigure:
        if (resp_cap < 2U) { *consumed = 0U; return 0U; }
        if (req_len < 6U) {
            *consumed = req_len;
            resp[0] = ID_DAP_TransferConfigure;
            resp[1] = DAP_ERROR;
            return 2U;
        }
        s_tcfg.idle_cycles = req[1];
        s_tcfg.retry_count = (uint16_t)req[2] | ((uint16_t)req[3] << 8);
        s_tcfg.match_retry = (uint16_t)req[4] | ((uint16_t)req[5] << 8);
        resp[0] = ID_DAP_TransferConfigure;
        resp[1] = DAP_OK;
        *consumed = 6U;
        return 2U;
    case ID_DAP_Transfer:
        return cmd_transfer(req, req_len, resp, resp_cap, consumed);
    case ID_DAP_TransferBlock:
        return cmd_transfer_block(req, req_len, resp, resp_cap, consumed);
    case ID_DAP_WriteABORT:
        if (resp_cap < 2U) { *consumed = 0U; return 0U; }
        if (req_len < 6U) {
            *consumed = req_len;
            resp[0] = ID_DAP_WriteABORT;
            resp[1] = DAP_ERROR;
            return 2U;
        }
        if (s_active_port == DAP_PORT_JTAG) {
            s_jcfg.index = req[1];
            dap_jtag_write_abort(&s_jcfg, read_u32(&req[2]));
        } else {
            dap_swd_write_abort(read_u32(&req[2]), &s_tcfg);
        }
        resp[0] = ID_DAP_WriteABORT;
        resp[1] = DAP_OK;
        *consumed = 6U;
        return 2U;
    case ID_DAP_Delay:
        if (resp_cap < 2U) { *consumed = 0U; return 0U; }
        if (req_len < 3U) {
            *consumed = req_len;
            resp[0] = ID_DAP_Delay;
            resp[1] = DAP_ERROR;
            return 2U;
        }
        {
            uint32_t rem_us = (uint16_t)req[1] | ((uint16_t)req[2] << 8);
            while (rem_us > 0U && !s_transfer_abort) {
                const uint32_t step = (rem_us > 200U) ? 200U : rem_us;
                esp_rom_delay_us(step);
                rem_us -= step;
            }
        }
        resp[0] = ID_DAP_Delay;
        resp[1] = DAP_OK;
        *consumed = 3U;
        return 2U;
    case ID_DAP_ResetTarget:
        if (resp_cap < 3U) { *consumed = 0U; return 0U; }
        dap_gpio_reset_target();
        resp[0] = ID_DAP_ResetTarget;
        resp[1] = DAP_OK;
        resp[2] = 1U;
        *consumed = 1U;
        return 3U;
    case ID_DAP_SWJ_Pins:
        return cmd_swj_pins(req, req_len, resp, resp_cap, consumed);
    case ID_DAP_SWJ_Clock:
        if (resp_cap < 2U) { *consumed = 0U; return 0U; }
        if (req_len < 5U) {
            *consumed = req_len;
            resp[0] = ID_DAP_SWJ_Clock;
            resp[1] = DAP_ERROR;
            return 2U;
        }
        dap_gpio_set_clock(read_u32(&req[1]));
        resp[0] = ID_DAP_SWJ_Clock;
        resp[1] = DAP_OK;
        *consumed = 5U;
        return 2U;
    case ID_DAP_SWJ_Sequence:
        return cmd_swj_sequence(req, req_len, resp, resp_cap, consumed);
    case ID_DAP_SWD_Configure:
        if (resp_cap < 2U) { *consumed = 0U; return 0U; }
        if (req_len < 2U) {
            *consumed = req_len;
            resp[0] = ID_DAP_SWD_Configure;
            resp[1] = DAP_ERROR;
            return 2U;
        }
        s_tcfg.turnaround_cycles = (uint8_t)((req[1] & 0x03U) + 1U);
        s_tcfg.always_generate_data_phase = (req[1] & 0x04U) != 0U;
        resp[0] = ID_DAP_SWD_Configure;
        resp[1] = DAP_OK;
        *consumed = 2U;
        return 2U;
    case ID_DAP_SWD_Sequence:
        return cmd_swd_sequence(req, req_len, resp, resp_cap, consumed);
    case ID_DAP_JTAG_Sequence:
        return cmd_jtag_sequence(req, req_len, resp, resp_cap, consumed);
    case ID_DAP_JTAG_Configure:
        return cmd_jtag_configure(req, req_len, resp, resp_cap, consumed);
    case ID_DAP_JTAG_IDCODE:
        return cmd_jtag_idcode(req, req_len, resp, resp_cap, consumed);
    default:
        resp[0] = ID_DAP_Invalid;
        *consumed = 1U;
        return 1U;
    }
}

void dap_protocol_init(void)
{
    s_active_port = DAP_PORT_DISABLED;
    memset(&s_tcfg, 0, sizeof(s_tcfg));
    s_tcfg.retry_count = 100U;
    s_tcfg.turnaround_cycles = 1U;
    dap_jtag_reset_config(&s_jcfg);
    s_transfer_abort = false;
    dap_protocol_queue_clear();
    dap_gpio_init();
}

void dap_protocol_disable_port(void)
{
    s_active_port = DAP_PORT_DISABLED;
    s_transfer_abort = true;
    dap_protocol_queue_clear();
    dap_gpio_disable_all();
}

void dap_protocol_abort_transfer(void)
{
    s_transfer_abort = true;
}

void dap_protocol_clear_abort(void)
{
    s_transfer_abort = false;
}

bool dap_protocol_abort_requested(void)
{
    return s_transfer_abort;
}

uint16_t dap_protocol_execute(const uint8_t *request, uint16_t request_len, uint8_t *response)
{
    if (!request || !response || request_len == 0U) {
        return 0U;
    }
    if (request[0] != ID_DAP_ExecuteCommands && request[0] != ID_DAP_QueueCommands) {
        uint16_t consumed = 0;
        return process_one(request, request_len, response, DAP_PACKET_SIZE, &consumed);
    }

    if (request_len < 2U) {
        response[0] = request[0];
        response[1] = 0U;
        return 2U;
    }
    response[0] = request[0];
    response[1] = 0U;
    uint16_t in = 2U;
    uint16_t out = 2U;
    uint8_t count = request[1];
    uint8_t executed = 0U;
    while ((count-- != 0U) && !s_transfer_abort && in < request_len && out < DAP_PACKET_SIZE) {
        uint16_t consumed = 0;
        const uint16_t rem_cap = (uint16_t)(DAP_PACKET_SIZE - out);
        const uint16_t written = process_one(&request[in], (uint16_t)(request_len - in),
                                             &response[out], rem_cap, &consumed);
        if (consumed == 0U || written == 0U || written > rem_cap) {
            break;
        }
        in = (uint16_t)(in + consumed);
        out = (uint16_t)(out + written);
        executed++;
    }
    response[1] = executed;
    return out;
}

bool dap_protocol_queue_push(const uint8_t *req, uint16_t req_len, uint8_t seq, uint8_t gen)
{
    if (!req || req_len == 0U || req_len > DAP_PACKET_SIZE) {
        return false;
    }
    if (s_q_count > 0U && s_q_items[0].gen != gen) {
        s_q_count = 0U;
    }
    if (s_q_count >= DAP_QUEUE_MAX_SLOTS) {
        return false;
    }
    dap_queued_cmd_t *item = &s_q_items[s_q_count++];
    item->len = req_len;
    item->seq = seq;
    item->gen = gen;
    memcpy(item->data, req, req_len);
    return true;
}

void dap_protocol_queue_flush(dap_queue_resp_cb_t cb, void *ctx)
{
    static uint8_t q_resp[DAP_PACKET_SIZE];
    const uint8_t count = s_q_count;
    for (uint8_t i = 0; i < count; i++) {
        if (s_transfer_abort) {
            if (cb) {
                q_resp[0] = (s_q_items[i].len > 0U) ? s_q_items[i].data[0] : 0U;
                q_resp[1] = 0U;
                cb(q_resp, 2U, s_q_items[i].seq, s_q_items[i].gen, ctx);
            }
            continue;
        }
        const uint16_t rlen = dap_protocol_execute(s_q_items[i].data, s_q_items[i].len, q_resp);
        if (cb && rlen > 0U) {
            cb(q_resp, rlen, s_q_items[i].seq, s_q_items[i].gen, ctx);
        }
    }
    s_q_count = 0U;
}

void dap_protocol_queue_clear(void)
{
    s_q_count = 0U;
}

uint8_t dap_protocol_queue_count(void)
{
    return s_q_count;
}
