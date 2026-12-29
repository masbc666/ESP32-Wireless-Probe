#include "dap_jtag.h"

#include <string.h>

#include "dap_gpio.h"
#include "esp_attr.h"
#include "esp_timer.h"

/* IRAM-resident merged Bank-1 GPIO JTAG clock helper.
 * Drives TMS, TDI, and falling TCK in at most 2 register writes (1 when TMS=TDI=0),
 * samples TDO after the low half-period, then drives TCK high. */
FORCE_INLINE_ATTR uint32_t jtag_cycle_fast(uint32_t tms, uint32_t tdi)
{
    const uint32_t set_m = (tms ? DAP_MASK_TMS : 0U) | (tdi ? DAP_MASK_TDI : 0U);
    const uint32_t clr_m = DAP_MASK_TCK | (tms ? 0U : DAP_MASK_TMS) | (tdi ? 0U : DAP_MASK_TDI);
    if (set_m != 0U) {
        GPIO.out1_w1ts.val = set_m;
    }
    GPIO.out1_w1tc.val = clr_m;
    dap_delay_half_period();
    const uint32_t tdo = (GPIO.in1.val & DAP_MASK_TDO) ? 1U : 0U;
    GPIO.out1_w1ts.val = DAP_MASK_TCK;
    dap_delay_half_period();
    return tdo;
}

IRAM_ATTR static void jtag_set_ir(dap_jtag_config_t *jcfg, uint8_t ir)
{
    if (jcfg->count == 0U || jcfg->index >= jcfg->count) {
        return;
    }
    const uint8_t ir_len = jcfg->ir_length[jcfg->index];
    const uint16_t ir_before = jcfg->ir_before[jcfg->index];
    const uint16_t ir_after = jcfg->ir_after[jcfg->index];
    if (ir_len == 0U) {
        return;
    }

    /* Enter Shift-IR from Run-Test/Idle: TMS 1,1,0,0 */
    jtag_cycle_fast(1U, 1U);
    jtag_cycle_fast(1U, 1U);
    jtag_cycle_fast(0U, 1U);
    jtag_cycle_fast(0U, 1U);

    /* Bypass bits before target device */
    for (uint16_t i = 0; i < ir_before; i++) {
        jtag_cycle_fast(0U, 1U);
    }

    /* Target device IR */
    for (uint8_t i = 0; i < ir_len; i++) {
        const uint32_t last = ((i + 1U == ir_len) && (ir_after == 0U)) ? 1U : 0U;
        jtag_cycle_fast(last, (ir >> i) & 1U);
    }

    /* Bypass bits after target device */
    for (uint16_t i = 0; i < ir_after; i++) {
        const uint32_t last = (i + 1U == ir_after) ? 1U : 0U;
        jtag_cycle_fast(last, 1U);
    }

    /* Update-IR -> Run-Test/Idle: TMS 1,0 */
    jtag_cycle_fast(1U, 1U);
    jtag_cycle_fast(0U, 1U);
    jcfg->cur_ir = ir;
}

void dap_jtag_reset_config(dap_jtag_config_t *jcfg)
{
    memset(jcfg, 0, sizeof(*jcfg));
    jcfg->count = 1U;
    jcfg->index = 0U;
    jcfg->ir_length[0] = 4U;
    jcfg->cur_ir = 0xFFU;
}

void dap_jtag_configure(dap_jtag_config_t *jcfg, uint8_t count, const uint8_t *ir_lengths)
{
    if (count > JTAG_DEV_COUNT_MAX) {
        count = JTAG_DEV_COUNT_MAX;
    }
    memset(jcfg, 0, sizeof(*jcfg));
    jcfg->count = count;
    jcfg->cur_ir = 0xFFU;

    uint16_t before = 0;
    for (uint8_t i = 0; i < count; i++) {
        jcfg->ir_length[i] = ir_lengths[i];
        jcfg->ir_before[i] = before;
        before = (uint16_t)(before + ir_lengths[i]);
    }
    uint16_t after = 0;
    for (int i = (int)count - 1; i >= 0; i--) {
        jcfg->ir_after[i] = after;
        after = (uint16_t)(after + jcfg->ir_length[i]);
    }
}

IRAM_ATTR void dap_jtag_swj_sequence(uint32_t bit_count, const uint8_t *data)
{
    if (bit_count == 0U) {
        bit_count = 256U;
    }
    /* Keep TDI high throughout SWJ sequences; toggle only TMS and TCK */
    GPIO.out1_w1ts.val = DAP_MASK_TDI;
    uint32_t bits_left = 0;
    uint32_t val = 0;
    while (bit_count-- > 0U) {
        if (bits_left == 0U) {
            val = *data++;
            bits_left = 8U;
        }
        if (val & 1U) {
            GPIO.out1_w1ts.val = DAP_MASK_TMS;
            GPIO.out1_w1tc.val = DAP_MASK_TCK;
        } else {
            GPIO.out1_w1tc.val = (DAP_MASK_TMS | DAP_MASK_TCK);
        }
        dap_delay_half_period();
        GPIO.out1_w1ts.val = DAP_MASK_TCK;
        dap_delay_half_period();
        val >>= 1;
        bits_left--;
    }
}

/* Hot path for OpenOCD (both ARM JTAG and RISC-V/ESP32 JTAG).
 * Sets TMS once outside the loop, then dispatches into branch-free
 * capture vs write-only inner loops with merged TDI+TCK falling edges. */
IRAM_ATTR void dap_jtag_sequence(uint8_t info, const uint8_t *tdi, uint8_t *tdo)
{
    uint32_t count = info & JTAG_SEQUENCE_TCK;
    if (count == 0U) {
        count = 64U;
    }
    const bool capture = (info & JTAG_SEQUENCE_TDO) != 0U;

    if (info & JTAG_SEQUENCE_TMS) {
        GPIO.out1_w1ts.val = DAP_MASK_TMS;
    } else {
        GPIO.out1_w1tc.val = DAP_MASK_TMS;
    }

    if (capture && tdo) {
        if (g_dap_fast_clock) {
            while (count > 0U) {
                const uint32_t n = (count > 8U) ? 8U : count;
                uint32_t out_byte = *tdi++;
                uint32_t in_byte = 0;
                for (uint32_t i = 0; i < n; i++) {
                    if (out_byte & 1U) {
                        GPIO.out1_w1ts.val = DAP_MASK_TDI;
                        GPIO.out1_w1tc.val = DAP_MASK_TCK;
                    } else {
                        GPIO.out1_w1tc.val = (DAP_MASK_TDI | DAP_MASK_TCK);
                    }
                    __asm__ __volatile__("nop; nop; nop; nop;");
                    if (GPIO.in1.val & DAP_MASK_TDO) {
                        in_byte |= (1U << i);
                    }
                    GPIO.out1_w1ts.val = DAP_MASK_TCK;
                    __asm__ __volatile__("nop; nop; nop; nop;");
                    out_byte >>= 1;
                }
                *tdo++ = (uint8_t)in_byte;
                count -= n;
            }
        } else {
            while (count > 0U) {
                const uint32_t n = (count > 8U) ? 8U : count;
                uint32_t out_byte = *tdi++;
                uint32_t in_byte = 0;
                for (uint32_t i = 0; i < n; i++) {
                    if (out_byte & 1U) {
                        GPIO.out1_w1ts.val = DAP_MASK_TDI;
                        GPIO.out1_w1tc.val = DAP_MASK_TCK;
                    } else {
                        GPIO.out1_w1tc.val = (DAP_MASK_TDI | DAP_MASK_TCK);
                    }
                    dap_delay_half_period();
                    if (GPIO.in1.val & DAP_MASK_TDO) {
                        in_byte |= (1U << i);
                    }
                    GPIO.out1_w1ts.val = DAP_MASK_TCK;
                    dap_delay_half_period();
                    out_byte >>= 1;
                }
                *tdo++ = (uint8_t)in_byte;
                count -= n;
            }
        }
    } else {
        if (g_dap_fast_clock) {
            while (count > 0U) {
                const uint32_t n = (count > 8U) ? 8U : count;
                uint32_t out_byte = *tdi++;
                for (uint32_t i = 0; i < n; i++) {
                    if (out_byte & 1U) {
                        GPIO.out1_w1ts.val = DAP_MASK_TDI;
                        GPIO.out1_w1tc.val = DAP_MASK_TCK;
                    } else {
                        GPIO.out1_w1tc.val = (DAP_MASK_TDI | DAP_MASK_TCK);
                    }
                    __asm__ __volatile__("nop; nop; nop; nop;");
                    GPIO.out1_w1ts.val = DAP_MASK_TCK;
                    __asm__ __volatile__("nop; nop; nop; nop;");
                    out_byte >>= 1;
                }
                count -= n;
            }
        } else {
            while (count > 0U) {
                const uint32_t n = (count > 8U) ? 8U : count;
                uint32_t out_byte = *tdi++;
                for (uint32_t i = 0; i < n; i++) {
                    if (out_byte & 1U) {
                        GPIO.out1_w1ts.val = DAP_MASK_TDI;
                        GPIO.out1_w1tc.val = DAP_MASK_TCK;
                    } else {
                        GPIO.out1_w1tc.val = (DAP_MASK_TDI | DAP_MASK_TCK);
                    }
                    dap_delay_half_period();
                    GPIO.out1_w1ts.val = DAP_MASK_TCK;
                    dap_delay_half_period();
                    out_byte >>= 1;
                }
                count -= n;
            }
        }
    }
}

uint32_t dap_jtag_idcode(dap_jtag_config_t *jcfg, uint8_t index)
{
    if (index >= jcfg->count) {
        return 0U;
    }
    jcfg->index = index;
    jtag_set_ir(jcfg, JTAG_DP_IR_IDCODE);

    /* Enter Shift-DR from Run-Test/Idle: TMS 1,0,0 */
    jtag_cycle_fast(1U, 0U);
    jtag_cycle_fast(0U, 0U);
    jtag_cycle_fast(0U, 0U);

    /* Bypass devices before target */
    for (uint8_t i = 0; i < index; i++) {
        jtag_cycle_fast(0U, 0U);
    }

    uint32_t idcode = 0;
    const uint8_t after_devs = (uint8_t)(jcfg->count - index - 1U);
    for (uint32_t i = 0; i < 32U; i++) {
        const uint32_t last = ((i == 31U) && (after_devs == 0U)) ? 1U : 0U;
        idcode |= (jtag_cycle_fast(last, 0U) << i);
    }

    /* Multi-TAP fix: shift remaining bypass bits before exiting Shift-DR */
    for (uint8_t i = 0; i < after_devs; i++) {
        const uint32_t last = (i + 1U == after_devs) ? 1U : 0U;
        jtag_cycle_fast(last, 0U);
    }

    /* Update-DR -> Run-Test/Idle: TMS 1,0 */
    jtag_cycle_fast(1U, 0U);
    jtag_cycle_fast(0U, 0U);
    return idcode;
}

IRAM_ATTR uint8_t dap_jtag_transfer(dap_jtag_config_t *jcfg, uint8_t request, uint32_t *data,
                                    const dap_transfer_config_t *tcfg, uint32_t *timestamp)
{
    if (jcfg->count == 0U || jcfg->index >= jcfg->count) {
        return DAP_TRANSFER_ERROR;
    }

    const uint8_t ir = (request & DAP_TRANSFER_APnDP) ? JTAG_DP_IR_APACC : JTAG_DP_IR_DPACC;
    if (jcfg->cur_ir != ir) {
        jtag_set_ir(jcfg, ir);
    }

    /* Enter Shift-DR: TMS 1,0,0 */
    jtag_cycle_fast(1U, 0U);
    jtag_cycle_fast(0U, 0U);
    jtag_cycle_fast(0U, 0U);

    /* Bypass before target */
    for (uint8_t i = 0; i < jcfg->index; i++) {
        jtag_cycle_fast(0U, 0U);
    }

    /* 3-bit header: RnW, A2, A3 */
    const uint32_t hdr = ((request & DAP_TRANSFER_RnW) ? 1U : 0U) |
                         ((request & DAP_TRANSFER_A2) ? 2U : 0U) |
                         ((request & DAP_TRANSFER_A3) ? 4U : 0U);
    uint32_t ack = 0;
    for (uint32_t i = 0; i < 3U; i++) {
        ack |= jtag_cycle_fast(0U, (hdr >> i) & 1U) << i;
    }

    /* Map JTAG ACK (0x02=OK/FAULT, 0x01=WAIT) to CMSIS-DAP transfer ACK */
    uint8_t dap_ack;
    if (ack == 0x02U) {
        dap_ack = DAP_TRANSFER_OK;
    } else if (ack == 0x01U) {
        dap_ack = DAP_TRANSFER_WAIT;
    } else {
        dap_ack = DAP_TRANSFER_ERROR;
    }

    /* On WAIT/ERROR, exit Shift-DR immediately (Exit1-DR -> Update-DR -> Idle)
     * instead of clocking 32 data bits and polluting pending writes. */
    if (dap_ack != DAP_TRANSFER_OK) {
        jtag_cycle_fast(1U, 0U);
        jtag_cycle_fast(1U, 0U);
        jtag_cycle_fast(0U, 0U);
        return dap_ack;
    }

    const uint8_t after_devs = (uint8_t)(jcfg->count - jcfg->index - 1U);
    uint32_t tx_val = data ? *data : 0U;
    uint32_t rx_val = 0U;

    for (uint32_t i = 0; i < 32U; i++) {
        const uint32_t last = ((i == 31U) && (after_devs == 0U)) ? 1U : 0U;
        rx_val |= jtag_cycle_fast(last, (tx_val >> i) & 1U) << i;
    }

    for (uint8_t i = 0; i < after_devs; i++) {
        const uint32_t last = (i + 1U == after_devs) ? 1U : 0U;
        jtag_cycle_fast(last, 0U);
    }

    /* Update-DR -> Run-Test/Idle: TMS 1,0 */
    jtag_cycle_fast(1U, 0U);
    jtag_cycle_fast(0U, 0U);

    if ((request & DAP_TRANSFER_RnW) && data) {
        *data = rx_val;
    }
    if (timestamp) {
        *timestamp = (uint32_t)esp_timer_get_time();
    }
    for (uint32_t i = 0; i < tcfg->idle_cycles; i++) {
        jtag_cycle_fast(0U, 0U);
    }

    return dap_ack;
}

void dap_jtag_write_abort(dap_jtag_config_t *jcfg, uint32_t value)
{
    if (jcfg->count == 0U || jcfg->index >= jcfg->count) {
        return;
    }
    jtag_set_ir(jcfg, JTAG_DP_IR_ABORT);

    /* Shift-DR */
    jtag_cycle_fast(1U, 0U);
    jtag_cycle_fast(0U, 0U);
    jtag_cycle_fast(0U, 0U);

    for (uint8_t i = 0; i < jcfg->index; i++) {
        jtag_cycle_fast(0U, 0U);
    }

    /* 3 zero status bits */
    jtag_cycle_fast(0U, 0U);
    jtag_cycle_fast(0U, 0U);
    jtag_cycle_fast(0U, 0U);

    const uint8_t after_devs = (uint8_t)(jcfg->count - jcfg->index - 1U);
    for (uint32_t i = 0; i < 32U; i++) {
        const uint32_t last = ((i == 31U) && (after_devs == 0U)) ? 1U : 0U;
        jtag_cycle_fast(last, (value >> i) & 1U);
    }
    for (uint8_t i = 0; i < after_devs; i++) {
        const uint32_t last = (i + 1U == after_devs) ? 1U : 0U;
        jtag_cycle_fast(last, 0U);
    }

    jtag_cycle_fast(1U, 0U);
    jtag_cycle_fast(0U, 0U);
}
