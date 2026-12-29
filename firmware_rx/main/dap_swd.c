#include "dap_swd.h"

#include "dap_gpio.h"
#include "esp_attr.h"
#include "esp_timer.h"

FORCE_INLINE_ATTR void swd_clock_cycle(void)
{
    GPIO.out1_w1tc.val = DAP_MASK_SWCLK;
    dap_delay_half_period();
    GPIO.out1_w1ts.val = DAP_MASK_SWCLK;
    dap_delay_half_period();
}

/* IRAM-resident Bank-1 GPIO SWD bit helpers.
 * Writing a 0-bit clears SWDIO and SWCLK in a single out1_w1tc register write,
 * keeping full half-period setup time before the rising SWCLK sample edge. */
FORCE_INLINE_ATTR void swd_write_bit_fast(uint32_t bit)
{
    if (bit) {
        GPIO.out1_w1ts.val = DAP_MASK_SWDIO;
        GPIO.out1_w1tc.val = DAP_MASK_SWCLK;
    } else {
        GPIO.out1_w1tc.val = (DAP_MASK_SWDIO | DAP_MASK_SWCLK);
    }
    dap_delay_half_period();
    GPIO.out1_w1ts.val = DAP_MASK_SWCLK;
    dap_delay_half_period();
}

FORCE_INLINE_ATTR uint32_t swd_read_bit_fast(void)
{
    GPIO.out1_w1tc.val = DAP_MASK_SWCLK;
    dap_delay_half_period();
    const uint32_t bit = (GPIO.in1.val & DAP_MASK_SWDIO) ? 1U : 0U;
    GPIO.out1_w1ts.val = DAP_MASK_SWCLK;
    dap_delay_half_period();
    return bit;
}

FORCE_INLINE_ATTR void swd_write_bit(uint32_t bit)
{
    swd_write_bit_fast(bit & 1U);
}

FORCE_INLINE_ATTR uint32_t swd_read_bit(void)
{
    return swd_read_bit_fast();
}

FORCE_INLINE_ATTR void swd_turnaround(const dap_transfer_config_t *cfg)
{
    for (uint32_t i = 0; i < cfg->turnaround_cycles; i++) {
        swd_clock_cycle();
    }
}

FORCE_INLINE_ATTR void swd_drive_idle(void)
{
    dap_swdio_out_en();
    dap_swdio_set();
}

void dap_swd_swj_sequence(uint32_t bit_count, const uint8_t *data)
{
    if (bit_count == 0U) {
        bit_count = 256U;
    }
    dap_swdio_out_en();
    uint32_t bits_left = 0;
    uint32_t val = 0;
    while (bit_count-- > 0U) {
        if (bits_left == 0U) {
            val = *data++;
            bits_left = 8U;
        }
        swd_write_bit(val & 1U);
        val >>= 1;
        bits_left--;
    }
}

void dap_swd_sequence(uint8_t info, const uint8_t *swdo, uint8_t *swdi)
{
    uint32_t bits = info & SWD_SEQUENCE_CLK;
    if (bits == 0U) {
        bits = 64U;
    }
    if (info & SWD_SEQUENCE_DIN) {
        dap_swdio_out_dis();
        while (bits > 0U) {
            uint32_t n = (bits > 8U) ? 8U : bits;
            uint32_t val = 0;
            for (uint32_t i = 0; i < n; i++) {
                val |= swd_read_bit() << i;
            }
            *swdi++ = (uint8_t)val;
            bits -= n;
        }
    } else {
        dap_swdio_out_en();
        while (bits > 0U) {
            uint32_t n = (bits > 8U) ? 8U : bits;
            uint32_t val = *swdo++;
            for (uint32_t i = 0; i < n; i++) {
                swd_write_bit(val & 1U);
                val >>= 1;
            }
            bits -= n;
        }
    }
}

IRAM_ATTR uint8_t dap_swd_transfer(uint8_t request, uint32_t *data,
                                   const dap_transfer_config_t *config,
                                   uint32_t *timestamp)
{
    uint32_t parity = 0;
    dap_swdio_out_en();

    /* Start bit */
    swd_write_bit_fast(1U);
    /* APnDP, RnW, A2, A3 */
    for (uint32_t i = 0; i < 4U; i++) {
        const uint32_t b = (request >> i) & 1U;
        swd_write_bit_fast(b);
        parity += b;
    }
    /* Parity, Stop(0), Park(1) */
    swd_write_bit_fast(parity & 1U);
    swd_write_bit_fast(0U);
    swd_write_bit_fast(1U);

    /* Turnaround & ACK */
    dap_swdio_out_dis();
    swd_turnaround(config);

    uint32_t ack = swd_read_bit_fast();
    ack |= swd_read_bit_fast() << 1;
    ack |= swd_read_bit_fast() << 2;

    if (ack == DAP_TRANSFER_OK) {
        if (request & DAP_TRANSFER_RnW) {
            uint32_t val = 0;
            parity = 0;
            for (uint32_t i = 0; i < 32U; i++) {
                const uint32_t b = swd_read_bit_fast();
                val |= b << i;
                parity += b;
            }
            const uint32_t pbit = swd_read_bit_fast();
            if (((parity ^ pbit) & 1U) != 0U) {
                ack = DAP_TRANSFER_ERROR;
            }
            if (data) {
                *data = val;
            }
            swd_turnaround(config);
            swd_drive_idle();
        } else {
            swd_turnaround(config);
            dap_swdio_out_en();
            uint32_t val = data ? *data : 0U;
            parity = 0;
            for (uint32_t i = 0; i < 32U; i++) {
                const uint32_t b = (val >> i) & 1U;
                swd_write_bit_fast(b);
                parity += b;
            }
            swd_write_bit_fast(parity & 1U);
        }

        if (timestamp) {
            *timestamp = (uint32_t)esp_timer_get_time();
        }

        if (config->idle_cycles > 0U) {
            dap_swdio_clr();
            for (uint32_t i = 0; i < config->idle_cycles; i++) {
                swd_clock_cycle();
            }
        }
        dap_swdio_set();
        return (uint8_t)ack;
    }

    if (ack == DAP_TRANSFER_WAIT || ack == DAP_TRANSFER_FAULT) {
        if (config->always_generate_data_phase && (request & DAP_TRANSFER_RnW)) {
            for (uint32_t i = 0; i < 33U; i++) {
                swd_clock_cycle();
            }
        }
        swd_turnaround(config);
        dap_swdio_out_en();
        if (config->always_generate_data_phase && !(request & DAP_TRANSFER_RnW)) {
            dap_swdio_clr();
            for (uint32_t i = 0; i < 33U; i++) {
                swd_clock_cycle();
            }
        }
        dap_swdio_set();
        return (uint8_t)ack;
    }

    /* Protocol error: clock out remaining bits and return idle */
    for (uint32_t i = 0; i < (uint32_t)config->turnaround_cycles + 33U; i++) {
        swd_clock_cycle();
    }
    swd_drive_idle();
    return (uint8_t)ack;
}

uint8_t dap_swd_write_abort(uint32_t value, const dap_transfer_config_t *config)
{
    return dap_swd_transfer(DP_ABORT, &value, config, NULL);
}
