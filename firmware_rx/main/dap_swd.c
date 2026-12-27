#include "dap_swd.h"

#include "dap_gpio.h"
#include "esp_timer.h"

static inline void swd_clock_cycle(void)
{
    dap_swclk_clr();
    dap_delay_half_period();
    dap_swclk_set();
    dap_delay_half_period();
}

static inline void swd_write_bit(uint32_t bit)
{
    dap_swdio_write(bit);
    dap_swclk_clr();
    dap_delay_half_period();
    dap_swclk_set();
    dap_delay_half_period();
}

static inline uint32_t swd_read_bit(void)
{
    dap_swclk_clr();
    dap_delay_half_period();
    const uint32_t bit = dap_swdio_read();
    dap_swclk_set();
    dap_delay_half_period();
    return bit;
}

static inline void swd_turnaround(const dap_transfer_config_t *cfg)
{
    for (uint32_t i = 0; i < cfg->turnaround_cycles; i++) {
        swd_clock_cycle();
    }
}

static inline void swd_drive_idle(void)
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

uint8_t dap_swd_transfer(uint8_t request, uint32_t *data,
                         const dap_transfer_config_t *config,
                         uint32_t *timestamp)
{
    uint32_t parity = 0;
    dap_swdio_out_en();

    /* Start bit */
    swd_write_bit(1U);
    /* APnDP, RnW, A2, A3 */
    for (uint32_t i = 0; i < 4U; i++) {
        const uint32_t b = (request >> i) & 1U;
        swd_write_bit(b);
        parity += b;
    }
    /* Parity, Stop(0), Park(1) */
    swd_write_bit(parity & 1U);
    swd_write_bit(0U);
    swd_write_bit(1U);

    /* Turnaround & ACK */
    dap_swdio_out_dis();
    swd_turnaround(config);

    uint32_t ack = swd_read_bit();
    ack |= swd_read_bit() << 1;
    ack |= swd_read_bit() << 2;

    if (ack == DAP_TRANSFER_OK) {
        if (request & DAP_TRANSFER_RnW) {
            uint32_t val = 0;
            parity = 0;
            for (uint32_t i = 0; i < 32U; i++) {
                const uint32_t b = swd_read_bit();
                val |= b << i;
                parity += b;
            }
            const uint32_t pbit = swd_read_bit();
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
                swd_write_bit(b);
                parity += b;
            }
            swd_write_bit(parity & 1U);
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
