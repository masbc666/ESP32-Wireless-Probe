#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "dap_defs.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "rx_board.h"
#include "soc/gpio_struct.h"

#ifdef __cplusplus
extern "C" {
#endif

/* All receiver debug pins are in GPIO Bank 1 (32..48) */
_Static_assert(RX_PIN_SWDIO >= 32 && RX_PIN_SWDIO <= 48, "SWDIO must be bank 1");
_Static_assert(RX_PIN_SWCLK >= 32 && RX_PIN_SWCLK <= 48, "SWCLK must be bank 1");
_Static_assert(RX_PIN_nRESET >= 32 && RX_PIN_nRESET <= 48, "nRESET must be bank 1");
_Static_assert(RX_PIN_JTAG_TCK >= 32 && RX_PIN_JTAG_TCK <= 48, "TCK must be bank 1");
_Static_assert(RX_PIN_JTAG_TDI >= 32 && RX_PIN_JTAG_TDI <= 48, "TDI must be bank 1");
_Static_assert(RX_PIN_JTAG_TDO >= 32 && RX_PIN_JTAG_TDO <= 48, "TDO must be bank 1");
_Static_assert(RX_PIN_JTAG_TMS >= 32 && RX_PIN_JTAG_TMS <= 48, "TMS must be bank 1");
_Static_assert(RX_PIN_JTAG_TRST >= 32 && RX_PIN_JTAG_TRST <= 48, "TRST must be bank 1");

#define DAP_MASK_SWDIO   (1U << (RX_PIN_SWDIO - 32))
#define DAP_MASK_SWCLK   (1U << (RX_PIN_SWCLK - 32))
#define DAP_MASK_nRESET  (1U << (RX_PIN_nRESET - 32))
#define DAP_MASK_TCK     (1U << (RX_PIN_JTAG_TCK - 32))
#define DAP_MASK_TDI     (1U << (RX_PIN_JTAG_TDI - 32))
#define DAP_MASK_TDO     (1U << (RX_PIN_JTAG_TDO - 32))
#define DAP_MASK_TMS     (1U << (RX_PIN_JTAG_TMS - 32))
#define DAP_MASK_TRST    (1U << (RX_PIN_JTAG_TRST - 32))

extern volatile uint32_t g_dap_half_period_cycles;
extern volatile bool g_dap_fast_clock;

void dap_gpio_init(void);
void dap_gpio_setup_swd(void);
void dap_gpio_setup_jtag(void);
void dap_gpio_disable_all(void);
void dap_gpio_set_clock(uint32_t clock_hz);
void dap_gpio_set_fast_mode(bool enable);
bool dap_gpio_get_fast_mode(void);
uint8_t dap_gpio_read_swj_pins(uint8_t active_port);
void dap_gpio_write_swj_pins(uint8_t active_port, uint8_t value, uint8_t select);
void dap_gpio_reset_target(void);

FORCE_INLINE_ATTR void dap_delay_half_period(void)
{
    if (g_dap_fast_clock) {
        __asm__ __volatile__("nop; nop; nop; nop;");
        return;
    }
    const uint32_t start = (uint32_t)esp_cpu_get_cycle_count();
    while (((uint32_t)esp_cpu_get_cycle_count() - start) < g_dap_half_period_cycles) {
    }
}

/* Fast Bank-1 SWD Ops */
FORCE_INLINE_ATTR void dap_swclk_set(void)       { GPIO.out1_w1ts.val = DAP_MASK_SWCLK; }
FORCE_INLINE_ATTR void dap_swclk_clr(void)       { GPIO.out1_w1tc.val = DAP_MASK_SWCLK; }
FORCE_INLINE_ATTR void dap_swdio_set(void)       { GPIO.out1_w1ts.val = DAP_MASK_SWDIO; }
FORCE_INLINE_ATTR void dap_swdio_clr(void)       { GPIO.out1_w1tc.val = DAP_MASK_SWDIO; }
FORCE_INLINE_ATTR void dap_swdio_write(uint32_t b)
{
    if (b & 1U) {
        GPIO.out1_w1ts.val = DAP_MASK_SWDIO;
    } else {
        GPIO.out1_w1tc.val = DAP_MASK_SWDIO;
    }
}
FORCE_INLINE_ATTR uint32_t dap_swdio_read(void)  { return (GPIO.in1.val & DAP_MASK_SWDIO) ? 1U : 0U; }
FORCE_INLINE_ATTR void dap_swdio_out_en(void)    { GPIO.enable1_w1ts.val = DAP_MASK_SWDIO; }
FORCE_INLINE_ATTR void dap_swdio_out_dis(void)   { GPIO.enable1_w1tc.val = DAP_MASK_SWDIO; }

/* Fast Bank-1 JTAG Ops */
FORCE_INLINE_ATTR void dap_tck_set(void)         { GPIO.out1_w1ts.val = DAP_MASK_TCK; }
FORCE_INLINE_ATTR void dap_tck_clr(void)         { GPIO.out1_w1tc.val = DAP_MASK_TCK; }
FORCE_INLINE_ATTR void dap_tms_write(uint32_t b)
{
    if (b & 1U) {
        GPIO.out1_w1ts.val = DAP_MASK_TMS;
    } else {
        GPIO.out1_w1tc.val = DAP_MASK_TMS;
    }
}
FORCE_INLINE_ATTR void dap_tdi_write(uint32_t b)
{
    if (b & 1U) {
        GPIO.out1_w1ts.val = DAP_MASK_TDI;
    } else {
        GPIO.out1_w1tc.val = DAP_MASK_TDI;
    }
}
FORCE_INLINE_ATTR uint32_t dap_tdo_read(void)    { return (GPIO.in1.val & DAP_MASK_TDO) ? 1U : 0U; }
FORCE_INLINE_ATTR void dap_trst_write(uint32_t b)
{
    if (b & 1U) {
        GPIO.out1_w1ts.val = DAP_MASK_TRST;
    } else {
        GPIO.out1_w1tc.val = DAP_MASK_TRST;
    }
}

#ifdef __cplusplus
}
#endif
