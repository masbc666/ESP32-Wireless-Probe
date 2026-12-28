#include "dap_gpio.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "sdkconfig.h"

static const char *TAG = "dap_gpio";

uint32_t g_dap_half_period_cycles = 120U;
bool g_dap_fast_clock = false;
static bool s_fast_mode_enabled = true;
static uint32_t s_last_clock_hz = DAP_DEFAULT_SWJ_CLOCK_HZ;

static void cfg_output(gpio_num_t pin, int level)
{
    gpio_config_t cfg = {
        .pin_bit_mask = BIT64(pin),
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    gpio_set_level(pin, level);
}

static void cfg_input(gpio_num_t pin, bool pull_up)
{
    gpio_config_t cfg = {
        .pin_bit_mask = BIT64(pin),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = pull_up ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
}

void dap_gpio_set_clock(uint32_t clock_hz)
{
    if (clock_hz == 0U) {
        clock_hz = DAP_DEFAULT_SWJ_CLOCK_HZ;
    }
    s_last_clock_hz = clock_hz;
    const uint32_t cpu_hz = (uint32_t)CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ * 1000000U;
    /* High-speed mode uses 4-nop fast clock >=4 MHz and compensates ~14 cycles overhead.
     * Low-speed mode omits overhead subtraction so edge frequency never exceeds requested clock_hz. */
    if (s_fast_mode_enabled && clock_hz >= 4000000U) {
        g_dap_fast_clock = true;
        g_dap_half_period_cycles = 1U;
        return;
    }
    g_dap_fast_clock = false;
    uint32_t cycles = cpu_hz / (clock_hz * 2U);
    if (s_fast_mode_enabled) {
        if (cycles > 16U) {
            cycles -= 14U;
        } else {
            cycles = 1U;
        }
    } else if (cycles < 1U) {
        cycles = 1U;
    }
    g_dap_half_period_cycles = cycles;
}

void dap_gpio_set_fast_mode(bool enable)
{
    s_fast_mode_enabled = enable;
    dap_gpio_set_clock(s_last_clock_hz);
}

bool dap_gpio_get_fast_mode(void)
{
    return s_fast_mode_enabled;
}

void dap_gpio_init(void)
{
    /* CRITICAL: Explicitly detach internal ESP32-S3 JTAG from IO39..IO42
     * and reset all debug pins to clean GPIO function before configuring. */
    const gpio_num_t all_pins[] = {
        RX_PIN_SWDIO, RX_PIN_SWCLK, RX_PIN_nRESET,
        RX_PIN_JTAG_TCK, RX_PIN_JTAG_TDI, RX_PIN_JTAG_TDO,
        RX_PIN_JTAG_TMS, RX_PIN_JTAG_TRST,
    };
    for (size_t i = 0; i < sizeof(all_pins) / sizeof(all_pins[0]); i++) {
        gpio_reset_pin(all_pins[i]);
    }

    dap_gpio_set_clock(DAP_DEFAULT_SWJ_CLOCK_HZ);
    dap_gpio_disable_all();
    ESP_LOGI(TAG, "Debug GPIOs initialized (internal JTAG on IO39-42 explicitly disabled)");
}

void dap_gpio_setup_swd(void)
{
    /* Keep JTAG pins Hi-Z while SWD is active */
    cfg_input(RX_PIN_JTAG_TCK, true);
    cfg_input(RX_PIN_JTAG_TDI, true);
    cfg_input(RX_PIN_JTAG_TDO, false);
    cfg_input(RX_PIN_JTAG_TMS, true);
    cfg_input(RX_PIN_JTAG_TRST, true);

    /* Configure SWD lines */
    cfg_output(RX_PIN_SWCLK, 1);
    cfg_output(RX_PIN_SWDIO, 1);
    gpio_set_pull_mode(RX_PIN_SWDIO, GPIO_PULLUP_ONLY);
}

void dap_gpio_setup_jtag(void)
{
    /* Keep SWD pins Hi-Z while JTAG is active */
    cfg_input(RX_PIN_SWCLK, true);
    cfg_input(RX_PIN_SWDIO, true);

    /* Configure JTAG lines */
    cfg_output(RX_PIN_JTAG_TCK, 0);
    cfg_output(RX_PIN_JTAG_TMS, 1);
    cfg_output(RX_PIN_JTAG_TDI, 1);
    cfg_output(RX_PIN_JTAG_TRST, 1);
    cfg_input(RX_PIN_JTAG_TDO, true);
}

void dap_gpio_disable_all(void)
{
    cfg_input(RX_PIN_SWCLK, true);
    cfg_input(RX_PIN_SWDIO, true);
    cfg_input(RX_PIN_nRESET, true);
    cfg_input(RX_PIN_JTAG_TCK, true);
    cfg_input(RX_PIN_JTAG_TDI, true);
    cfg_input(RX_PIN_JTAG_TDO, false);
    cfg_input(RX_PIN_JTAG_TMS, true);
    cfg_input(RX_PIN_JTAG_TRST, true);
}

uint8_t dap_gpio_read_swj_pins(uint8_t active_port)
{
    const uint32_t in1 = GPIO.in1.val;
    uint8_t v = 0;
    if (active_port == DAP_PORT_JTAG) {
        if (in1 & DAP_MASK_TCK)  v |= (1U << DAP_SWJ_SWCLK_TCK);
        if (in1 & DAP_MASK_TMS)  v |= (1U << DAP_SWJ_SWDIO_TMS);
        if (in1 & DAP_MASK_TDI)  v |= (1U << DAP_SWJ_TDI);
        if (in1 & DAP_MASK_TDO)  v |= (1U << DAP_SWJ_TDO);
        if (in1 & DAP_MASK_TRST) v |= (1U << DAP_SWJ_nTRST);
    } else {
        if (in1 & DAP_MASK_SWCLK) v |= (1U << DAP_SWJ_SWCLK_TCK);
        if (in1 & DAP_MASK_SWDIO) v |= (1U << DAP_SWJ_SWDIO_TMS);
        if (in1 & DAP_MASK_TDI)   v |= (1U << DAP_SWJ_TDI);
        if (in1 & DAP_MASK_TDO)   v |= (1U << DAP_SWJ_TDO);
        v |= (1U << DAP_SWJ_nTRST);
    }
    if (in1 & DAP_MASK_nRESET) {
        v |= (1U << DAP_SWJ_nRESET);
    }
    return v;
}

void dap_gpio_write_swj_pins(uint8_t active_port, uint8_t value, uint8_t select)
{
    if (active_port == DAP_PORT_JTAG) {
        if (select & (1U << DAP_SWJ_SWCLK_TCK)) {
            GPIO.enable1_w1ts.val = DAP_MASK_TCK;
            if (value & (1U << DAP_SWJ_SWCLK_TCK)) GPIO.out1_w1ts.val = DAP_MASK_TCK;
            else                                   GPIO.out1_w1tc.val = DAP_MASK_TCK;
        }
        if (select & (1U << DAP_SWJ_SWDIO_TMS)) {
            GPIO.enable1_w1ts.val = DAP_MASK_TMS;
            dap_tms_write((value >> DAP_SWJ_SWDIO_TMS) & 1U);
        }
        if (select & (1U << DAP_SWJ_TDI)) {
            GPIO.enable1_w1ts.val = DAP_MASK_TDI;
            dap_tdi_write((value >> DAP_SWJ_TDI) & 1U);
        }
        if (select & (1U << DAP_SWJ_nTRST)) {
            GPIO.enable1_w1ts.val = DAP_MASK_TRST;
            dap_trst_write((value >> DAP_SWJ_nTRST) & 1U);
        }
    } else {
        if (select & (1U << DAP_SWJ_SWCLK_TCK)) {
            GPIO.enable1_w1ts.val = DAP_MASK_SWCLK;
            if (value & (1U << DAP_SWJ_SWCLK_TCK)) dap_swclk_set();
            else                                   dap_swclk_clr();
        }
        if (select & (1U << DAP_SWJ_SWDIO_TMS)) {
            GPIO.enable1_w1ts.val = DAP_MASK_SWDIO;
            dap_swdio_write((value >> DAP_SWJ_SWDIO_TMS) & 1U);
        }
    }

    /* Open-drain style nRESET (shared between SWD and JTAG) */
    if (select & (1U << DAP_SWJ_nRESET)) {
        if ((value & (1U << DAP_SWJ_nRESET)) == 0U) {
            cfg_output(RX_PIN_nRESET, 0);
        } else {
            cfg_input(RX_PIN_nRESET, true);
        }
    }
}

void dap_gpio_reset_target(void)
{
    cfg_output(RX_PIN_nRESET, 0);
    esp_rom_delay_us(20000);
    cfg_input(RX_PIN_nRESET, true);
    esp_rom_delay_us(20000);
}
