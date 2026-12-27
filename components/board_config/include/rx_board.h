#pragma once
/*
 * Receiver Hardware Pinout (Single Source of Truth)
 * Schematic: hardware/接收机SCH_Schematic2_2026-12-28.pdf
 * Verified Chip: ESP32-S3 (QFN56 v0.2), 8MB Embedded Flash (Quad), NO PSRAM
 * Verified STA MAC: B4:3A:45:BA:22:C4 (COM5)
 */

/* Console UART0 (CH343P via USB1 Type-C) */
#define RX_PIN_CONSOLE_TX  43
#define RX_PIN_CONSOLE_RX  44

/* Native USB OTG Host (USB2 USB-A Female "USB ISP")
 * IO19 = D-, IO20 = D+ (hardware fixed, do not remap) */

/* Target Debug Header H2 (all signals BAV99DW clamped to 3V3/GND)
 * NOTE: ALL debug GPIOs are >= 32 (ESP32-S3 GPIO Bank 1).
 * CRITICAL: IO39..42 default to internal ESP32-S3 JTAG; must be detached via gpio_reset_pin(). */

/* SWD Group (H2 pin 10, 11, 12) */
#define RX_PIN_SWDIO       33
#define RX_PIN_SWCLK       34
#define RX_PIN_nRESET      48

/* JTAG Group (H2 pin 4, 5, 6, 7, 8; nRESET shared with IO48) */
#define RX_PIN_JTAG_TCK    38
#define RX_PIN_JTAG_TDI    39
#define RX_PIN_JTAG_TDO    40
#define RX_PIN_JTAG_TMS    41
#define RX_PIN_JTAG_TRST   42
