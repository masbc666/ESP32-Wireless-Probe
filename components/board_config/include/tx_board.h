#pragma once
/*
 * Transmitter Hardware Pinout (Single Source of Truth)
 * Schematic: hardware/发射机SCH_Schematic1_2026-12-28.pdf
 * Verified Chip: ESP32-S3 (QFN56 v0.2), 8MB Embedded Flash (Quad), NO PSRAM
 * Verified STA MAC: B4:3A:45:34:22:90 (COM6)
 */

/* Console UART0 (CH343P via CH334F Hub Port 1) */
#define TX_PIN_CONSOLE_TX  43
#define TX_PIN_CONSOLE_RX  44

/* Native USB OTG Device (CherryUSB 1.6.1 via CH334F Hub Port 2)
 * IO19 = D-, IO20 = D+ (hardware fixed, do not remap) */
#define TX_USB_BUS_ID      0

/* I80 8-bit Parallel ST7789 LCD (1.47" 172x320 native, 320x172 landscape)
 * Backlight is hardwired ON via R7(4.7 ohm) to 3V3; no BL GPIO exists. */
#define TX_PIN_LCD_D0      35
#define TX_PIN_LCD_D1      36
#define TX_PIN_LCD_D2      37
#define TX_PIN_LCD_D3      38
#define TX_PIN_LCD_D4      39
#define TX_PIN_LCD_D5      40
#define TX_PIN_LCD_D6      41
#define TX_PIN_LCD_D7      42

#define TX_PIN_LCD_RST     10
#define TX_PIN_LCD_WR      11
#define TX_PIN_LCD_RS      12
#define TX_PIN_LCD_CS      13
#define TX_PIN_LCD_TE      21

#define TX_LCD_NATIVE_W    172
#define TX_LCD_NATIVE_H    320
#define TX_LCD_H_RES       320
#define TX_LCD_V_RES       172
#define TX_LCD_GAP_X       0
#define TX_LCD_GAP_Y       34
#define TX_LCD_PCLK_HZ     (20 * 1000 * 1000)

/* Capacitive Touch CST816D (I2C 400kHz, external 4.7k pull-ups) */
#define TX_PIN_TOUCH_INT   14
#define TX_PIN_TOUCH_RST   15
#define TX_PIN_TOUCH_SDA   16
#define TX_PIN_TOUCH_SCL   17
#define TX_TOUCH_I2C_PORT  0
#define TX_TOUCH_I2C_ADDR  0x15
#define TX_TOUCH_I2C_HZ    400000
#define TX_TOUCH_RELEASE_TIMEOUT_MS 120
