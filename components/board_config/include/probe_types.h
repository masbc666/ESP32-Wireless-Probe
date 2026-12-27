#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Operating mode of the wireless probe (mutually exclusive USB identities).
 */
typedef enum {
    PROBE_MODE_DAP = 0,     /*!< CMSIS-DAP v2 (SWD + JTAG), WinUSB 0x0D28:0x0204 */
    PROBE_MODE_USB_ISP = 1, /*!< USB Host Serial Passthrough, CDC-ACM 0x303A:0x8301 */
} probe_mode_t;

/**
 * @brief Serial line coding parameters synchronized across wireless CDC link.
 */
typedef struct __attribute__((packed)) {
    uint32_t baud_rate;
    uint8_t stop_bits;   /*!< 0=1 bit, 1=1.5 bits, 2=2 bits */
    uint8_t parity;      /*!< 0=none, 1=odd, 2=even, 3=mark, 4=space */
    uint8_t data_bits;   /*!< 5, 6, 7, 8 */
} probe_line_coding_t;

/**
 * @brief Serial modem control line state (DTR/RTS) synchronized to target USB bridge.
 */
typedef struct __attribute__((packed)) {
    uint8_t dtr;
    uint8_t rts;
} probe_line_state_t;

/**
 * @brief Target USB device status reported by Receiver to Transmitter over CH_SYS.
 */
typedef struct __attribute__((packed)) {
    uint8_t connected;
    uint8_t driver_type; /*!< 0=none, 1=CDC-ACM, 2=CH34x, 3=CP210x, 4=FTDI */
    uint16_t vid;
    uint16_t pid;
    char label[12];      /*!< Short human-readable name e.g. "ESP-USB", "CH343" */
} probe_usb_target_info_t;

#define PROBE_USB_DRV_NONE   0U
#define PROBE_USB_DRV_CDC    1U
#define PROBE_USB_DRV_CH34X  2U
#define PROBE_USB_DRV_CP210X 3U
#define PROBE_USB_DRV_FTDI   4U

#ifdef __cplusplus
}
#endif
