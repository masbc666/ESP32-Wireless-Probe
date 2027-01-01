#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DAP_FW_VERSION              "3.3.0-wp"
#define DAP_VENDOR_NAME             "ESPWirelessProbe"
#define DAP_PRODUCT_NAME            "ESPWirelessProbe CMSIS-DAP & JTAG"

#define DAP_PACKET_SIZE             1024U
#define DAP_USB_EP_MPS              64U
#define DAP_PACKET_QUEUE_COUNT      8U
#define DAP_DEFAULT_SWJ_CLOCK_HZ    1000000U
#define DAP_TIMESTAMP_CLOCK_HZ      1000000U

/* CMSIS-DAP Command IDs */
#define ID_DAP_Info                 0x00U
#define ID_DAP_HostStatus           0x01U
#define ID_DAP_Connect              0x02U
#define ID_DAP_Disconnect           0x03U
#define ID_DAP_TransferConfigure    0x04U
#define ID_DAP_Transfer             0x05U
#define ID_DAP_TransferBlock        0x06U
#define ID_DAP_TransferAbort        0x07U
#define ID_DAP_WriteABORT           0x08U
#define ID_DAP_Delay                0x09U
#define ID_DAP_ResetTarget          0x0AU
#define ID_DAP_SWJ_Pins             0x10U
#define ID_DAP_SWJ_Clock            0x11U
#define ID_DAP_SWJ_Sequence         0x12U
#define ID_DAP_SWD_Configure        0x13U
#define ID_DAP_JTAG_Sequence        0x14U
#define ID_DAP_JTAG_Configure       0x15U
#define ID_DAP_JTAG_IDCODE          0x16U
#define ID_DAP_SWD_Sequence         0x1DU
#define ID_DAP_QueueCommands        0x7EU
#define ID_DAP_ExecuteCommands      0x7FU
#define ID_DAP_Invalid              0xFFU

/* Status Codes */
#define DAP_OK                      0x00U
#define DAP_ERROR                   0xFFU

/* DAP_Info IDs */
#define DAP_ID_VENDOR               0x01U
#define DAP_ID_PRODUCT              0x02U
#define DAP_ID_SER_NUM              0x03U
#define DAP_ID_DAP_FW_VER           0x04U
#define DAP_ID_DEVICE_VENDOR        0x05U
#define DAP_ID_DEVICE_NAME          0x06U
#define DAP_ID_CAPABILITIES         0xF0U
#define DAP_ID_TIMESTAMP_CLOCK      0xF1U
#define DAP_ID_PACKET_COUNT         0xFEU
#define DAP_ID_PACKET_SIZE          0xFFU

/* Debug Port Modes */
#define DAP_PORT_AUTODETECT         0U
#define DAP_PORT_DISABLED           0U
#define DAP_PORT_SWD                1U
#define DAP_PORT_JTAG               2U

/* Capabilities byte 0 */
#define DAP_CAP_SWD                 (1U << 0)
#define DAP_CAP_JTAG                (1U << 1)
#define DAP_CAP_ATOMIC_COMMANDS     (1U << 4)

/* DAP_SWJ_Pins bit positions */
#define DAP_SWJ_SWCLK_TCK           0U
#define DAP_SWJ_SWDIO_TMS           1U
#define DAP_SWJ_TDI                 2U
#define DAP_SWJ_TDO                 3U
#define DAP_SWJ_nTRST               5U
#define DAP_SWJ_nRESET              7U

/* DAP_Transfer request flags */
#define DAP_TRANSFER_APnDP          (1U << 0)
#define DAP_TRANSFER_RnW            (1U << 1)
#define DAP_TRANSFER_A2             (1U << 2)
#define DAP_TRANSFER_A3             (1U << 3)
#define DAP_TRANSFER_MATCH_VALUE    (1U << 4)
#define DAP_TRANSFER_MATCH_MASK     (1U << 5)
#define DAP_TRANSFER_TIMESTAMP      (1U << 7)

/* DAP_Transfer response flags */
#define DAP_TRANSFER_OK             (1U << 0)
#define DAP_TRANSFER_WAIT           (1U << 1)
#define DAP_TRANSFER_FAULT          (1U << 2)
#define DAP_TRANSFER_ERROR          (1U << 3)
#define DAP_TRANSFER_MISMATCH       (1U << 4)

/* DP Registers */
#define DP_ABORT                    0x00U
#define DP_CTRL_STAT                0x04U
#define DP_SELECT                   0x08U
#define DP_RDBUFF                   0x0CU

/* Sequence info masks */
#define SWD_SEQUENCE_CLK            0x3FU
#define SWD_SEQUENCE_DIN            0x80U

#define JTAG_SEQUENCE_TCK           0x3FU
#define JTAG_SEQUENCE_TMS           0x40U
#define JTAG_SEQUENCE_TDO           0x80U

#define JTAG_DEV_COUNT_MAX          8U

/* JTAG-DP Instruction Register values (4-bit ARM standard) */
#define JTAG_DP_IR_ABORT            0x08U
#define JTAG_DP_IR_DPACC            0x0AU
#define JTAG_DP_IR_APACC            0x0BU
#define JTAG_DP_IR_IDCODE           0x0EU
#define JTAG_DP_IR_BYPASS           0x0FU

typedef struct {
    uint16_t retry_count;
    uint16_t match_retry;
    uint8_t idle_cycles;
    uint8_t turnaround_cycles;
    bool always_generate_data_phase;
    uint32_t match_mask;
} dap_transfer_config_t;

_Static_assert(DAP_USB_EP_MPS == 64U, "FS bulk MPS must be 64");
_Static_assert(DAP_PACKET_SIZE >= 64U && DAP_PACKET_SIZE <= 1024U, "DAP packet size out of range");

#ifdef __cplusplus
}
#endif
