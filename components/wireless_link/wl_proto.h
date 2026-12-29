#pragma once

#include <stdint.h>

#include "esp_err.h"
#include "esp_now.h"
#include "wireless_link.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WL_MAGIC_0            0x57U /* 'W' */
#define WL_MAGIC_1            0x50U /* 'P' */
#define WL_PROTO_VER          0x03U

#define WL_HDR_LEN            9U
#define WL_CRC_LEN            4U
#define WL_OVERHEAD_LEN       (WL_HDR_LEN + WL_CRC_LEN)
#define WL_MAX_FRAME_LEN      (WL_OVERHEAD_LEN + WL_MAX_PAYLOAD_LEN)

_Static_assert(WL_MAX_FRAME_LEN <= ESP_NOW_MAX_DATA_LEN_V2,
               "Wireless frame exceeds ESP-NOW v2 max payload length");

/* Logical Channels */
#define WL_CH_SYS             0x01U
#define WL_CH_DAP             0x02U
#define WL_CH_CDC_DATA        0x03U
#define WL_CH_CDC_CTRL        0x04U
#define WL_CH_ACK             0x10U

/* Frame Flags */
#define WL_FLAG_ABORT_FAST    (1U << 0)
#define WL_FLAG_REQ_ACK       (1U << 1)
#define WL_FLAG_IS_RESP       (1U << 2)
#define WL_FLAG_DAP_QUEUE     (1U << 3)
#define WL_FLAG_CDC_SYN       (1U << 4)

/* ACK Codes (CH_ACK payload[0] = code, payload[1] = acked_channel, payload[2] = credits) */
#define WL_ACK_OK             0x00U
#define WL_ACK_NACK_CRC       0x01U
#define WL_ACK_NACK_FRAME     0x02U
#define WL_ACK_NACK_BUSY      0x03U
#define WL_ACK_NACK_VERSION   0x04U

/* CH_SYS message subtypes (payload[0]) */
#define WL_SYS_PING           0x01U
#define WL_SYS_PONG           0x02U
#define WL_SYS_SET_MODE       0x03U
#define WL_SYS_TARGET_STATUS  0x04U
#define WL_SYS_CDC_CREDIT     0x05U
#define WL_SYS_SET_DAP_CLK    0x06U

#define WL_SYS_FLAG_DAP_FAST_CLK (1U << 0)
#define WL_SYS_FLAG_PKT_SHIFT    1U
#define WL_SYS_FLAG_PKT_MASK     (0x03U << WL_SYS_FLAG_PKT_SHIFT) /* 0=1024, 1=64, 2=256 */
#define WL_SYS_FLAG_BOOT_SHIFT   4U
#define WL_SYS_FLAG_BOOT_MASK    (0x0FU << WL_SYS_FLAG_BOOT_SHIFT) /* non-zero 1..15 boot id */

typedef struct {
    uint8_t channel;
    uint8_t flags;
    uint8_t seq;
    uint8_t gen;
    uint16_t payload_len;
    uint32_t crc;
    const uint8_t *payload;
} wl_frame_t;

typedef struct __attribute__((packed)) {
    uint8_t subtype;
    uint8_t mode;
    uint8_t credits;
    uint8_t flags;
    probe_usb_target_info_t target;
} wl_sys_hb_t;

typedef struct __attribute__((packed)) {
    uint8_t code;
    uint8_t acked_ch;
    uint8_t credits;
} wl_ack_payload_t;

uint32_t wl_crc32(const uint8_t *data, size_t len);

esp_err_t wl_frame_encode(uint8_t channel, uint8_t flags, uint8_t seq, uint8_t gen,
                          const uint8_t *payload, uint16_t payload_len,
                          uint8_t *out_buf, size_t out_cap, size_t *out_len);

esp_err_t wl_frame_decode(const uint8_t *buf, int len, wl_frame_t *out);

#ifdef __cplusplus
}
#endif
