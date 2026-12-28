#include "wl_proto.h"

#include <string.h>

#include "esp_crc.h"

uint32_t wl_crc32(const uint8_t *data, size_t len)
{
    if (!data || len == 0U) {
        return 0U;
    }
    return esp_crc32_le(0U, data, (uint32_t)len);
}

static inline void write_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static inline uint16_t read_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline void write_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static inline uint32_t read_le32(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

esp_err_t wl_frame_encode(uint8_t channel, uint8_t flags, uint8_t seq, uint8_t gen,
                          const uint8_t *payload, uint16_t payload_len,
                          uint8_t *out_buf, size_t out_cap, size_t *out_len)
{
    if (!out_buf || !out_len || payload_len > WL_MAX_PAYLOAD_LEN ||
        (payload_len > 0U && !payload)) {
        return ESP_ERR_INVALID_ARG;
    }

    const size_t total = (size_t)WL_OVERHEAD_LEN + payload_len;
    if (total > out_cap || total > WL_MAX_FRAME_LEN) {
        return ESP_ERR_INVALID_SIZE;
    }

    out_buf[0] = WL_MAGIC_0;
    out_buf[1] = WL_MAGIC_1;
    out_buf[2] = WL_PROTO_VER;
    out_buf[3] = channel;
    out_buf[4] = flags;
    out_buf[5] = seq;
    out_buf[6] = gen;
    write_le16(&out_buf[7], payload_len);

    if (payload_len > 0U) {
        memcpy(&out_buf[WL_HDR_LEN], payload, payload_len);
    }

    const uint32_t crc = wl_crc32(out_buf, WL_HDR_LEN + payload_len);
    write_le32(&out_buf[WL_HDR_LEN + payload_len], crc);
    *out_len = total;
    return ESP_OK;
}

esp_err_t wl_frame_decode(const uint8_t *buf, int len, wl_frame_t *out)
{
    if (!buf || !out || len < (int)WL_OVERHEAD_LEN || len > (int)WL_MAX_FRAME_LEN) {
        return ESP_ERR_INVALID_ARG;
    }
    if (buf[0] != WL_MAGIC_0 || buf[1] != WL_MAGIC_1) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (buf[2] != WL_PROTO_VER) {
        return ESP_ERR_INVALID_VERSION;
    }

    const uint16_t payload_len = read_le16(&buf[7]);
    if ((int)(WL_OVERHEAD_LEN + payload_len) != len || payload_len > WL_MAX_PAYLOAD_LEN) {
        return ESP_ERR_INVALID_SIZE;
    }

    const uint32_t expected = read_le32(&buf[WL_HDR_LEN + payload_len]);
    const uint32_t actual = wl_crc32(buf, WL_HDR_LEN + payload_len);
    if (expected != actual) {
        return ESP_ERR_INVALID_CRC;
    }

    out->channel = buf[3];
    out->flags = buf[4];
    out->seq = buf[5];
    out->gen = buf[6];
    out->payload_len = payload_len;
    out->crc = actual;
    out->payload = &buf[WL_HDR_LEN];
    return ESP_OK;
}
