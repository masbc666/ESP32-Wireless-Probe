#include "wireless_link.h"
#include "../connection_config.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "wl_proto.h"

static const char *TAG = "wl";

_Static_assert(ESPNOW_CHANNEL >= 1 && ESPNOW_CHANNEL <= 14, "ESPNOW_CHANNEL must be in 1..14");
#if ENABLE_ENCRYPTION
_Static_assert(sizeof(ENCRYPTION_KEY) - 1U == ESP_NOW_KEY_LEN, "ENCRYPTION_KEY must be exactly 16 bytes for AES-128");
#endif

#define WL_ONLINE_TIMEOUT_US      3500000LL
#define WL_DAP_RESP_RETRY_MS      220U
#define WL_DAP_RETRY_MAX          12U
#define WL_CDC_RTO_MAX_MS         380U
#define WL_CDC_WIN_SIZE           4U
#define WL_CDC_RETRY_MAX          24U
#define WL_SYS_ACK_TIMEOUT_MS     120U
#define WL_SYS_RETRY_MAX          8U

/* 5-tier ESP-NOW PHY adaptive rate control with hysteresis:
 *   tier 0 (1M-11b) <-> 1 (6M-11g) <-> 2 (MCS2-19.5M) <-> 3 (MCS5-52M) <-> 4 (MCS7-72M).
 * Step down after WL_RATE_DOWN_RETRIES consecutive retries/bursts;
 * step up only after WL_RATE_UP_OK_COUNT consecutive OKs with RSSI > -68 dBm. */
#define WL_RATE_TIER_DEFAULT      4U
#define WL_RATE_TIER_COUNT        5U
#define WL_RATE_DOWN_RETRIES      3U
#define WL_RATE_UP_OK_COUNT       32U
#define WL_RATE_UP_RSSI_MIN       (-68)

typedef struct {
    wifi_phy_mode_t phymode;
    wifi_phy_rate_t rate;
    const char *name;
} wl_rate_entry_t;

static const wl_rate_entry_t s_rate_table[WL_RATE_TIER_COUNT] = {
    { WIFI_PHY_MODE_11B,  WIFI_PHY_RATE_1M_L,     "1M-11b"     },
    { WIFI_PHY_MODE_11G,  WIFI_PHY_RATE_6M,       "6M-11g"     },
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS2_LGI, "MCS2-19.5M" },
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS5_LGI, "MCS5-52M"   },
    { WIFI_PHY_MODE_HT20, WIFI_PHY_RATE_MCS7_SGI, "MCS7-72M"   },
};

#define WL_DAP_RX_POOL_SIZE       8U
#define WL_DAP_HIST_SIZE          8U
#define WL_DAP_RESEND_SENTINEL    0xFFU
#define WL_ACK_QUEUE_DEPTH        8U
#define WL_CDC_ACK_QUEUE_DEPTH    12U

typedef struct {
    uint8_t seq;
    uint16_t payload_len;
    TickType_t sent_tick;
    uint8_t retries;
    uint8_t ack_requested;
    uint8_t busy_backpressure;
    uint8_t payload[WL_MAX_PAYLOAD_LEN];
} wl_cdc_slot_t;

typedef struct {
    uint8_t seq;
    uint8_t gen;
    uint8_t flags;
    uint16_t len;
    uint8_t data[WL_MAX_PAYLOAD_LEN];
} wl_dap_pkt_t;

typedef struct {
    uint8_t code;
    uint8_t acked_ch;
    uint8_t seq;
    uint8_t gen;
    uint8_t credits;
} wl_ack_item_t;

static wl_role_t s_role;
static wl_callbacks_t s_cbs;
static bool s_initialized;
static uint8_t s_local_mac[ESP_NOW_ETH_ALEN];
static uint8_t s_peer_mac[ESP_NOW_ETH_ALEN];
static volatile int8_t s_last_rssi = -127;
static volatile int64_t s_last_rx_us;
static volatile uint8_t s_peer_cdc_credits = 8U;
static volatile uint8_t s_rate_tier = WL_RATE_TIER_DEFAULT;
static uint16_t s_consec_retry;
static uint16_t s_consec_ok;
static volatile uint32_t s_send_cb_ok;
static volatile uint32_t s_send_cb_fail;
static uint32_t s_seen_cb_ok;
static uint32_t s_seen_cb_fail;
static volatile bool s_local_dap_fast_clk = true;
static volatile uint16_t s_local_dap_pkt_size = 1024U;
#define WL_RTC_BOOT_MAGIC         0x574C4254U
RTC_NOINIT_ATTR static uint32_t s_rtc_boot_magic;
RTC_NOINIT_ATTR static uint8_t s_rtc_boot_seq;

static uint8_t s_local_boot_id = 1U;
static volatile uint8_t s_peer_boot_id;
static wl_stats_t s_stats;
static bool (*s_abort_poll)(void);

static QueueHandle_t s_dap_rx_q;
static QueueHandle_t s_dap_rx_free_q;
static QueueHandle_t s_sys_ack_q;
static QueueHandle_t s_dap_ack_q;
static QueueHandle_t s_cdc_ctrl_ack_q;
static QueueHandle_t s_cdc_ack_q;
static SemaphoreHandle_t s_dap_tx_mux;
static SemaphoreHandle_t s_cdc_tx_mux;
static SemaphoreHandle_t s_sys_tx_mux;
static SemaphoreHandle_t s_rate_mux;
static TaskHandle_t s_dap_rx_notify_task;

static wl_dap_pkt_t s_dap_rx_pool[WL_DAP_RX_POOL_SIZE];

static uint8_t s_dap_tx_seq;
static uint8_t s_cdc_tx_seq;
static uint8_t s_cdc_tx_gen;
static bool s_cdc_tx_session_synced;
static uint8_t s_cdc_ctrl_tx_seq;
static uint8_t s_sys_tx_seq;

static wl_cdc_slot_t s_cdc_win[WL_CDC_WIN_SIZE];
static uint8_t s_cdc_win_count;

/* Receiver-side 8-slot DAP duplicate guard & response cache */
typedef struct {
    bool valid;
    bool resp_ready;
    uint8_t seq;
    uint8_t gen;
    uint16_t req_len;
    uint32_t req_crc;
    uint16_t resp_len;
    uint8_t resp_buf[1024];
} wl_dap_hist_t;

static portMUX_TYPE s_guard_mux = portMUX_INITIALIZER_UNLOCKED;
static wl_dap_hist_t s_dap_hist[WL_DAP_HIST_SIZE];
static uint8_t s_dap_hist_next;
static volatile uint8_t s_dap_resend_mask;
static volatile bool s_dap_resend_queued;

/* Independent CDC RX ordered filter (Go-Back-N with session gen resync) */
static bool s_cdc_rx_valid;
static uint8_t s_cdc_rx_gen;
static uint8_t s_cdc_rx_expect_seq;
static bool s_cdc_rx_last_syn_valid;
static uint8_t s_cdc_rx_last_syn_gen;
static uint8_t s_cdc_rx_last_syn_seq;
static bool s_cdc_ctrl_rx_valid;
static uint8_t s_cdc_ctrl_rx_last_gen;
static uint8_t s_cdc_ctrl_rx_last_seq;

/* Shared static TX frame buffers (serialized by per-channel mutexes) */
static uint8_t s_dap_tx_frame[WL_MAX_FRAME_LEN];
static uint8_t s_cdc_tx_frame[WL_MAX_FRAME_LEN];
static uint8_t s_sys_tx_frame[WL_MAX_FRAME_LEN];

static bool parse_mac_str(const char *str, uint8_t out[6])
{
    if (!str) {
        return false;
    }
    unsigned int b[6];
    if (sscanf(str, "%x:%x:%x:%x:%x:%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6) {
        return false;
    }
    for (int i = 0; i < 6; i++) {
        out[i] = (uint8_t)b[i];
    }
    return true;
}

static bool mac_valid(const uint8_t mac[6])
{
    bool all0 = true, allf = true;
    for (int i = 0; i < 6; i++) {
        if (mac[i] != 0x00U) all0 = false;
        if (mac[i] != 0xFFU) allf = false;
    }
    return !all0 && !allf;
}

static void send_ack_nonblock(uint8_t code, uint8_t acked_ch, uint8_t seq, uint8_t gen)
{
    uint8_t credits = 8U;
    if (s_cbs.get_cdc_credits) {
        credits = s_cbs.get_cdc_credits();
    }
    wl_ack_payload_t ap = {
        .code = code,
        .acked_ch = acked_ch,
        .credits = credits,
    };
    uint8_t frame[WL_OVERHEAD_LEN + sizeof(ap)];
    size_t flen = 0;
    if (wl_frame_encode(WL_CH_ACK, 0U, seq, gen, (const uint8_t *)&ap, sizeof(ap),
                        frame, sizeof(frame), &flen) == ESP_OK) {
        (void)esp_now_send(s_peer_mac, frame, flen);
    }
}

static void apply_peer_rate(uint8_t tier)
{
    if (tier >= WL_RATE_TIER_COUNT) {
        tier = WL_RATE_TIER_COUNT - 1U;
    }
    esp_now_rate_config_t rcfg = {
        .phymode = s_rate_table[tier].phymode,
        .rate = s_rate_table[tier].rate,
        .ersu = false,
        .dcm = false,
    };
    const esp_err_t err = esp_now_set_peer_rate_config(s_peer_mac, &rcfg);
    if (err == ESP_OK) {
        s_rate_tier = tier;
        ESP_LOGI(TAG, "ESP-NOW PHY rate -> tier %u (%s)", (unsigned)tier, s_rate_table[tier].name);
    } else {
        ESP_LOGW(TAG, "esp_now_set_peer_rate_config(tier=%u %s) failed: %s",
                 (unsigned)tier, s_rate_table[tier].name, esp_err_to_name(err));
    }
}

static void wl_rate_on_ok_locked(void)
{
    s_consec_retry = 0U;
    if (s_rate_tier + 1U < WL_RATE_TIER_COUNT && s_last_rssi > WL_RATE_UP_RSSI_MIN) {
        if (++s_consec_ok >= WL_RATE_UP_OK_COUNT) {
            s_consec_ok = 0U;
            apply_peer_rate((uint8_t)(s_rate_tier + 1U));
        }
    } else {
        s_consec_ok = 0U;
    }
}

static void wl_rate_on_retry_locked(void)
{
    s_consec_ok = 0U;
    if (s_rate_tier > 0U && ++s_consec_retry >= WL_RATE_DOWN_RETRIES) {
        s_consec_retry = 0U;
        apply_peer_rate((uint8_t)(s_rate_tier - 1U));
    }
}

static void wl_rate_on_ok(void)
{
    if (!s_rate_mux) {
        return;
    }
    xSemaphoreTake(s_rate_mux, portMAX_DELAY);
    wl_rate_on_ok_locked();
    xSemaphoreGive(s_rate_mux);
}

static void wl_rate_on_retry(void)
{
    if (!s_rate_mux) {
        return;
    }
    xSemaphoreTake(s_rate_mux, portMAX_DELAY);
    wl_rate_on_retry_locked();
    xSemaphoreGive(s_rate_mux);
}

static void wl_rate_sync_dap_cb(bool sync_ok)
{
    if (!s_rate_mux) {
        return;
    }
    xSemaphoreTake(s_rate_mux, portMAX_DELAY);
    const uint32_t ok_now = s_send_cb_ok;
    const uint32_t fail_now = s_send_cb_fail;
    const uint32_t dok = ok_now - s_seen_cb_ok;
    const uint32_t df = fail_now - s_seen_cb_fail;
    s_seen_cb_ok = ok_now;
    s_seen_cb_fail = fail_now;

    if (df > 0U) {
        const uint32_t steps = (df > WL_RATE_DOWN_RETRIES) ? WL_RATE_DOWN_RETRIES : df;
        for (uint32_t i = 0; i < steps; i++) {
            wl_rate_on_retry_locked();
        }
    } else if (sync_ok && dok > 0U) {
        const uint32_t steps = (dok > 4U) ? 4U : dok;
        for (uint32_t i = 0; i < steps; i++) {
            wl_rate_on_ok_locked();
        }
    }
    xSemaphoreGive(s_rate_mux);
}

static esp_err_t send_espnow_task_retry(const uint8_t *frame, size_t len)
{
    esp_err_t ret = ESP_FAIL;
    for (int i = 0; i < 4; i++) {
        ret = esp_now_send(s_peer_mac, frame, len);
        if (ret == ESP_OK) {
            return ESP_OK;
        }
        if (ret == ESP_ERR_ESPNOW_NO_MEM) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        break;
    }
    return ret;
}

static QueueHandle_t ack_queue_for(uint8_t ch)
{
    switch (ch) {
    case WL_CH_SYS:      return s_sys_ack_q;
    case WL_CH_DAP:      return s_dap_ack_q;
    case WL_CH_CDC_CTRL: return s_cdc_ctrl_ack_q;
    case WL_CH_CDC_DATA: return s_cdc_ack_q;
    default:             return NULL;
    }
}

static void flush_ack_for(uint8_t ch)
{
    /* Drain stale ACKs on this channel's dedicated queue before stop-and-wait send */
    QueueHandle_t q = ack_queue_for(ch);
    if (!q) {
        return;
    }
    wl_ack_item_t tmp;
    while (xQueueReceive(q, &tmp, 0) == pdTRUE) {
    }
}

static esp_err_t wait_ack(uint8_t expected_ch, uint8_t expected_seq, uint8_t expected_gen,
                          uint32_t timeout_ms, uint8_t *credits_out)
{
    QueueHandle_t q = ack_queue_for(expected_ch);
    if (!q) {
        return ESP_ERR_INVALID_ARG;
    }
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    for (;;) {
        const TickType_t now = xTaskGetTickCount();
        const int32_t rem = (int32_t)(deadline - now);
        if (rem <= 0) {
            return ESP_ERR_TIMEOUT;
        }
        wl_ack_item_t item;
        if (xQueueReceive(q, &item, (TickType_t)rem) != pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }
        if (item.acked_ch != expected_ch || item.seq != expected_seq || item.gen != expected_gen) {
            continue;
        }
        if (credits_out) {
            *credits_out = item.credits;
        }
        s_peer_cdc_credits = item.credits;
        switch (item.code) {
        case WL_ACK_OK:           return ESP_OK;
        case WL_ACK_NACK_CRC:     return ESP_ERR_INVALID_CRC;
        case WL_ACK_NACK_BUSY:    return ESP_ERR_NO_MEM;
        case WL_ACK_NACK_VERSION: return ESP_ERR_INVALID_VERSION;
        default:                  return ESP_ERR_INVALID_RESPONSE;
        }
    }
}

static void handle_rx_sys(const wl_frame_t *f)
{
    if (f->payload_len < 1U) {
        return;
    }
    const uint8_t subtype = f->payload[0];
    if (subtype == WL_SYS_PING || subtype == WL_SYS_PONG) {
        if (f->payload_len >= sizeof(wl_sys_hb_t)) {
            const wl_sys_hb_t *hb = (const wl_sys_hb_t *)f->payload;
            s_peer_cdc_credits = hb->credits;
            const uint8_t peer_boot = (uint8_t)((hb->flags & WL_SYS_FLAG_BOOT_MASK) >> WL_SYS_FLAG_BOOT_SHIFT);
            if (peer_boot != 0U) {
                s_peer_boot_id = peer_boot;
            }
            if (s_role == WL_ROLE_TRANSMITTER && subtype == WL_SYS_PONG && s_cbs.on_sys_target_status) {
                s_cbs.on_sys_target_status(&hb->target);
            }
            if (s_role == WL_ROLE_RECEIVER && subtype == WL_SYS_PING) {
                if (s_cbs.on_sys_mode) {
                    s_cbs.on_sys_mode((probe_mode_t)hb->mode);
                }
                if (s_cbs.on_sys_dap_fast_clk) {
                    s_cbs.on_sys_dap_fast_clk((hb->flags & WL_SYS_FLAG_DAP_FAST_CLK) != 0U);
                }
                if (s_cbs.on_sys_dap_pkt_size) {
                    const uint8_t pcode = (uint8_t)((hb->flags & WL_SYS_FLAG_PKT_MASK) >> WL_SYS_FLAG_PKT_SHIFT);
                    const uint16_t psz = (pcode == 1U) ? 64U : (pcode == 2U) ? 256U : 1024U;
                    s_cbs.on_sys_dap_pkt_size(psz);
                }
                if (f->flags & WL_FLAG_REQ_ACK) {
                    send_ack_nonblock(WL_ACK_OK, WL_CH_SYS, f->seq, f->gen);
                }
            }
        }
        return;
    }
    if (subtype == WL_SYS_SET_MODE && f->payload_len >= 2U) {
        if (s_cbs.on_sys_mode) {
            s_cbs.on_sys_mode((probe_mode_t)f->payload[1]);
        }
        if (f->flags & WL_FLAG_REQ_ACK) {
            send_ack_nonblock(WL_ACK_OK, WL_CH_SYS, f->seq, f->gen);
        }
        return;
    }
    if (subtype == WL_SYS_SET_DAP_CLK && f->payload_len >= 2U) {
        if (s_cbs.on_sys_dap_fast_clk) {
            s_cbs.on_sys_dap_fast_clk(f->payload[1] != 0U);
        }
        if (f->flags & WL_FLAG_REQ_ACK) {
            send_ack_nonblock(WL_ACK_OK, WL_CH_SYS, f->seq, f->gen);
        }
        return;
    }
    if (subtype == WL_SYS_TARGET_STATUS && f->payload_len >= (1U + sizeof(probe_usb_target_info_t))) {
        probe_usb_target_info_t info;
        memcpy(&info, &f->payload[1], sizeof(info));
        if (s_cbs.on_sys_target_status) {
            s_cbs.on_sys_target_status(&info);
        }
        return;
    }
    if (subtype == WL_SYS_CDC_CREDIT && f->payload_len >= 2U) {
        s_peer_cdc_credits = f->payload[1];
        return;
    }
}

static void handle_rx_dap(const wl_frame_t *f)
{
    /* Fast-path abort bypasses queue completely */
    if (f->flags & WL_FLAG_ABORT_FAST) {
        if (s_cbs.on_dap_abort) {
            s_cbs.on_dap_abort();
        }
        if (f->flags & WL_FLAG_REQ_ACK) {
            send_ack_nonblock(WL_ACK_OK, WL_CH_DAP, f->seq, f->gen);
        }
        return;
    }

    uint32_t req_crc = 0U;
    if (s_role == WL_ROLE_RECEIVER && !(f->flags & WL_FLAG_IS_RESP)) {
        /* Use payload-only CRC so resends without WL_FLAG_REQ_ACK still match s_dap_hist */
        req_crc = wl_crc32(f->payload, f->payload_len);
        int dup_slot = -1;
        bool need_wake = false;
        portENTER_CRITICAL(&s_guard_mux);
        for (int i = 0; i < (int)WL_DAP_HIST_SIZE; i++) {
            if (s_dap_hist[i].valid &&
                s_dap_hist[i].seq == f->seq &&
                s_dap_hist[i].gen == f->gen &&
                s_dap_hist[i].req_len == f->payload_len &&
                s_dap_hist[i].req_crc == req_crc) {
                dup_slot = i;
                break;
            }
        }
        if (dup_slot >= 0 && s_dap_hist[dup_slot].resp_ready) {
            s_dap_resend_mask |= (uint8_t)(1U << dup_slot);
            if (!s_dap_resend_queued) {
                s_dap_resend_queued = true;
                need_wake = true;
            }
        }
        portEXIT_CRITICAL(&s_guard_mux);

        if (need_wake) {
            const uint8_t sentinel = WL_DAP_RESEND_SENTINEL;
            if (xQueueSend(s_dap_rx_q, &sentinel, 0) != pdTRUE) {
                portENTER_CRITICAL(&s_guard_mux);
                s_dap_resend_queued = false;
                portEXIT_CRITICAL(&s_guard_mux);
            }
        }

        if (dup_slot >= 0) {
            s_stats.rx_drop_dup++;
            if (f->flags & WL_FLAG_REQ_ACK) {
                send_ack_nonblock(WL_ACK_OK, WL_CH_DAP, f->seq, f->gen);
            }
            return;
        }
    }

    uint8_t idx = 0U;
    if (xQueueReceive(s_dap_rx_free_q, &idx, 0) != pdTRUE) {
        if (f->flags & WL_FLAG_REQ_ACK) {
            send_ack_nonblock(WL_ACK_NACK_BUSY, WL_CH_DAP, f->seq, f->gen);
        }
        return;
    }

    wl_dap_pkt_t *pkt = &s_dap_rx_pool[idx];
    pkt->seq = f->seq;
    pkt->gen = f->gen;
    pkt->flags = f->flags;
    pkt->len = f->payload_len;
    if (f->payload_len > 0U) {
        memcpy(pkt->data, f->payload, f->payload_len);
    }

    if (xQueueSend(s_dap_rx_q, &idx, 0) == pdTRUE) {
        if (s_role == WL_ROLE_RECEIVER && !(f->flags & WL_FLAG_IS_RESP)) {
            portENTER_CRITICAL(&s_guard_mux);
            wl_dap_hist_t *h = &s_dap_hist[s_dap_hist_next];
            s_dap_hist_next = (uint8_t)((s_dap_hist_next + 1U) & (WL_DAP_HIST_SIZE - 1U));
            h->valid = true;
            h->resp_ready = false;
            h->seq = f->seq;
            h->gen = f->gen;
            h->req_len = f->payload_len;
            h->req_crc = req_crc;
            h->resp_len = 0U;
            portEXIT_CRITICAL(&s_guard_mux);
        }
        if (f->flags & WL_FLAG_REQ_ACK) {
            send_ack_nonblock(WL_ACK_OK, WL_CH_DAP, f->seq, f->gen);
        }
        if (s_role == WL_ROLE_TRANSMITTER && s_dap_rx_notify_task) {
            xTaskNotifyGive(s_dap_rx_notify_task);
        }
    } else {
        (void)xQueueSend(s_dap_rx_free_q, &idx, 0);
        if (f->flags & WL_FLAG_REQ_ACK) {
            send_ack_nonblock(WL_ACK_NACK_BUSY, WL_CH_DAP, f->seq, f->gen);
        }
    }
}

static void handle_rx_cdc_data(const wl_frame_t *f)
{
    const bool is_syn = (f->flags & WL_FLAG_CDC_SYN) != 0U;
    const bool dup_syn = is_syn && s_cdc_rx_valid && s_cdc_rx_last_syn_valid &&
                         f->gen == s_cdc_rx_last_syn_gen &&
                         f->seq == s_cdc_rx_last_syn_seq &&
                         s_cdc_rx_expect_seq == (uint8_t)(f->seq + 1U);
    const bool new_session = (!s_cdc_rx_valid || f->gen != s_cdc_rx_gen || (is_syn && !dup_syn));
    if (!new_session && f->seq != s_cdc_rx_expect_seq) {
        /* Duplicate or out-of-order — drop and send cumulative ACK for last accepted */
        s_stats.rx_drop_dup++;
        send_ack_nonblock(WL_ACK_OK, WL_CH_CDC_DATA,
                          (uint8_t)(s_cdc_rx_expect_seq - 1U), s_cdc_rx_gen);
        return;
    }

    bool accepted = true;
    uint8_t credits = 8U;
    if (s_cbs.on_cdc_data) {
        accepted = s_cbs.on_cdc_data(f->payload, f->payload_len, &credits);
    }
    if (!accepted) {
        /* Receiver buffer full: do not advance expect_seq, return NACK_BUSY with credits */
        wl_ack_payload_t ap = {
            .code = WL_ACK_NACK_BUSY,
            .acked_ch = WL_CH_CDC_DATA,
            .credits = credits,
        };
        uint8_t frame[WL_OVERHEAD_LEN + sizeof(ap)];
        size_t flen = 0;
        if (wl_frame_encode(WL_CH_ACK, 0U, f->seq, f->gen, (const uint8_t *)&ap, sizeof(ap),
                            frame, sizeof(frame), &flen) == ESP_OK) {
            (void)esp_now_send(s_peer_mac, frame, flen);
        }
        return;
    }

    s_cdc_rx_valid = true;
    s_cdc_rx_gen = f->gen;
    s_cdc_rx_expect_seq = (uint8_t)(f->seq + 1U);
    if (is_syn) {
        s_cdc_rx_last_syn_valid = true;
        s_cdc_rx_last_syn_gen = f->gen;
        s_cdc_rx_last_syn_seq = f->seq;
    } else {
        s_cdc_rx_last_syn_valid = false;
    }

    if (f->flags & WL_FLAG_REQ_ACK) {
        wl_ack_payload_t ap = {
            .code = WL_ACK_OK,
            .acked_ch = WL_CH_CDC_DATA,
            .credits = credits,
        };
        uint8_t frame[WL_OVERHEAD_LEN + sizeof(ap)];
        size_t flen = 0;
        if (wl_frame_encode(WL_CH_ACK, 0U, f->seq, f->gen, (const uint8_t *)&ap, sizeof(ap),
                            frame, sizeof(frame), &flen) == ESP_OK) {
            (void)esp_now_send(s_peer_mac, frame, flen);
        }
    }
}

static void handle_rx_cdc_ctrl(const wl_frame_t *f)
{
    if (f->payload_len < 1U) {
        send_ack_nonblock(WL_ACK_NACK_FRAME, WL_CH_CDC_CTRL, f->seq, f->gen);
        return;
    }
    if (s_cdc_ctrl_rx_valid && f->gen == s_cdc_ctrl_rx_last_gen && f->seq == s_cdc_ctrl_rx_last_seq) {
        s_stats.rx_drop_dup++;
        send_ack_nonblock(WL_ACK_OK, WL_CH_CDC_CTRL, f->seq, f->gen);
        return;
    }
    bool ok = true;
    if (s_cbs.on_cdc_ctrl) {
        ok = s_cbs.on_cdc_ctrl(f->payload[0], &f->payload[1], (uint16_t)(f->payload_len - 1U));
    }
    if (ok) {
        s_cdc_ctrl_rx_valid = true;
        s_cdc_ctrl_rx_last_gen = f->gen;
        s_cdc_ctrl_rx_last_seq = f->seq;
        send_ack_nonblock(WL_ACK_OK, WL_CH_CDC_CTRL, f->seq, f->gen);
    } else {
        send_ack_nonblock(WL_ACK_NACK_BUSY, WL_CH_CDC_CTRL, f->seq, f->gen);
    }
}

static void espnow_recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (!info || !info->src_addr || !data || len <= 0) {
        return;
    }
    if (memcmp(info->src_addr, s_peer_mac, ESP_NOW_ETH_ALEN) != 0) {
        s_stats.rx_drop_peer++;
        return;
    }
    if (info->rx_ctrl) {
        s_last_rssi = info->rx_ctrl->rssi;
    }
    const int64_t rx_now = esp_timer_get_time();
    portENTER_CRITICAL(&s_guard_mux);
    s_last_rx_us = rx_now;
    portEXIT_CRITICAL(&s_guard_mux);

    wl_frame_t f;
    const esp_err_t ret = wl_frame_decode(data, len, &f);
    if (ret != ESP_OK) {
        s_stats.rx_crc_err++;
        if (len >= (int)WL_HDR_LEN && data[0] == WL_MAGIC_0 && data[1] == WL_MAGIC_1) {
            const uint8_t ch = data[3];
            if (ch != WL_CH_ACK && (data[4] & WL_FLAG_REQ_ACK)) {
                const uint8_t code = (ret == ESP_ERR_INVALID_VERSION) ? WL_ACK_NACK_VERSION :
                                     (ret == ESP_ERR_INVALID_CRC) ? WL_ACK_NACK_CRC : WL_ACK_NACK_FRAME;
                send_ack_nonblock(code, ch, data[5], data[6]);
            }
        }
        return;
    }

    s_stats.rx_ok++;

    switch (f.channel) {
    case WL_CH_ACK:
        if (f.payload_len >= sizeof(wl_ack_payload_t)) {
            const wl_ack_payload_t *ap = (const wl_ack_payload_t *)f.payload;
            wl_ack_item_t item = {
                .code = ap->code,
                .acked_ch = ap->acked_ch,
                .seq = f.seq,
                .gen = f.gen,
                .credits = ap->credits,
            };
            s_peer_cdc_credits = ap->credits;
            QueueHandle_t aq = ack_queue_for(ap->acked_ch);
            if (aq) {
                (void)xQueueSend(aq, &item, 0);
            }
        }
        break;
    case WL_CH_SYS:
        handle_rx_sys(&f);
        break;
    case WL_CH_DAP:
        handle_rx_dap(&f);
        break;
    case WL_CH_CDC_DATA:
        handle_rx_cdc_data(&f);
        break;
    case WL_CH_CDC_CTRL:
        handle_rx_cdc_ctrl(&f);
        break;
    default:
        break;
    }
}

static void espnow_send_cb(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
    (void)tx_info;
    if (status == ESP_NOW_SEND_SUCCESS) {
        s_stats.tx_ok++;
        s_send_cb_ok++;
    } else {
        s_send_cb_fail++;
    }
}

esp_err_t wl_init(wl_role_t role, const wl_callbacks_t *cbs)
{
    if (s_initialized) {
        return ESP_OK;
    }
    s_role = role;
    if (cbs) {
        s_cbs = *cbs;
    } else {
        memset(&s_cbs, 0, sizeof(s_cbs));
    }

    s_dap_rx_q = xQueueCreate(WL_DAP_RX_POOL_SIZE + 4U, sizeof(uint8_t));
    s_dap_rx_free_q = xQueueCreate(WL_DAP_RX_POOL_SIZE, sizeof(uint8_t));
    s_sys_ack_q = xQueueCreate(WL_ACK_QUEUE_DEPTH, sizeof(wl_ack_item_t));
    s_dap_ack_q = xQueueCreate(WL_ACK_QUEUE_DEPTH, sizeof(wl_ack_item_t));
    s_cdc_ctrl_ack_q = xQueueCreate(WL_ACK_QUEUE_DEPTH, sizeof(wl_ack_item_t));
    s_cdc_ack_q = xQueueCreate(WL_CDC_ACK_QUEUE_DEPTH, sizeof(wl_ack_item_t));
    s_dap_tx_mux = xSemaphoreCreateMutex();
    s_cdc_tx_mux = xSemaphoreCreateMutex();
    s_sys_tx_mux = xSemaphoreCreateMutex();
    s_rate_mux = xSemaphoreCreateMutex();
    if (!s_dap_rx_q || !s_dap_rx_free_q || !s_sys_ack_q || !s_dap_ack_q ||
        !s_cdc_ctrl_ack_q || !s_cdc_ack_q ||
        !s_dap_tx_mux || !s_cdc_tx_mux || !s_sys_tx_mux || !s_rate_mux) {
        return ESP_ERR_NO_MEM;
    }
    for (uint8_t i = 0; i < WL_DAP_RX_POOL_SIZE; i++) {
        (void)xQueueSend(s_dap_rx_free_q, &i, 0);
    }
    s_cdc_tx_gen = (uint8_t)((esp_random() & 0xFEU) | 1U);
    s_cdc_ctrl_tx_seq = (uint8_t)esp_random();
    s_peer_boot_id = 0U;
    s_cdc_tx_session_synced = false;
    s_cdc_win_count = 0U;

    const char *peer_str = (role == WL_ROLE_TRANSMITTER) ? RX_MAC_ADDRESS : TX_MAC_ADDRESS;
    if (!parse_mac_str(peer_str, s_peer_mac) || !mac_valid(s_peer_mac)) {
        ESP_LOGE(TAG, "Invalid peer MAC config: %s", peer_str);
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }

    /* Monotonic 1..15 boot_id in NVS (RTC_NOINIT fallback) */
    uint8_t next_boot = (s_rtc_boot_magic == WL_RTC_BOOT_MAGIC &&
                         s_rtc_boot_seq >= 1U && s_rtc_boot_seq <= 15U)
                            ? (uint8_t)((s_rtc_boot_seq % 15U) + 1U)
                            : (uint8_t)((esp_random() % 15U) + 1U);
    nvs_handle_t nh = 0;
    if (nvs_open("wl_cfg", NVS_READWRITE, &nh) == ESP_OK) {
        uint8_t saved = 0U;
        if (nvs_get_u8(nh, "boot_id", &saved) == ESP_OK && saved >= 1U && saved <= 15U) {
            next_boot = (uint8_t)((saved % 15U) + 1U);
        }
        (void)nvs_set_u8(nh, "boot_id", next_boot);
        (void)nvs_commit(nh);
        nvs_close(nh);
    }
    s_rtc_boot_seq = next_boot;
    s_rtc_boot_magic = WL_RTC_BOOT_MAGIC;
    s_local_boot_id = next_boot;

    ret = esp_netif_init();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }
    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&wcfg), TAG, "wifi init failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "wifi storage failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "wifi mode failed");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "wifi start failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_ps(WIFI_PS_NONE), TAG, "wifi ps none failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_protocol(WIFI_IF_STA,
                                              WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N),
                        TAG, "wifi set protocol failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20),
                        TAG, "wifi set bandwidth failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE),
                        TAG, "wifi channel failed");

    ESP_RETURN_ON_ERROR(esp_now_init(), TAG, "esp_now_init failed");
#if ENABLE_ENCRYPTION
    uint8_t pmk[ESP_NOW_KEY_LEN];
    for (size_t i = 0; i < ESP_NOW_KEY_LEN; i++) {
        pmk[i] = (uint8_t)(((const uint8_t *)ENCRYPTION_KEY)[i] ^ (uint8_t)(0x5AU + i));
    }
    ESP_RETURN_ON_ERROR(esp_now_set_pmk(pmk), TAG, "esp_now_set_pmk failed");
#endif
    ESP_RETURN_ON_ERROR(esp_wifi_get_mac(WIFI_IF_STA, s_local_mac), TAG, "get mac failed");

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, s_peer_mac, ESP_NOW_ETH_ALEN);
    peer.channel = ESPNOW_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
#if ENABLE_ENCRYPTION
    peer.encrypt = true;
    memcpy(peer.lmk, ENCRYPTION_KEY, ESP_NOW_KEY_LEN);
#else
    peer.encrypt = false;
#endif
    ESP_RETURN_ON_ERROR(esp_now_add_peer(&peer), TAG, "add peer failed");
    apply_peer_rate(WL_RATE_TIER_DEFAULT);

    ESP_RETURN_ON_ERROR(esp_now_register_recv_cb(espnow_recv_cb), TAG, "recv cb failed");
    ESP_RETURN_ON_ERROR(esp_now_register_send_cb(espnow_send_cb), TAG, "send cb failed");

    uint32_t ver = 0;
    (void)esp_now_get_version(&ver);
    ESP_LOGI(TAG, "ESP-NOW v%" PRIu32 " ready role=%s ch=%d enc=%s rate=%s mtu=%u local=%02X:%02X:%02X:%02X:%02X:%02X peer=%02X:%02X:%02X:%02X:%02X:%02X",
             ver, (role == WL_ROLE_TRANSMITTER) ? "TX" : "RX", ESPNOW_CHANNEL,
             ENABLE_ENCRYPTION ? "CCMP" : "OFF",
             s_rate_table[s_rate_tier].name, (unsigned)WL_MAX_PAYLOAD_LEN,
             s_local_mac[0], s_local_mac[1], s_local_mac[2], s_local_mac[3], s_local_mac[4], s_local_mac[5],
             s_peer_mac[0], s_peer_mac[1], s_peer_mac[2], s_peer_mac[3], s_peer_mac[4], s_peer_mac[5]);

    s_initialized = true;
    return ESP_OK;
}

bool wl_is_peer_online(void)
{
    portENTER_CRITICAL(&s_guard_mux);
    const int64_t last_rx = s_last_rx_us;
    portEXIT_CRITICAL(&s_guard_mux);
    if (last_rx == 0) {
        return false;
    }
    return (esp_timer_get_time() - last_rx) < WL_ONLINE_TIMEOUT_US;
}

int8_t wl_get_last_rssi(void)
{
    return s_last_rssi;
}

uint8_t wl_get_rate_tier(void)
{
    return s_rate_tier;
}

void wl_get_stats(wl_stats_t *out)
{
    if (out) {
        *out = s_stats;
    }
}

void wl_get_local_mac(uint8_t mac_out[6])
{
    if (mac_out) {
        memcpy(mac_out, s_local_mac, 6);
    }
}

void wl_get_peer_mac(uint8_t mac_out[6])
{
    if (mac_out) {
        memcpy(mac_out, s_peer_mac, 6);
    }
}

uint8_t wl_get_peer_boot_id(void)
{
    return s_peer_boot_id;
}

void wl_sys_set_local_dap_pkt_size(uint16_t pkt_size)
{
    if (pkt_size == 64U || pkt_size == 256U || pkt_size == 1024U) {
        s_local_dap_pkt_size = pkt_size;
    }
}

void wl_dap_set_abort_poll(bool (*fn)(void))
{
    s_abort_poll = fn;
}

/* ---- CH_SYS ---- */
esp_err_t wl_sys_ping(probe_mode_t local_mode, const probe_usb_target_info_t *target_info)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_sys_tx_mux, portMAX_DELAY);
    wl_sys_hb_t hb = {0};
    hb.subtype = (s_role == WL_ROLE_TRANSMITTER) ? WL_SYS_PING : WL_SYS_PONG;
    hb.mode = (uint8_t)local_mode;
    hb.credits = s_cbs.get_cdc_credits ? s_cbs.get_cdc_credits() : 8U;
    const uint16_t psz = s_local_dap_pkt_size;
    const uint8_t pcode = (psz == 64U) ? 1U : (psz == 256U) ? 2U : 0U;
    hb.flags = (uint8_t)((s_local_dap_fast_clk ? WL_SYS_FLAG_DAP_FAST_CLK : 0U) |
                         (pcode << WL_SYS_FLAG_PKT_SHIFT) |
                         ((s_local_boot_id & 0x0FU) << WL_SYS_FLAG_BOOT_SHIFT));
    if (target_info) {
        hb.target = *target_info;
    }
    size_t flen = 0;
    const uint8_t seq = ++s_sys_tx_seq;
    esp_err_t ret = wl_frame_encode(WL_CH_SYS, 0U, seq, 0U, (const uint8_t *)&hb, sizeof(hb),
                                    s_sys_tx_frame, sizeof(s_sys_tx_frame), &flen);
    if (ret == ESP_OK) {
        ret = send_espnow_task_retry(s_sys_tx_frame, flen);
    }
    xSemaphoreGive(s_sys_tx_mux);
    return ret;
}

esp_err_t wl_sys_set_mode(probe_mode_t mode, uint32_t timeout_ms)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_sys_tx_mux, portMAX_DELAY);
    const uint8_t payload[2] = {WL_SYS_SET_MODE, (uint8_t)mode};
    const uint8_t seq = ++s_sys_tx_seq;
    size_t flen = 0;
    esp_err_t ret = wl_frame_encode(WL_CH_SYS, WL_FLAG_REQ_ACK, seq, 0U,
                                    payload, sizeof(payload), s_sys_tx_frame, sizeof(s_sys_tx_frame), &flen);
    if (ret == ESP_OK) {
        const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
        ret = ESP_ERR_TIMEOUT;
        for (uint8_t a = 0; a < WL_SYS_RETRY_MAX; a++) {
            flush_ack_for(WL_CH_SYS);
            if (send_espnow_task_retry(s_sys_tx_frame, flen) == ESP_OK) {
                const esp_err_t aw = wait_ack(WL_CH_SYS, seq, 0U, WL_SYS_ACK_TIMEOUT_MS, NULL);
                if (aw == ESP_OK) {
                    ret = ESP_OK;
                    break;
                }
            }
            s_stats.tx_retry++;
            if ((int32_t)(xTaskGetTickCount() - deadline) >= 0) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(15));
        }
    }
    xSemaphoreGive(s_sys_tx_mux);
    return ret;
}

esp_err_t wl_sys_set_dap_fast_clk(bool fast_clk, uint32_t timeout_ms)
{
    s_local_dap_fast_clk = fast_clk;
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_sys_tx_mux, portMAX_DELAY);
    const uint8_t payload[2] = {WL_SYS_SET_DAP_CLK, fast_clk ? 1U : 0U};
    const uint8_t seq = ++s_sys_tx_seq;
    size_t flen = 0;
    esp_err_t ret = wl_frame_encode(WL_CH_SYS, WL_FLAG_REQ_ACK, seq, 0U,
                                    payload, sizeof(payload), s_sys_tx_frame, sizeof(s_sys_tx_frame), &flen);
    if (ret == ESP_OK) {
        const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
        ret = ESP_ERR_TIMEOUT;
        for (uint8_t a = 0; a < WL_SYS_RETRY_MAX; a++) {
            flush_ack_for(WL_CH_SYS);
            if (send_espnow_task_retry(s_sys_tx_frame, flen) == ESP_OK) {
                const esp_err_t aw = wait_ack(WL_CH_SYS, seq, 0U, WL_SYS_ACK_TIMEOUT_MS, NULL);
                if (aw == ESP_OK) {
                    ret = ESP_OK;
                    break;
                }
            }
            s_stats.tx_retry++;
            if ((int32_t)(xTaskGetTickCount() - deadline) >= 0) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(15));
        }
    }
    xSemaphoreGive(s_sys_tx_mux);
    return ret;
}

esp_err_t wl_sys_send_target_status(const probe_usb_target_info_t *info)
{
    if (!s_initialized || !info) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_sys_tx_mux, portMAX_DELAY);
    uint8_t payload[1 + sizeof(probe_usb_target_info_t)];
    payload[0] = WL_SYS_TARGET_STATUS;
    memcpy(&payload[1], info, sizeof(*info));
    size_t flen = 0;
    const uint8_t seq = ++s_sys_tx_seq;
    esp_err_t ret = wl_frame_encode(WL_CH_SYS, 0U, seq, 0U, payload, sizeof(payload),
                                    s_sys_tx_frame, sizeof(s_sys_tx_frame), &flen);
    if (ret == ESP_OK) {
        ret = send_espnow_task_retry(s_sys_tx_frame, flen);
    }
    xSemaphoreGive(s_sys_tx_mux);
    return ret;
}

esp_err_t wl_sys_send_credit_update(uint8_t credits)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_sys_tx_mux, portMAX_DELAY);
    const uint8_t payload[2] = {WL_SYS_CDC_CREDIT, credits};
    size_t flen = 0;
    const uint8_t seq = ++s_sys_tx_seq;
    esp_err_t ret = wl_frame_encode(WL_CH_SYS, 0U, seq, 0U, payload, sizeof(payload),
                                    s_sys_tx_frame, sizeof(s_sys_tx_frame), &flen);
    if (ret == ESP_OK) {
        ret = send_espnow_task_retry(s_sys_tx_frame, flen);
    }
    xSemaphoreGive(s_sys_tx_mux);
    return ret;
}

/* ---- CH_DAP (request/response RPC with 8-slot duplicate cache) ---- */
static esp_err_t dap_send_frame(const uint8_t *payload, uint16_t len,
                                uint8_t flags, uint8_t seq, uint8_t gen)
{
    size_t flen = 0;
    ESP_RETURN_ON_ERROR(wl_frame_encode(WL_CH_DAP, flags, seq, gen,
                                        payload, len, s_dap_tx_frame, sizeof(s_dap_tx_frame), &flen),
                        TAG, "dap encode failed");
    return send_espnow_task_retry(s_dap_tx_frame, flen);
}

void wl_dap_set_rx_notify_task(TaskHandle_t task)
{
    s_dap_rx_notify_task = task;
}

esp_err_t wl_dap_send_request(const uint8_t *req, uint16_t req_len,
                              uint8_t gen, uint8_t *seq_out)
{
    if (!s_initialized || !req || req_len == 0U || req_len > WL_MAX_PAYLOAD_LEN || !seq_out) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_dap_tx_mux, portMAX_DELAY);
    wl_rate_sync_dap_cb(false);
    const uint8_t seq = ++s_dap_tx_seq;
    *seq_out = seq;
    const esp_err_t ret = dap_send_frame(req, req_len, 0U, seq, gen);
    if (ret != ESP_OK) {
        s_stats.tx_retry++;
        wl_rate_on_retry();
    }
    xSemaphoreGive(s_dap_tx_mux);
    return ret;
}

esp_err_t wl_dap_enqueue_request(const uint8_t *req, uint16_t req_len,
                                 uint8_t gen, uint8_t *seq_out,
                                 uint32_t timeout_ms)
{
    if (!s_initialized || !req || req_len == 0U || req_len > WL_MAX_PAYLOAD_LEN || !seq_out) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_dap_tx_mux, portMAX_DELAY);
    wl_rate_sync_dap_cb(false);
    const uint8_t seq = ++s_dap_tx_seq;
    *seq_out = seq;
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    esp_err_t ret = ESP_ERR_TIMEOUT;
    for (uint8_t attempt = 0; attempt < WL_DAP_RETRY_MAX; attempt++) {
        flush_ack_for(WL_CH_DAP);
        if (dap_send_frame(req, req_len, (uint8_t)(WL_FLAG_REQ_ACK | WL_FLAG_DAP_QUEUE), seq, gen) == ESP_OK) {
            const esp_err_t aw = wait_ack(WL_CH_DAP, seq, gen, WL_DAP_RESP_RETRY_MS, NULL);
            if (aw == ESP_OK) {
                wl_rate_on_ok();
                ret = ESP_OK;
                break;
            }
        }
        s_stats.tx_retry++;
        wl_rate_on_retry();
        if ((int32_t)(xTaskGetTickCount() - deadline) >= 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (ret == ESP_ERR_TIMEOUT) {
        s_stats.tx_fail++;
    }
    xSemaphoreGive(s_dap_tx_mux);
    return ret;
}

esp_err_t wl_dap_resend_request(const uint8_t *req, uint16_t req_len,
                                uint8_t seq, uint8_t gen, bool queued)
{
    if (!s_initialized || !req || req_len == 0U || req_len > WL_MAX_PAYLOAD_LEN) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_dap_tx_mux, portMAX_DELAY);
    wl_rate_sync_dap_cb(false);
    s_stats.tx_retry++;
    wl_rate_on_retry();
    const uint8_t flags = queued ? WL_FLAG_DAP_QUEUE : 0U;
    const esp_err_t ret = dap_send_frame(req, req_len, flags, seq, gen);
    xSemaphoreGive(s_dap_tx_mux);
    return ret;
}

esp_err_t wl_dap_recv_response(uint8_t *resp, uint16_t *resp_len,
                               uint8_t *seq_out, uint8_t *gen_out,
                               TickType_t timeout)
{
    if (!s_initialized || !resp || !resp_len || *resp_len == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t idx = 0U;
    if (xQueueReceive(s_dap_rx_q, &idx, timeout) != pdTRUE) {
        wl_rate_sync_dap_cb(false);
        return ESP_ERR_TIMEOUT;
    }
    wl_dap_pkt_t *pkt = &s_dap_rx_pool[idx];
    wl_rate_sync_dap_cb(false);
    wl_rate_on_ok();
    esp_err_t ret = ESP_OK;
    if (seq_out) *seq_out = pkt->seq;
    if (gen_out) *gen_out = pkt->gen;
    if (*resp_len < pkt->len) {
        *resp_len = pkt->len;
        ret = ESP_ERR_INVALID_SIZE;
    } else {
        if (pkt->len > 0U) {
            memcpy(resp, pkt->data, pkt->len);
        }
        *resp_len = pkt->len;
    }
    (void)xQueueSend(s_dap_rx_free_q, &idx, 0);
    return ret;
}

esp_err_t wl_dap_exchange(const uint8_t *req, uint16_t req_len,
                          uint8_t *resp, uint16_t *resp_len,
                          uint8_t gen, uint32_t timeout_ms)
{
    if (!s_initialized || !req || req_len == 0U || req_len > WL_MAX_PAYLOAD_LEN ||
        !resp || !resp_len || *resp_len == 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_dap_tx_mux, portMAX_DELAY);

    /* Flush stale DAP responses */
    uint8_t stale_idx = 0U;
    while (xQueueReceive(s_dap_rx_q, &stale_idx, 0) == pdTRUE) {
        (void)xQueueSend(s_dap_rx_free_q, &stale_idx, 0);
        s_stats.rx_drop_stale++;
    }

    const uint8_t seq = ++s_dap_tx_seq;
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    const TickType_t retry_slice = pdMS_TO_TICKS(WL_DAP_RESP_RETRY_MS);
    esp_err_t ret = ESP_ERR_TIMEOUT;

    for (uint8_t attempt = 0; attempt < WL_DAP_RETRY_MAX; attempt++) {
        if (dap_send_frame(req, req_len, 0U, seq, gen) != ESP_OK) {
            s_stats.tx_retry++;
            wl_rate_on_retry();
            if ((int32_t)(xTaskGetTickCount() - deadline) >= 0) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        const TickType_t now0 = xTaskGetTickCount();
        const int32_t rem_total = (int32_t)(deadline - now0);
        if (rem_total <= 0) {
            break;
        }
        const TickType_t slice_end = now0 + (((TickType_t)rem_total < retry_slice) ? (TickType_t)rem_total : retry_slice);

        bool got_resp = false;
        for (;;) {
            const TickType_t now = xTaskGetTickCount();
            const int32_t rem = (int32_t)(slice_end - now);
            if (rem <= 0) {
                break;
            }
            uint8_t ridx = 0U;
            if (xQueueReceive(s_dap_rx_q, &ridx, (TickType_t)rem) != pdTRUE) {
                break;
            }
            wl_dap_pkt_t *pkt = &s_dap_rx_pool[ridx];
            if (pkt->seq != seq || pkt->gen != gen) {
                (void)xQueueSend(s_dap_rx_free_q, &ridx, 0);
                s_stats.rx_drop_stale++;
                continue;
            }
            wl_rate_on_ok();
            if (*resp_len < pkt->len) {
                *resp_len = pkt->len;
                ret = ESP_ERR_INVALID_SIZE;
            } else {
                if (pkt->len > 0U) {
                    memcpy(resp, pkt->data, pkt->len);
                }
                *resp_len = pkt->len;
                ret = ESP_OK;
            }
            (void)xQueueSend(s_dap_rx_free_q, &ridx, 0);
            got_resp = true;
            break;
        }

        if (got_resp) {
            break;
        }
        s_stats.tx_retry++;
        wl_rate_on_retry();
        if ((int32_t)(xTaskGetTickCount() - deadline) >= 0) {
            break;
        }
    }

    if (ret == ESP_ERR_TIMEOUT) {
        s_stats.tx_fail++;
    }
    xSemaphoreGive(s_dap_tx_mux);
    return ret;
}

esp_err_t wl_dap_send_abort(uint8_t gen)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint8_t abort_cmd = 0x07U; /* ID_DAP_TransferAbort */
    uint8_t frame[WL_OVERHEAD_LEN + 1U];
    size_t flen = 0;
    if (wl_frame_encode(WL_CH_DAP, WL_FLAG_ABORT_FAST, 0U, gen, &abort_cmd, 1U,
                        frame, sizeof(frame), &flen) != ESP_OK) {
        return ESP_FAIL;
    }
    /* Non-blocking single shot (safe even when exchange mutex is held!) */
    return esp_now_send(s_peer_mac, frame, flen);
}

esp_err_t wl_dap_recv_request(uint8_t *req, uint16_t *req_len,
                              uint8_t *seq, uint8_t *gen,
                              bool *queued_out, TickType_t timeout)
{
    if (!s_initialized || !req || !req_len || !seq || !gen) {
        return ESP_ERR_INVALID_ARG;
    }

    const TickType_t deadline = (timeout == portMAX_DELAY) ? 0 : (xTaskGetTickCount() + timeout);

    for (;;) {
        portENTER_CRITICAL(&s_guard_mux);
        const uint8_t mask = s_dap_resend_mask;
        s_dap_resend_mask = 0U;
        s_dap_resend_queued = false;
        portEXIT_CRITICAL(&s_guard_mux);

        if (mask != 0U) {
            static uint8_t resend_copy[1024];
            wl_rate_sync_dap_cb(true);
            wl_rate_on_retry();
            xSemaphoreTake(s_dap_tx_mux, portMAX_DELAY);
            for (uint8_t i = 0; i < WL_DAP_HIST_SIZE; i++) {
                if ((mask & (uint8_t)(1U << i)) == 0U) {
                    continue;
                }
                bool have_snap = false;
                uint16_t snap_len = 0U;
                uint8_t snap_seq = 0U;
                uint8_t snap_gen = 0U;
                portENTER_CRITICAL(&s_guard_mux);
                if (s_dap_hist[i].valid && s_dap_hist[i].resp_ready &&
                    s_dap_hist[i].resp_len > 0U && s_dap_hist[i].resp_len <= sizeof(resend_copy)) {
                    snap_len = s_dap_hist[i].resp_len;
                    snap_seq = s_dap_hist[i].seq;
                    snap_gen = s_dap_hist[i].gen;
                    memcpy(resend_copy, s_dap_hist[i].resp_buf, snap_len);
                    have_snap = true;
                }
                portEXIT_CRITICAL(&s_guard_mux);
                if (have_snap) {
                    const esp_err_t rret = dap_send_frame(resend_copy, snap_len,
                                                          WL_FLAG_IS_RESP, snap_seq, snap_gen);
                    if (rret != ESP_OK) {
                        wl_rate_on_retry();
                    }
                }
            }
            xSemaphoreGive(s_dap_tx_mux);
        }

        TickType_t wait = portMAX_DELAY;
        if (timeout != portMAX_DELAY) {
            const int32_t rem = (int32_t)(deadline - xTaskGetTickCount());
            if (rem <= 0) {
                return ESP_ERR_TIMEOUT;
            }
            wait = (TickType_t)rem;
        }

        uint8_t idx = 0U;
        if (xQueueReceive(s_dap_rx_q, &idx, wait) != pdTRUE) {
            return ESP_ERR_TIMEOUT;
        }
        if (idx == WL_DAP_RESEND_SENTINEL) {
            continue;
        }
        if (idx >= WL_DAP_RX_POOL_SIZE) {
            continue;
        }

        wl_dap_pkt_t *pkt = &s_dap_rx_pool[idx];
        esp_err_t ret = ESP_OK;
        if (*req_len < pkt->len) {
            *req_len = pkt->len;
            ret = ESP_ERR_INVALID_SIZE;
        } else {
            if (pkt->len > 0U) {
                memcpy(req, pkt->data, pkt->len);
            }
            *req_len = pkt->len;
            *seq = pkt->seq;
            *gen = pkt->gen;
            if (queued_out) {
                *queued_out = ((pkt->flags & WL_FLAG_DAP_QUEUE) != 0U);
            }
        }
        (void)xQueueSend(s_dap_rx_free_q, &idx, 0);
        return ret;
    }
}

esp_err_t wl_dap_send_response(const uint8_t *resp, uint16_t resp_len,
                               uint8_t seq, uint8_t gen)
{
    if (!s_initialized || !resp || resp_len == 0U || resp_len > WL_MAX_PAYLOAD_LEN) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_dap_tx_mux, portMAX_DELAY);

    wl_rate_sync_dap_cb(true);

    int slot = -1;
    portENTER_CRITICAL(&s_guard_mux);
    for (int i = 0; i < (int)WL_DAP_HIST_SIZE; i++) {
        if (s_dap_hist[i].valid && s_dap_hist[i].seq == seq && s_dap_hist[i].gen == gen) {
            slot = i;
            break;
        }
    }
    portEXIT_CRITICAL(&s_guard_mux);

    if (slot >= 0 && resp_len <= sizeof(s_dap_hist[slot].resp_buf)) {
        memcpy(s_dap_hist[slot].resp_buf, resp, resp_len);
        portENTER_CRITICAL(&s_guard_mux);
        if (s_dap_hist[slot].valid && s_dap_hist[slot].seq == seq && s_dap_hist[slot].gen == gen) {
            s_dap_hist[slot].resp_len = resp_len;
            s_dap_hist[slot].resp_ready = true;
        }
        portEXIT_CRITICAL(&s_guard_mux);
    }

    const esp_err_t ret = dap_send_frame(resp, resp_len, WL_FLAG_IS_RESP, seq, gen);
    if (ret != ESP_OK) {
        wl_rate_on_retry();
        if (slot >= 0) {
            /* Clear guard so host retry can re-execute instead of deadlocking */
            portENTER_CRITICAL(&s_guard_mux);
            if (s_dap_hist[slot].seq == seq && s_dap_hist[slot].gen == gen) {
                s_dap_hist[slot].valid = false;
                s_dap_hist[slot].resp_ready = false;
            }
            portEXIT_CRITICAL(&s_guard_mux);
        }
    }
    xSemaphoreGive(s_dap_tx_mux);
    return ret;
}

/* ---- CH_CDC_DATA (Go-Back-N sliding window W=4) / CH_CDC_CTRL ----
 * Sender keeps up to 4 un-ACKed chunks in s_cdc_win[] tagged with a random odd
 * session generation (s_cdc_tx_gen) so a peer reboot resyncs cleanly. Receiver
 * accepts strictly in-order frames and returns cumulative ACKs carrying free
 * buffer credits. CH_CDC_CTRL calls cdc_flush_locked() first as a strict
 * barrier before changing target baud rate, DTR/RTS, or BREAK. */
static bool cdc_drain_acks(TickType_t wait_ticks)
{
    bool need_retx = false;
    wl_ack_item_t item;
    if (xQueueReceive(s_cdc_ack_q, &item, wait_ticks) != pdTRUE) {
        return false;
    }
    do {
        s_peer_cdc_credits = item.credits;
        if (item.gen != s_cdc_tx_gen || s_cdc_win_count == 0U) {
            continue;
        }
        if (item.code == WL_ACK_OK) {
            const int8_t diff = (int8_t)(item.seq - s_cdc_win[0].seq);
            if (diff >= 0 && (uint8_t)diff < s_cdc_win_count) {
                s_cdc_tx_session_synced = true;
                const uint8_t acked = (uint8_t)((uint8_t)diff + 1U);
                for (uint8_t i = 0; i < acked; i++) {
                    wl_rate_on_ok();
                }
                const uint8_t remain = (uint8_t)(s_cdc_win_count - acked);
                if (remain > 0U) {
                    memmove(&s_cdc_win[0], &s_cdc_win[acked], (size_t)remain * sizeof(wl_cdc_slot_t));
                }
                s_cdc_win_count = remain;
                need_retx = false;
            }
        } else if (item.code == WL_ACK_NACK_CRC || item.code == WL_ACK_NACK_FRAME) {
            s_cdc_win[0].busy_backpressure = 0U;
            need_retx = true;
        } else if (item.code == WL_ACK_NACK_BUSY) {
            s_cdc_win[0].busy_backpressure = 1U;
            if (item.credits > 0U) {
                need_retx = true;
            } else {
                s_cdc_win[0].sent_tick = xTaskGetTickCount();
            }
        }
    } while (xQueueReceive(s_cdc_ack_q, &item, 0) == pdTRUE);
    return need_retx;
}

static void cdc_retransmit_window(void)
{
    if (s_cdc_win_count == 0U) {
        return;
    }
    const bool backpressure = (s_cdc_win[0].busy_backpressure != 0U);
    if (!backpressure) {
        wl_rate_on_retry();
    }
    const TickType_t now = xTaskGetTickCount();
    for (uint8_t i = 0; i < s_cdc_win_count; i++) {
        wl_cdc_slot_t *slot = &s_cdc_win[i];
        const bool req_ack = (i == (uint8_t)(s_cdc_win_count - 1U));
        const uint8_t flags = (uint8_t)((req_ack ? WL_FLAG_REQ_ACK : 0U) |
                                        ((!s_cdc_tx_session_synced && i == 0U) ? WL_FLAG_CDC_SYN : 0U));
        size_t flen = 0;
        if (wl_frame_encode(WL_CH_CDC_DATA, flags,
                            slot->seq, s_cdc_tx_gen, slot->payload, slot->payload_len,
                            s_cdc_tx_frame, sizeof(s_cdc_tx_frame), &flen) == ESP_OK) {
            (void)send_espnow_task_retry(s_cdc_tx_frame, flen);
        }
        slot->ack_requested = req_ack ? 1U : 0U;
        slot->busy_backpressure = 0U;
        slot->sent_tick = now;
        if (!backpressure) {
            slot->retries++;
        }
        s_stats.tx_retry++;
    }
}

/* Adaptive RTO and congestion window */
static TickType_t cdc_current_rto_ticks(uint8_t retries)
{
    uint32_t base_ms;
    switch (s_rate_tier) {
    case 4U:
    case 3U: base_ms = 60U;  break;
    case 2U: base_ms = 85U;  break;
    case 1U: base_ms = 110U; break;
    default: base_ms = 140U; break;
    }
    const uint32_t step = (retries > 6U) ? 6U : (uint32_t)retries;
    uint32_t rto_ms = base_ms + step * 40U;
    if (rto_ms > WL_CDC_RTO_MAX_MS) {
        rto_ms = WL_CDC_RTO_MAX_MS;
    }
    return pdMS_TO_TICKS(rto_ms);
}

static TickType_t cdc_slot_rto_ticks(const wl_cdc_slot_t *slot)
{
    if (slot->busy_backpressure != 0U && s_peer_cdc_credits == 0U) {
        return pdMS_TO_TICKS(120U);
    }
    return cdc_current_rto_ticks(slot->retries);
}

static uint8_t cdc_effective_win(void)
{
    if (!s_cdc_tx_session_synced) {
        return 1U;
    }
    if (s_rate_tier == 0U || (s_cdc_win_count > 0U && s_cdc_win[0].retries >= 2U)) {
        return 1U;
    }
    if (s_rate_tier <= 1U || s_consec_retry > 0U) {
        return 2U;
    }
    return WL_CDC_WIN_SIZE;
}

/* Bump odd session gen and clear synced flag whenever a CDC window exhausts
 * retries, so the next frame carries WL_FLAG_CDC_SYN and resyncs RX instead of
 * permanently deadlocking on mismatched s_cdc_rx_expect_seq. */
static void cdc_reset_session_locked(void)
{
    s_cdc_win_count = 0U;
    s_cdc_tx_session_synced = false;
    s_cdc_tx_gen = (uint8_t)((s_cdc_tx_gen + 2U) | 1U);
}

static esp_err_t cdc_flush_locked(uint32_t timeout_ms)
{
    (void)cdc_drain_acks(0);
    if (s_cdc_win_count == 0U) {
        return ESP_OK;
    }
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);

    while (s_cdc_win_count > 0U) {
        const TickType_t now = xTaskGetTickCount();
        const int32_t rem_dl = (int32_t)(deadline - now);
        if (rem_dl <= 0) {
            return ESP_ERR_TIMEOUT;
        }
        if (s_cdc_win[0].retries >= WL_CDC_RETRY_MAX) {
            cdc_reset_session_locked();
            s_stats.tx_fail++;
            return ESP_ERR_TIMEOUT;
        }
        const TickType_t rto_ticks = cdc_slot_rto_ticks(&s_cdc_win[0]);
        const TickType_t elapsed = now - s_cdc_win[0].sent_tick;
        TickType_t wait_t = (elapsed >= rto_ticks) ? 0 : (rto_ticks - elapsed);
        if (wait_t > (TickType_t)rem_dl) {
            wait_t = (TickType_t)rem_dl;
        }
        const bool need_retx = cdc_drain_acks(wait_t);
        if (s_cdc_win_count == 0U) {
            break;
        }
        const TickType_t rto_now = cdc_slot_rto_ticks(&s_cdc_win[0]);
        if (need_retx || (TickType_t)(xTaskGetTickCount() - s_cdc_win[0].sent_tick) >= rto_now) {
            cdc_retransmit_window();
        }
    }
    return ESP_OK;
}

esp_err_t wl_cdc_flush(uint32_t timeout_ms)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_cdc_tx_mux, portMAX_DELAY);
    const esp_err_t ret = cdc_flush_locked(timeout_ms);
    xSemaphoreGive(s_cdc_tx_mux);
    return ret;
}

esp_err_t wl_cdc_send_data(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
    if (!s_initialized || !data || len == 0U || len > WL_MAX_PAYLOAD_LEN) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_cdc_tx_mux, portMAX_DELAY);

    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);

    bool need_retx = cdc_drain_acks(0);
    if (need_retx && s_cdc_win_count > 0U) {
        cdc_retransmit_window();
    }

    /* Wait for effective window space and peer credit; retransmit oldest on adaptive RTO */
    while (s_cdc_win_count >= cdc_effective_win() || s_peer_cdc_credits <= s_cdc_win_count) {
        const TickType_t now = xTaskGetTickCount();
        const int32_t rem_dl = (int32_t)(deadline - now);
        if (rem_dl <= 0) {
            xSemaphoreGive(s_cdc_tx_mux);
            return ESP_ERR_TIMEOUT;
        }
        if (s_cdc_win_count == 0U) {
            /* Nothing in flight, just waiting for peer credit update */
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        if (s_cdc_win[0].retries >= WL_CDC_RETRY_MAX) {
            cdc_reset_session_locked();
            s_stats.tx_fail++;
            xSemaphoreGive(s_cdc_tx_mux);
            return ESP_ERR_TIMEOUT;
        }
        const TickType_t rto_ticks = cdc_slot_rto_ticks(&s_cdc_win[0]);
        const TickType_t elapsed = now - s_cdc_win[0].sent_tick;
        TickType_t wait_t = (elapsed >= rto_ticks) ? 0 : (rto_ticks - elapsed);
        if (wait_t > (TickType_t)rem_dl) {
            wait_t = (TickType_t)rem_dl;
        }
        need_retx = cdc_drain_acks(wait_t);
        if (s_cdc_win_count > 0U) {
            const TickType_t rto_now = cdc_slot_rto_ticks(&s_cdc_win[0]);
            if (need_retx || (TickType_t)(xTaskGetTickCount() - s_cdc_win[0].sent_tick) >= rto_now) {
                cdc_retransmit_window();
            }
        }
    }

    const uint8_t seq = ++s_cdc_tx_seq;
    wl_cdc_slot_t *slot = &s_cdc_win[s_cdc_win_count++];
    slot->seq = seq;
    slot->payload_len = len;
    slot->retries = 0U;
    slot->busy_backpressure = 0U;
    memcpy(slot->payload, data, len);

    const uint8_t eff_win = cdc_effective_win();
    const bool req_ack = (eff_win == 1U) || (len < 1024U) || (data[len - 1U] == 0xC0U) ||
                         ((seq & 1U) == 0U) || (s_cdc_win_count >= 3U) ||
                         (s_peer_cdc_credits <= (uint8_t)(s_cdc_win_count + 2U));
    slot->ack_requested = req_ack ? 1U : 0U;
    slot->sent_tick = xTaskGetTickCount();

    const uint8_t tx_flags = (uint8_t)((req_ack ? WL_FLAG_REQ_ACK : 0U) |
                                       (!s_cdc_tx_session_synced ? WL_FLAG_CDC_SYN : 0U));
    size_t flen = 0;
    esp_err_t ret = wl_frame_encode(WL_CH_CDC_DATA, tx_flags,
                                    seq, s_cdc_tx_gen, slot->payload, len,
                                    s_cdc_tx_frame, sizeof(s_cdc_tx_frame), &flen);
    if (ret != ESP_OK) {
        s_cdc_win_count--;
        s_stats.tx_fail++;
    } else if (send_espnow_task_retry(s_cdc_tx_frame, flen) != ESP_OK) {
        /* Leave in window so RTO retriggers transmission */
        s_stats.tx_retry++;
        slot->sent_tick = xTaskGetTickCount() - cdc_current_rto_ticks(0U);
    }

    xSemaphoreGive(s_cdc_tx_mux);
    return ret;
}

esp_err_t wl_cdc_send_ctrl(uint8_t cmd, const void *payload, uint16_t len, uint32_t timeout_ms)
{
    if (!s_initialized || (len > 0U && !payload) || (1U + len) > 64U) {
        return ESP_ERR_INVALID_ARG;
    }

    xSemaphoreTake(s_cdc_tx_mux, portMAX_DELAY);

    /* Strict barrier: ensure all in-flight CDC data is ACKed before baud/DTR/RTS */
    (void)cdc_flush_locked(timeout_ms);

    uint8_t buf[64];
    buf[0] = cmd;
    if (len > 0U) {
        memcpy(&buf[1], payload, len);
    }

    const uint8_t seq = ++s_cdc_ctrl_tx_seq;
    size_t flen = 0;
    esp_err_t ret = wl_frame_encode(WL_CH_CDC_CTRL, WL_FLAG_REQ_ACK, seq, s_cdc_tx_gen,
                                    buf, (uint16_t)(1U + len), s_cdc_tx_frame, sizeof(s_cdc_tx_frame), &flen);
    if (ret == ESP_OK) {
        const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
        ret = ESP_ERR_TIMEOUT;
        for (uint8_t attempt = 0; attempt < WL_CDC_RETRY_MAX; attempt++) {
            flush_ack_for(WL_CH_CDC_CTRL);
            if (send_espnow_task_retry(s_cdc_tx_frame, flen) == ESP_OK) {
                const uint32_t rto_ms = (uint32_t)pdTICKS_TO_MS(cdc_current_rto_ticks(attempt));
                const esp_err_t aw = wait_ack(WL_CH_CDC_CTRL, seq, s_cdc_tx_gen, rto_ms, NULL);
                if (aw == ESP_OK) {
                    wl_rate_on_ok();
                    ret = ESP_OK;
                    break;
                }
                if (aw == ESP_ERR_NO_MEM) {
                    s_stats.tx_retry++;
                    vTaskDelay(pdMS_TO_TICKS(10));
                    continue;
                }
                if (aw == ESP_ERR_INVALID_CRC) {
                    s_stats.tx_retry++;
                    wl_rate_on_retry();
                    continue;
                }
            }
            s_stats.tx_retry++;
            wl_rate_on_retry();
            if ((int32_t)(xTaskGetTickCount() - deadline) >= 0) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    if (ret != ESP_OK) {
        s_stats.tx_fail++;
    }
    xSemaphoreGive(s_cdc_tx_mux);
    return ret;
}
