#include "usb_cdc_mode.h"

#include <stdio.h>
#include <string.h>

#include "app_state.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "probe_types.h"
#include "tx_board.h"
#include "usbd_core.h"
#include "usbd_cdc_acm.h"
#include "wireless_link.h"

static const char *TAG = "usb_cdc";

#define CDC_INT_EP             0x83U
#define CDC_OUT_EP             0x04U
#define CDC_IN_EP              0x84U
#define CDC_MAX_MPS            64U
#define USBD_CDC_VID           0x303AU
#define USBD_CDC_PID           0x8301U
#define USBD_CDC_CONFIG_SIZE   (9 + CDC_ACM_DESCRIPTOR_LEN)

#define CDC_SB_SIZE            24576U  /* 24 KiB buffer (17 credits) */
#define CDC_OUT_PAUSE_THRESH   2048U   /* NAK backpressure threshold on FS OUT endpoint */
#define CDC_CREDIT_UNIT        1440U   /* Matches WL_MAX_PAYLOAD_LEN */
#define CDC_IDLE_FLUSH_US      2000LL  /* Flush <64B short packets immediately after idle */

typedef enum {
    CDC_CTRL_EVT_LINE_CODING = 1,
    CDC_CTRL_EVT_LINE_STATE,
    CDC_CTRL_EVT_BREAK,
} cdc_ctrl_evt_type_t;

typedef struct {
    cdc_ctrl_evt_type_t type;
    probe_line_coding_t lc;
    probe_line_state_t ls;
    uint16_t break_ms;
} cdc_ctrl_evt_t;

static char s_serial_str[13] = "000000000000";

/* Same layout as CherryUSB's 66-byte CDC_ACM_DESCRIPTOR_INIT, except IAD iFunction = str_idx */
#define ISP_CDC_ACM_DESCRIPTOR_INIT(bFirstInterface, int_ep, out_ep, in_ep, wMaxPacketSize, str_idx) \
    /* Interface Associate */                                                                        \
    0x08,                                                  /* bLength */                             \
    USB_DESCRIPTOR_TYPE_INTERFACE_ASSOCIATION,             /* bDescriptorType */                     \
    bFirstInterface,                                       /* bFirstInterface */                     \
    0x02,                                                  /* bInterfaceCount */                     \
    USB_DEVICE_CLASS_CDC,                                  /* bFunctionClass */                      \
    CDC_ABSTRACT_CONTROL_MODEL,                            /* bFunctionSubClass */                   \
    CDC_COMMON_PROTOCOL_NONE,                              /* bFunctionProtocol */                   \
    str_idx,                                               /* iFunction */                           \
    0x09,                                                  /* bLength */                             \
    USB_DESCRIPTOR_TYPE_INTERFACE,                         /* bDescriptorType */                     \
    bFirstInterface,                                       /* bInterfaceNumber */                    \
    0x00,                                                  /* bAlternateSetting */                   \
    0x01,                                                  /* bNumEndpoints */                       \
    USB_DEVICE_CLASS_CDC,                                  /* bInterfaceClass */                     \
    CDC_ABSTRACT_CONTROL_MODEL,                            /* bInterfaceSubClass */                  \
    CDC_COMMON_PROTOCOL_NONE,                              /* bInterfaceProtocol */                  \
    str_idx,                                               /* iInterface */                          \
    0x05,                                                  /* bLength */                             \
    CDC_CS_INTERFACE,                                      /* bDescriptorType */                     \
    CDC_FUNC_DESC_HEADER,                                  /* bDescriptorSubtype */                  \
    WBVAL(CDC_V1_10),                                      /* bcdCDC */                              \
    0x05,                                                  /* bLength */                             \
    CDC_CS_INTERFACE,                                      /* bDescriptorType */                     \
    CDC_FUNC_DESC_CALL_MANAGEMENT,                         /* bDescriptorSubtype */                  \
    0x00,                                                  /* bmCapabilities */                      \
    (uint8_t)(bFirstInterface + 1),                        /* bDataInterface */                      \
    0x04,                                                  /* bLength */                             \
    CDC_CS_INTERFACE,                                      /* bDescriptorType */                     \
    CDC_FUNC_DESC_ABSTRACT_CONTROL_MANAGEMENT,             /* bDescriptorSubtype */                  \
    0x02,                                                  /* bmCapabilities */                      \
    0x05,                                                  /* bLength */                             \
    CDC_CS_INTERFACE,                                      /* bDescriptorType */                     \
    CDC_FUNC_DESC_UNION,                                   /* bDescriptorSubtype */                  \
    bFirstInterface,                                       /* bMasterInterface */                    \
    (uint8_t)(bFirstInterface + 1),                        /* bSlaveInterface0 */                    \
    0x07,                                                  /* bLength */                             \
    USB_DESCRIPTOR_TYPE_ENDPOINT,                          /* bDescriptorType */                     \
    int_ep,                                                /* bEndpointAddress */                    \
    0x03,                                                  /* bmAttributes */                        \
    0x08, 0x00,                                            /* wMaxPacketSize */                      \
    0x0a,                                                  /* bInterval */                           \
    0x09,                                                  /* bLength */                             \
    USB_DESCRIPTOR_TYPE_INTERFACE,                         /* bDescriptorType */                     \
    (uint8_t)(bFirstInterface + 1),                        /* bInterfaceNumber */                    \
    0x00,                                                  /* bAlternateSetting */                   \
    0x02,                                                  /* bNumEndpoints */                       \
    CDC_DATA_INTERFACE_CLASS,                              /* bInterfaceClass */                     \
    0x00,                                                  /* bInterfaceSubClass */                  \
    0x00,                                                  /* bInterfaceProtocol */                  \
    0x00,                                                  /* iInterface */                          \
    0x07,                                                  /* bLength */                             \
    USB_DESCRIPTOR_TYPE_ENDPOINT,                          /* bDescriptorType */                     \
    out_ep,                                                /* bEndpointAddress */                    \
    0x02,                                                  /* bmAttributes */                        \
    WBVAL(wMaxPacketSize),                                 /* wMaxPacketSize */                      \
    0x00,                                                  /* bInterval */                           \
    0x07,                                                  /* bLength */                             \
    USB_DESCRIPTOR_TYPE_ENDPOINT,                          /* bDescriptorType */                     \
    in_ep,                                                 /* bEndpointAddress */                    \
    0x02,                                                  /* bmAttributes */                        \
    WBVAL(wMaxPacketSize),                                 /* wMaxPacketSize */                      \
    0x00                                                   /* bInterval */

static const uint8_t s_dev_desc[] = {
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_0, 0xEF, 0x02, 0x01, USBD_CDC_VID, USBD_CDC_PID, 0x0101, 0x01),
};

static const uint8_t s_cfg_desc[] = {
    USB_CONFIG_DESCRIPTOR_INIT(USBD_CDC_CONFIG_SIZE, 0x02, 0x01, USB_CONFIG_BUS_POWERED, 500),
    ISP_CDC_ACM_DESCRIPTOR_INIT(0x00, CDC_INT_EP, CDC_OUT_EP, CDC_IN_EP, CDC_MAX_MPS, 0x04),
};
_Static_assert(sizeof(s_cfg_desc) == USBD_CDC_CONFIG_SIZE, "CDC config descriptor size mismatch");

static const uint8_t s_qual_desc[] = {
    USB_DEVICE_QUALIFIER_DESCRIPTOR_INIT(USB_2_0, 0xEF, 0x02, 0x01, 0x01),
};

static const char *s_str_descs[] = {
    (const char[]){0x09, 0x04},
    "ESPWirelessProbe",
    "ESPWirelessProbe ISP",
    s_serial_str,
    "ESPWirelessProbe ISP",
};

static const uint8_t *dev_desc_cb(uint8_t speed) { (void)speed; return s_dev_desc; }
static const uint8_t *cfg_desc_cb(uint8_t speed) { (void)speed; return s_cfg_desc; }
static const uint8_t *qual_desc_cb(uint8_t speed) { (void)speed; return s_qual_desc; }
static const char *str_desc_cb(uint8_t speed, uint8_t idx)
{
    (void)speed;
    return (idx < (sizeof(s_str_descs) / sizeof(s_str_descs[0]))) ? s_str_descs[idx] : NULL;
}

static const struct usb_descriptor s_cdc_desc = {
    .device_descriptor_callback = dev_desc_cb,
    .config_descriptor_callback = cfg_desc_cb,
    .device_quality_descriptor_callback = qual_desc_cb,
    .other_speed_descriptor_callback = cfg_desc_cb,
    .string_descriptor_callback = str_desc_cb,
};

static struct usbd_interface s_intf0;
static struct usbd_interface s_intf1;

static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t s_out_buf[CDC_MAX_MPS];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t s_in_buf[WL_MAX_PAYLOAD_LEN];

static volatile bool s_configured;
static volatile bool s_stopping;
static volatile bool s_out_paused;
static volatile bool s_in_busy;
static volatile bool s_in_zlp;
static volatile bool s_low_credit_latched;
static volatile bool s_dtr;
static volatile bool s_rts;
static volatile uint32_t s_baud = 115200U;
static probe_line_coding_t s_queued_lc;
static volatile bool s_queued_lc_valid;
static probe_line_state_t s_queued_ls;
static volatile bool s_queued_ls_valid;
static struct cdc_line_coding s_cur_lc = {
    .dwDTERate = 115200U,
    .bCharFormat = 0U,
    .bParityType = 0U,
    .bDataBits = 8U,
};

static StreamBufferHandle_t s_tx_sb; /* PC -> Wireless -> RX */
static StreamBufferHandle_t s_rx_sb; /* RX -> Wireless -> PC */
static QueueHandle_t s_ctrl_q;
static TaskHandle_t s_in_task;
static portMUX_TYPE s_cdc_mux = portMUX_INITIALIZER_UNLOCKED;

static uint8_t compute_credits(void)
{
    if (!s_rx_sb) return 0U;
    const size_t free_b = xStreamBufferSpacesAvailable(s_rx_sb);
    const size_t c = free_b / CDC_CREDIT_UNIT;
    return (c > 255U) ? 255U : (uint8_t)c;
}

bool usb_cdc_mode_on_uplink_data(const uint8_t *data, uint16_t len, uint8_t *credits_out)
{
    bool accepted = true;
    if (data && len > 0U) {
        if (!s_rx_sb || xStreamBufferSpacesAvailable(s_rx_sb) < len) {
            accepted = false; /* Do not partially write; trigger WL_ACK_NACK_BUSY */
        } else {
            (void)xStreamBufferSend(s_rx_sb, data, len, 0);
            app_state_add_serial_bytes(0, len);
            if (s_in_task) {
                xTaskNotifyGive(s_in_task);
            }
        }
    }
    const uint8_t cur_credits = compute_credits();
    if (!accepted || cur_credits <= 3U) {
        portENTER_CRITICAL_SAFE(&s_cdc_mux);
        s_low_credit_latched = true;
        portEXIT_CRITICAL_SAFE(&s_cdc_mux);
    }
    if (credits_out) {
        *credits_out = cur_credits;
    }
    return accepted;
}

void usb_cdc_mode_on_peer_reconnected(void)
{
    if (s_stopping || !s_ctrl_q) {
        return;
    }
    struct cdc_line_coding lc_snap;
    bool dtr_snap;
    bool rts_snap;
    bool active;
    portENTER_CRITICAL(&s_cdc_mux);
    s_queued_lc_valid = false;
    s_queued_ls_valid = false;
    lc_snap = s_cur_lc;
    dtr_snap = s_dtr;
    rts_snap = s_rts;
    active = s_configured && !s_stopping;
    portEXIT_CRITICAL(&s_cdc_mux);

    if (!active) {
        return;
    }
    cdc_ctrl_evt_t lc_evt = {
        .type = CDC_CTRL_EVT_LINE_CODING,
        .lc = {
            .baud_rate = lc_snap.dwDTERate,
            .stop_bits = lc_snap.bCharFormat,
            .parity = lc_snap.bParityType,
            .data_bits = lc_snap.bDataBits,
        },
    };
    cdc_ctrl_evt_t ls_evt = {
        .type = CDC_CTRL_EVT_LINE_STATE,
        .ls = {
            .dtr = dtr_snap ? 1U : 0U,
            .rts = rts_snap ? 1U : 0U,
        },
    };
    (void)xQueueSend(s_ctrl_q, &lc_evt, 0);
    (void)xQueueSend(s_ctrl_q, &ls_evt, 0);
}

uint8_t usb_cdc_mode_get_credits(void)
{
    return compute_credits();
}

/* ---- CherryUSB CDC control callbacks (RUN IN ISR CONTEXT — NO BLOCKING!) ---- */
void usbd_cdc_acm_set_line_coding(uint8_t busid, uint8_t intf, struct cdc_line_coding *lc)
{
    (void)busid;
    (void)intf;
    if (!lc || !s_ctrl_q) return;
    const probe_line_coding_t next_lc = {
        .baud_rate = lc->dwDTERate,
        .stop_bits = lc->bCharFormat,
        .parity = lc->bParityType,
        .data_bits = lc->bDataBits,
    };
    portENTER_CRITICAL_SAFE(&s_cdc_mux);
    s_cur_lc = *lc;
    s_baud = lc->dwDTERate;
    if (s_queued_lc_valid &&
        s_queued_lc.baud_rate == next_lc.baud_rate &&
        s_queued_lc.stop_bits == next_lc.stop_bits &&
        s_queued_lc.parity == next_lc.parity &&
        s_queued_lc.data_bits == next_lc.data_bits) {
        portEXIT_CRITICAL_SAFE(&s_cdc_mux);
        return;
    }
    s_queued_lc = next_lc;
    s_queued_lc_valid = true;
    portEXIT_CRITICAL_SAFE(&s_cdc_mux);

    cdc_ctrl_evt_t evt = {
        .type = CDC_CTRL_EVT_LINE_CODING,
        .lc = next_lc,
    };
    BaseType_t hpw = pdFALSE;
    if (xQueueSendFromISR(s_ctrl_q, &evt, &hpw) != pdTRUE) {
        portENTER_CRITICAL_SAFE(&s_cdc_mux);
        s_queued_lc_valid = false;
        portEXIT_CRITICAL_SAFE(&s_cdc_mux);
    }
    if (hpw == pdTRUE) portYIELD_FROM_ISR();
}

void usbd_cdc_acm_get_line_coding(uint8_t busid, uint8_t intf, struct cdc_line_coding *lc)
{
    (void)busid;
    (void)intf;
    if (lc) {
        portENTER_CRITICAL_SAFE(&s_cdc_mux);
        *lc = s_cur_lc;
        portEXIT_CRITICAL_SAFE(&s_cdc_mux);
    }
}

/* CherryUSB calls set_dtr() immediately followed by set_rts() inside ONE
 * CDC_REQUEST_SET_CONTROL_LINE_STATE setup request. Queue ONE atomic event in set_rts(). */
void usbd_cdc_acm_set_dtr(uint8_t busid, uint8_t intf, bool dtr)
{
    (void)busid;
    (void)intf;
    portENTER_CRITICAL_SAFE(&s_cdc_mux);
    s_dtr = dtr;
    portEXIT_CRITICAL_SAFE(&s_cdc_mux);
}

void usbd_cdc_acm_set_rts(uint8_t busid, uint8_t intf, bool rts)
{
    (void)busid;
    (void)intf;
    if (!s_ctrl_q) {
        portENTER_CRITICAL_SAFE(&s_cdc_mux);
        s_rts = rts;
        portEXIT_CRITICAL_SAFE(&s_cdc_mux);
        return;
    }
    portENTER_CRITICAL_SAFE(&s_cdc_mux);
    s_rts = rts;
    const probe_line_state_t next_ls = {
        .dtr = s_dtr ? 1U : 0U,
        .rts = rts ? 1U : 0U,
    };
    if (s_queued_ls_valid &&
        s_queued_ls.dtr == next_ls.dtr &&
        s_queued_ls.rts == next_ls.rts) {
        portEXIT_CRITICAL_SAFE(&s_cdc_mux);
        return;
    }
    s_queued_ls = next_ls;
    s_queued_ls_valid = true;
    portEXIT_CRITICAL_SAFE(&s_cdc_mux);

    cdc_ctrl_evt_t evt = {
        .type = CDC_CTRL_EVT_LINE_STATE,
        .ls = next_ls,
    };
    BaseType_t hpw = pdFALSE;
    if (xQueueSendFromISR(s_ctrl_q, &evt, &hpw) != pdTRUE) {
        portENTER_CRITICAL_SAFE(&s_cdc_mux);
        s_queued_ls_valid = false;
        portEXIT_CRITICAL_SAFE(&s_cdc_mux);
    }
    if (hpw == pdTRUE) portYIELD_FROM_ISR();
}

void usbd_cdc_acm_send_break(uint8_t busid, uint8_t intf)
{
    (void)busid;
    (void)intf;
    if (!s_ctrl_q) return;
    cdc_ctrl_evt_t evt = {
        .type = CDC_CTRL_EVT_BREAK,
        .break_ms = 100U,
    };
    BaseType_t hpw = pdFALSE;
    (void)xQueueSendFromISR(s_ctrl_q, &evt, &hpw);
    if (hpw == pdTRUE) portYIELD_FROM_ISR();
}

static void cdc_out_cb(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    BaseType_t hpw = pdFALSE;
    if (nbytes > 0U && s_tx_sb) {
        (void)xStreamBufferSendFromISR(s_tx_sb, s_out_buf, nbytes, &hpw);
    }
    portENTER_CRITICAL_SAFE(&s_cdc_mux);
    if (s_stopping || !s_configured) {
        s_out_paused = true;
    } else if (xStreamBufferSpacesAvailable(s_tx_sb) < CDC_OUT_PAUSE_THRESH) {
        /* Hardware NAK backpressure: stop arming OUT until buffer drains.
         * Keep read length at CDC_MAX_MPS (64B) so DWC2 delivers clean packets. */
        s_out_paused = true;
    } else {
        if (usbd_ep_start_read(busid, CDC_OUT_EP, s_out_buf, CDC_MAX_MPS) == 0) {
            s_out_paused = false;
        } else {
            s_out_paused = true;
        }
    }
    portEXIT_CRITICAL_SAFE(&s_cdc_mux);
    if (hpw == pdTRUE) portYIELD_FROM_ISR();
}

static void cdc_in_cb(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)ep;
    (void)nbytes;
    bool notify = false;
    portENTER_CRITICAL_SAFE(&s_cdc_mux);
    if (s_stopping || !s_configured) {
        s_in_zlp = false;
        s_in_busy = false;
    } else if (s_in_zlp) {
        if (usbd_ep_start_write(busid, CDC_IN_EP, NULL, 0) == 0) {
            s_in_zlp = false;
        } else {
            /* Keep s_in_zlp=true so cdc_in_pump_task retries ZLP before next data packet */
            s_in_busy = false;
            notify = true;
        }
    } else {
        s_in_busy = false;
        notify = true;
    }
    portEXIT_CRITICAL_SAFE(&s_cdc_mux);
    if (notify && s_in_task) {
        BaseType_t hpw = pdFALSE;
        vTaskNotifyGiveFromISR(s_in_task, &hpw);
        if (hpw == pdTRUE) portYIELD_FROM_ISR();
    }
}

static void usb_event_cb(uint8_t busid, uint8_t event)
{
    BaseType_t hpw = pdFALSE;
    switch (event) {
    case USBD_EVENT_RESET:
        portENTER_CRITICAL_SAFE(&s_cdc_mux);
        s_configured = false;
        s_in_busy = false;
        s_in_zlp = false;
        s_out_paused = false;
        s_queued_lc_valid = false;
        s_queued_ls_valid = false;
        portEXIT_CRITICAL_SAFE(&s_cdc_mux);
        if (s_in_task) {
            vTaskNotifyGiveFromISR(s_in_task, &hpw);
        }
        break;
    case USBD_EVENT_CONFIGURED:
        portENTER_CRITICAL_SAFE(&s_cdc_mux);
        s_configured = true;
        s_in_busy = false;
        s_in_zlp = false;
        s_queued_lc_valid = false;
        s_queued_ls_valid = false;
        if (usbd_ep_start_read(busid, CDC_OUT_EP, s_out_buf, CDC_MAX_MPS) == 0) {
            s_out_paused = false;
        } else {
            s_out_paused = true;
        }
        portEXIT_CRITICAL_SAFE(&s_cdc_mux);
        if (s_in_task) {
            vTaskNotifyGiveFromISR(s_in_task, &hpw);
        }
        break;
    default:
        break;
    }
    if (hpw == pdTRUE) portYIELD_FROM_ISR();
}

static struct usbd_endpoint s_out_ep = { .ep_addr = CDC_OUT_EP, .ep_cb = cdc_out_cb };
static struct usbd_endpoint s_in_ep  = { .ep_addr = CDC_IN_EP,  .ep_cb = cdc_in_cb };

static void send_cdc_chunk_reliable(const uint8_t *chunk, uint16_t len)
{
    esp_err_t ret = ESP_OK;
    for (uint8_t attempt = 0; attempt < 5U; attempt++) {
        ret = wl_cdc_send_data(chunk, len, 3000);
        if (ret == ESP_OK) {
            app_state_add_serial_bytes((uint32_t)len, 0);
            return;
        }
        /* Stop retrying on peer offline, USB disconnect/stop, or pending ctrl command */
        if (!wl_is_peer_online() || !s_configured || s_stopping ||
            uxQueueMessagesWaiting(s_ctrl_q) > 0U) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (!s_stopping && wl_is_peer_online()) {
        ESP_LOGW(TAG, "CDC TX send(%u) failed after retries: %s", (unsigned)len, esp_err_to_name(ret));
    }
}

static void try_resume_out_ep(void)
{
    if (s_out_paused && s_configured && !s_stopping &&
        xStreamBufferSpacesAvailable(s_tx_sb) >= (CDC_OUT_PAUSE_THRESH * 2U)) {
        portENTER_CRITICAL_SAFE(&s_cdc_mux);
        if (s_out_paused && s_configured && !s_stopping) {
            if (usbd_ep_start_read(TX_USB_BUS_ID, CDC_OUT_EP, s_out_buf, CDC_MAX_MPS) == 0) {
                s_out_paused = false;
            }
        }
        portEXIT_CRITICAL_SAFE(&s_cdc_mux);
    }
}

static void flush_tx_sb_now(uint8_t *chunk)
{
    for (;;) {
        try_resume_out_ep();
        size_t n = xStreamBufferReceive(s_tx_sb, chunk, WL_MAX_PAYLOAD_LEN, 0);
        if (n == 0U) break;
        send_cdc_chunk_reliable(chunk, (uint16_t)n);
    }
    try_resume_out_ep();
}

static void cdc_tx_task(void *arg)
{
    (void)arg;
    static uint8_t chunk[WL_MAX_PAYLOAD_LEN];
    cdc_ctrl_evt_t evt;
    int64_t last_tx_us = 0;

    for (;;) {
        /* 1. Process control commands ONLY after flushing pending TX data (barrier!) */
        while (!s_stopping && xQueueReceive(s_ctrl_q, &evt, 0) == pdTRUE) {
            flush_tx_sb_now(chunk);
            app_state_set_serial_cfg(s_baud, s_dtr, s_rts);
            if (evt.type == CDC_CTRL_EVT_LINE_CODING) {
                ESP_LOGI(TAG, "[CDC_TX_CTRL] LINE_CODING baud=%lu stop=%u parity=%u bits=%u",
                         (unsigned long)evt.lc.baud_rate, evt.lc.stop_bits,
                         evt.lc.parity, evt.lc.data_bits);
                const esp_err_t cret = wl_cdc_send_ctrl(WL_CDC_CTRL_LINE_CODING, &evt.lc, sizeof(evt.lc), 1500);
                if (cret != ESP_OK) {
                    ESP_LOGW(TAG, "[CDC_TX_CTRL] LINE_CODING failed: %s (clearing dedup)", esp_err_to_name(cret));
                    portENTER_CRITICAL_SAFE(&s_cdc_mux);
                    s_queued_lc_valid = false;
                    portEXIT_CRITICAL_SAFE(&s_cdc_mux);
                }
            } else if (evt.type == CDC_CTRL_EVT_LINE_STATE) {
                ESP_LOGI(TAG, "[CDC_TX_CTRL] LINE_STATE dtr=%u rts=%u", evt.ls.dtr, evt.ls.rts);
                const esp_err_t cret = wl_cdc_send_ctrl(WL_CDC_CTRL_LINE_STATE, &evt.ls, sizeof(evt.ls), 1500);
                if (cret != ESP_OK) {
                    ESP_LOGW(TAG, "[CDC_TX_CTRL] LINE_STATE failed: %s (clearing dedup)", esp_err_to_name(cret));
                    portENTER_CRITICAL_SAFE(&s_cdc_mux);
                    s_queued_ls_valid = false;
                    portEXIT_CRITICAL_SAFE(&s_cdc_mux);
                }
            } else if (evt.type == CDC_CTRL_EVT_BREAK) {
                ESP_LOGI(TAG, "[CDC_TX_CTRL] SEND_BREAK ms=%u", evt.break_ms);
                const esp_err_t cret = wl_cdc_send_ctrl(WL_CDC_CTRL_SEND_BREAK, &evt.break_ms, sizeof(evt.break_ms), 1500);
                if (cret != ESP_OK) {
                    ESP_LOGW(TAG, "[CDC_TX_CTRL] SEND_BREAK failed: %s", esp_err_to_name(cret));
                }
            }
        }

        if (s_stopping) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        /* 2. Resume USB OUT if hardware backpressure was active and space freed */
        try_resume_out_ep();

        /* 3. Coalesce outgoing PC bytes into up to WL_MAX_PAYLOAD_LEN (1440B) chunks.
         * On idle timeout, flush any un-ACKed sliding-window tail promptly. */
        size_t got = xStreamBufferReceive(s_tx_sb, chunk, sizeof(chunk), pdMS_TO_TICKS(10));
        if (got == 0U) {
            (void)wl_cdc_flush(300);
            continue;
        }
        /* Flush short SLIP frames or <64B packets after idle with 0 ms wait */
        const int64_t now_us = esp_timer_get_time();
        const bool fast_flush = (got <= 64U && chunk[got - 1U] == 0xC0U) ||
                                (got < 64U && (now_us - last_tx_us) >= CDC_IDLE_FLUSH_US);
        if (!fast_flush) {
            while (got < sizeof(chunk)) {
                if (uxQueueMessagesWaiting(s_ctrl_q) > 0U || s_stopping) {
                    break; /* Stop coalescing so baud/DTR/RTS barrier executes immediately */
                }
                const size_t more = xStreamBufferReceive(s_tx_sb, &chunk[got],
                                                         sizeof(chunk) - got, 1);
                if (more == 0U) {
                    break;
                }
                got += more;
            }
        }
        send_cdc_chunk_reliable(chunk, (uint16_t)got);
        try_resume_out_ep();
        last_tx_us = esp_timer_get_time();
    }
}

static void maybe_send_credit_update(void)
{
    bool should_try = false;
    /* Clear latch BEFORE checking credits so a concurrent Wi-Fi RX fill re-latches cleanly */
    portENTER_CRITICAL_SAFE(&s_cdc_mux);
    if (s_low_credit_latched) {
        should_try = true;
        s_low_credit_latched = false;
    }
    portEXIT_CRITICAL_SAFE(&s_cdc_mux);
    if (!should_try) {
        return;
    }

    const uint8_t c = compute_credits();
    if (c < 6U || wl_sys_send_credit_update(c) != ESP_OK || compute_credits() <= 3U) {
        portENTER_CRITICAL_SAFE(&s_cdc_mux);
        s_low_credit_latched = true;
        portEXIT_CRITICAL_SAFE(&s_cdc_mux);
    }
}

static void cdc_in_pump_task(void *arg)
{
    (void)arg;
    size_t pending_len = 0U;
    for (;;) {
        if (s_stopping) {
            pending_len = 0U;
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
            continue;
        }
        if (!s_configured || s_in_busy) {
            maybe_send_credit_update();
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
            continue;
        }

        /* Priority 1: retry any pending ZLP before sending the next data chunk */
        if (s_in_zlp) {
            bool zlp_ok = false;
            portENTER_CRITICAL_SAFE(&s_cdc_mux);
            if (s_configured && !s_stopping && !s_in_busy && s_in_zlp) {
                s_in_busy = true;
                if (usbd_ep_start_write(TX_USB_BUS_ID, CDC_IN_EP, NULL, 0) == 0) {
                    s_in_zlp = false;
                    zlp_ok = true;
                } else {
                    s_in_busy = false;
                }
            }
            portEXIT_CRITICAL_SAFE(&s_cdc_mux);
            if (!zlp_ok) {
                vTaskDelay(1);
            }
            continue;
        }

        /* Priority 2: hold already-dequeued s_in_buf across transient IN failures (zero data loss) */
        if (pending_len == 0U) {
            pending_len = xStreamBufferReceive(s_rx_sb, s_in_buf, sizeof(s_in_buf), pdMS_TO_TICKS(10));
        }
        if (pending_len > 0U) {
            bool started = false;
            portENTER_CRITICAL_SAFE(&s_cdc_mux);
            if (s_configured && !s_stopping && !s_in_busy && !s_in_zlp) {
                s_in_zlp = ((pending_len % CDC_MAX_MPS) == 0U);
                s_in_busy = true;
                if (usbd_ep_start_write(TX_USB_BUS_ID, CDC_IN_EP, s_in_buf, (uint32_t)pending_len) == 0) {
                    started = true;
                } else {
                    s_in_busy = false;
                    s_in_zlp = false;
                }
            }
            portEXIT_CRITICAL_SAFE(&s_cdc_mux);
            if (started) {
                pending_len = 0U;
                maybe_send_credit_update();
            } else {
                vTaskDelay(1);
            }
        } else {
            maybe_send_credit_update();
        }
    }
}

esp_err_t usb_cdc_mode_start(void)
{
    uint8_t mac[6] = {0};
    wl_get_local_mac(mac);
    snprintf(s_serial_str, sizeof(s_serial_str), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    s_tx_sb = xStreamBufferCreate(CDC_SB_SIZE, 1);
    s_rx_sb = xStreamBufferCreate(CDC_SB_SIZE, 1);
    s_ctrl_q = xQueueCreate(16, sizeof(cdc_ctrl_evt_t));
    if (!s_tx_sb || !s_rx_sb || !s_ctrl_q) {
        return ESP_ERR_NO_MEM;
    }

    usbd_desc_register(TX_USB_BUS_ID, &s_cdc_desc);
    usbd_add_interface(TX_USB_BUS_ID, usbd_cdc_acm_init_intf(TX_USB_BUS_ID, &s_intf0));
    usbd_add_interface(TX_USB_BUS_ID, usbd_cdc_acm_init_intf(TX_USB_BUS_ID, &s_intf1));
    usbd_add_endpoint(TX_USB_BUS_ID, &s_out_ep);
    usbd_add_endpoint(TX_USB_BUS_ID, &s_in_ep);
    usbd_initialize(TX_USB_BUS_ID, (uintptr_t)ESP_USBD_BASE, usb_event_cb);

    xTaskCreatePinnedToCore(cdc_tx_task, "cdc_tx", 4096, NULL, 10, NULL, 0);
    xTaskCreatePinnedToCore(cdc_in_pump_task, "cdc_in", 4096, NULL, 9, &s_in_task, 0);

    ESP_LOGI(TAG, "USB CDC-ACM ISP mode started (303A:8301, ser=%s)", s_serial_str);
    return ESP_OK;
}

void usb_cdc_mode_stop(void)
{
    portENTER_CRITICAL(&s_cdc_mux);
    s_stopping = true;
    s_configured = false;
    portEXIT_CRITICAL(&s_cdc_mux);
    vTaskDelay(pdMS_TO_TICKS(15));
    usbd_deinitialize(TX_USB_BUS_ID);
}
