#include "usb_dap_mode.h"

#include <stdio.h>
#include <string.h>

#include "app_state.h"
#include "dap_defs.h"
#include "dap_measure.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "tx_board.h"
#include "usbd_core.h"
#include "wireless_link.h"

static const char *TAG = "usb_dap";

#define DAP_IN_EP                      0x81U
#define DAP_OUT_EP                     0x02U
#define USBD_VID                       0x0D28U
#define USBD_PID                       0x0204U
#define USBD_BCD_DEVICE                0x0103U
#define USBD_MAX_POWER                 500U
#define USB_CONFIG_SIZE                (9 + 9 + 7 + 7)
#define USBD_MSOS_VENDOR_CODE          0x20U
#define MSOSV1_STR_LEN                 18U
#define MSOSV1_COMPAT_LEN              40U
#define MSOSV1_PROP_NAME_LEN           42U
#define MSOSV1_PROP_DATA_LEN           80U
#define MSOSV1_PROP_SEC_LEN            (4 + 4 + 2 + MSOSV1_PROP_NAME_LEN + 4 + MSOSV1_PROP_DATA_LEN)
#define MSOSV1_PROP_DESC_LEN           (10 + MSOSV1_PROP_SEC_LEN)

#define DAP_COMPAT_DEFER_US            2000LL
#define DAP_COMPAT_PADDED_DEFER_US     10000LL
#define DAP_REMOTE_TIMEOUT_MS          8000U
#define DAP_REQ_QUEUE_DEPTH            4U

typedef struct {
    uint16_t packet_size;
    bool compat;
} dap_mode_opt_t;

typedef struct {
    uint16_t len;
    uint8_t gen;
    uint8_t data[DAP_PACKET_SIZE];
} dap_pkt_item_t;

static const dap_mode_opt_t s_mode_opts[] = {
    {64U, false},
    {256U, false},
    {1024U, false},
    {256U, true},
    {1024U, true},
};

static volatile uint16_t s_pkt_size = DAP_PACKET_SIZE;
static volatile bool s_pkt_compat;
static volatile bool s_size_locked;
static volatile bool s_controls_locked;
static volatile uint8_t s_session_gen = 1U;
static volatile bool s_abort_pending;

static QueueHandle_t s_req_q;
static QueueHandle_t s_resp_q;
static TaskHandle_t s_dap_task;

static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t s_out_buf[DAP_USB_EP_MPS];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t s_in_buf[DAP_PACKET_SIZE];
static portMUX_TYPE s_usb_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_out_idle = true;
static volatile bool s_in_idle = true;
static volatile bool s_in_zlp_pending;

static uint8_t s_rx_acc[DAP_PACKET_SIZE];
static uint16_t s_rx_acc_len;
static uint16_t s_compat_complete_len;
static int64_t s_compat_complete_us;
static uint8_t s_compat_host_mode; /* 0=unknown, 1=compact, 2=padded */

static char s_serial_str[13] = "000000000000";

static const uint8_t s_dev_desc[] = {
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_0, 0x00, 0x00, 0x00, USBD_VID, USBD_PID, USBD_BCD_DEVICE, 0x01),
};

static const uint8_t s_cfg_desc[] = {
    USB_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE, 0x01, 0x01, USB_CONFIG_BUS_POWERED, USBD_MAX_POWER),
    USB_INTERFACE_DESCRIPTOR_INIT(0x00, 0x00, 0x02, 0xFF, 0x00, 0x00, 0x04),
    USB_ENDPOINT_DESCRIPTOR_INIT(DAP_OUT_EP, USB_ENDPOINT_TYPE_BULK, DAP_USB_EP_MPS, 0x00),
    USB_ENDPOINT_DESCRIPTOR_INIT(DAP_IN_EP, USB_ENDPOINT_TYPE_BULK, DAP_USB_EP_MPS, 0x00),
};

static const uint8_t s_qual_desc[] = {
    USB_DEVICE_QUALIFIER_DESCRIPTOR_INIT(USB_2_0, 0x00, 0x00, 0x00, 0x01),
};

static __ALIGN_BEGIN const uint8_t s_msosv1_str[] = {
    MSOSV1_STR_LEN, USB_DESCRIPTOR_TYPE_STRING,
    'M', 0, 'S', 0, 'F', 0, 'T', 0, '1', 0, '0', 0, '0', 0,
    USBD_MSOS_VENDOR_CODE, 0,
};

static __ALIGN_BEGIN const uint8_t s_msosv1_compat[] = {
    DBVAL(MSOSV1_COMPAT_LEN), WBVAL(0x0100), WBVAL(0x0004),
    0x01, 0, 0, 0, 0, 0, 0, 0,
    0x00, 0x01,
    'W', 'I', 'N', 'U', 'S', 'B', 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0,
};

static __ALIGN_BEGIN const uint8_t s_msosv1_prop[] = {
    DBVAL(MSOSV1_PROP_DESC_LEN), WBVAL(0x0100), WBVAL(0x0005), WBVAL(0x0001),
    DBVAL(MSOSV1_PROP_SEC_LEN),
    DBVAL(WINUSB_PROP_DATA_TYPE_REG_MULTI_SZ),
    WBVAL(MSOSV1_PROP_NAME_LEN),
    'D', 0, 'e', 0, 'v', 0, 'i', 0, 'c', 0, 'e', 0,
    'I', 0, 'n', 0, 't', 0, 'e', 0, 'r', 0, 'f', 0, 'a', 0, 'c', 0, 'e', 0,
    'G', 0, 'U', 0, 'I', 0, 'D', 0, 's', 0, 0, 0,
    DBVAL(MSOSV1_PROP_DATA_LEN),
    '{', 0,
    'C', 0, 'D', 0, 'B', 0, '3', 0, 'B', 0, '5', 0, 'A', 0, 'D', 0, '-', 0,
    '2', 0, '9', 0, '3', 0, 'B', 0, '-', 0,
    '4', 0, '6', 0, '6', 0, '3', 0, '-', 0,
    'A', 0, 'A', 0, '3', 0, '6', 0, '-', 0,
    '1', 0, 'A', 0, 'A', 0, 'E', 0, '4', 0, '6', 0, '4', 0, '6', 0,
    '3', 0, '7', 0, '7', 0, '6', 0,
    '}', 0, 0, 0, 0, 0,
};

static const uint8_t *s_msosv1_props[] = { s_msosv1_prop };

static const struct usb_msosv1_descriptor s_msosv1_desc = {
    .string = s_msosv1_str,
    .vendor_code = USBD_MSOS_VENDOR_CODE,
    .compat_id = s_msosv1_compat,
    .comp_id_property = s_msosv1_props,
};

static const char *s_str_descs[] = {
    (const char[]){0x09, 0x04},
    DAP_VENDOR_NAME,
    DAP_PRODUCT_NAME,
    s_serial_str,
    "CMSIS-DAP v2",
};

static const uint8_t *dev_desc_cb(uint8_t speed) { (void)speed; return s_dev_desc; }
static const uint8_t *cfg_desc_cb(uint8_t speed) { (void)speed; return s_cfg_desc; }
static const uint8_t *qual_desc_cb(uint8_t speed) { (void)speed; return s_qual_desc; }
static const char *str_desc_cb(uint8_t speed, uint8_t idx)
{
    (void)speed;
    return (idx < (sizeof(s_str_descs) / sizeof(s_str_descs[0]))) ? s_str_descs[idx] : NULL;
}

static const struct usb_descriptor s_usb_desc = {
    .device_descriptor_callback = dev_desc_cb,
    .config_descriptor_callback = cfg_desc_cb,
    .device_quality_descriptor_callback = qual_desc_cb,
    .other_speed_descriptor_callback = cfg_desc_cb,
    .string_descriptor_callback = str_desc_cb,
    .msosv1_descriptor = &s_msosv1_desc,
};

static struct usbd_interface s_dap_intf;

static void acc_reset(void)
{
    s_rx_acc_len = 0;
    s_compat_complete_len = 0;
    s_compat_complete_us = 0;
}

static void session_reset_state(bool bump_gen)
{
    if (bump_gen) {
        s_session_gen++;
    }
    s_size_locked = false;
    s_controls_locked = false;
    acc_reset();
    s_compat_host_mode = 0U;
    app_state_set_dap_state(APP_DAP_STATE_READY);
}

static void start_out_if_ready(void)
{
    if (!s_out_idle || !s_req_q) {
        return;
    }
    if (uxQueueSpacesAvailable(s_req_q) == 0U) {
        return;
    }
    s_out_idle = false;
    /* ALWAYS read 64B (FS MPS) so DWC2 never concatenates pipelined OUT packets */
    usbd_ep_start_read(TX_USB_BUS_ID, DAP_OUT_EP, s_out_buf, DAP_USB_EP_MPS);
}

static void start_in_if_ready(void)
{
    if (!s_in_idle || !s_resp_q) {
        return;
    }
    static dap_pkt_item_t tx_pkt;
    if (xPortInIsrContext()) {
        BaseType_t hpw = pdFALSE;
        if (xQueueReceiveFromISR(s_resp_q, &tx_pkt, &hpw) != pdTRUE) {
            return;
        }
    } else {
        if (xQueueReceive(s_resp_q, &tx_pkt, 0) != pdTRUE) {
            return;
        }
    }
    memcpy(s_in_buf, tx_pkt.data, tx_pkt.len);
    const uint16_t limit = s_pkt_size;
    s_in_zlp_pending = (tx_pkt.len > 0U && tx_pkt.len < DAP_PACKET_SIZE &&
                        tx_pkt.len < limit && ((tx_pkt.len % DAP_USB_EP_MPS) == 0U));
    s_in_idle = false;
    usbd_ep_start_write(TX_USB_BUS_ID, DAP_IN_EP, s_in_buf, tx_pkt.len);
}

static void notify_dap_task_isr(BaseType_t *hpw)
{
    if (s_dap_task) {
        vTaskNotifyGiveFromISR(s_dap_task, hpw);
    }
}

static void enqueue_req_isr(const uint8_t *data, uint16_t len, BaseType_t *hpw)
{
    if (len == 0U) {
        return;
    }
    if (data[0] == ID_DAP_TransferAbort) {
        s_abort_pending = true;
        notify_dap_task_isr(hpw);
        return;
    }
    if (len >= 2U && data[0] == ID_DAP_Info && data[1] == DAP_ID_PACKET_SIZE) {
        s_size_locked = true;
        s_compat_host_mode = 0U;
        app_state_set_dap_state(APP_DAP_STATE_SETUP);
    }
    /* Do NOT bump s_session_gen in ISR on ID_DAP_Disconnect; task resets after executing it */
    static dap_pkt_item_t rx_pkt;
    rx_pkt.len = len;
    rx_pkt.gen = s_session_gen;
    memcpy(rx_pkt.data, data, len);
    (void)xQueueSendFromISR(s_req_q, &rx_pkt, hpw);
    notify_dap_task_isr(hpw);
}

static void acc_flush_isr(BaseType_t *hpw)
{
    uint16_t len = s_compat_complete_len;
    if (len == 0U || len > s_rx_acc_len) {
        len = s_rx_acc_len;
    }
    acc_reset();
    enqueue_req_isr(s_rx_acc, len, hpw);
}

static void normal_on_out_isr(uint32_t nbytes, BaseType_t *hpw)
{
    if (nbytes > DAP_USB_EP_MPS) {
        nbytes = DAP_USB_EP_MPS;
    }
    const uint16_t limit = s_pkt_size;
    if (nbytes == 0U) {
        if (s_rx_acc_len > 0U) {
            acc_flush_isr(hpw);
        }
        return;
    }
    if (s_rx_acc_len == 0U && s_out_buf[0] == ID_DAP_TransferAbort) {
        s_abort_pending = true;
        notify_dap_task_isr(hpw);
        return;
    }
    if ((s_rx_acc_len + nbytes) > limit) {
        acc_flush_isr(hpw);
    }
    memcpy(&s_rx_acc[s_rx_acc_len], s_out_buf, nbytes);
    s_rx_acc_len = (uint16_t)(s_rx_acc_len + nbytes);

    uint16_t needed = 0;
    const dap_measure_state_t st = dap_measure_request(s_rx_acc, s_rx_acc_len, limit, &needed);
    if (st == DAP_MEASURE_COMPLETE) {
        s_compat_complete_len = needed;
        acc_flush_isr(hpw);
    } else if (st == DAP_MEASURE_INVALID || nbytes < DAP_USB_EP_MPS || s_rx_acc_len >= limit) {
        acc_flush_isr(hpw);
    }
}

static void compat_on_out_isr(uint32_t nbytes, BaseType_t *hpw)
{
    if (nbytes > DAP_USB_EP_MPS) {
        nbytes = DAP_USB_EP_MPS;
    }
    const uint16_t limit = s_pkt_size;
    if (nbytes == 0U) {
        acc_flush_isr(hpw);
        return;
    }
    if (s_rx_acc_len == 0U && s_out_buf[0] == ID_DAP_TransferAbort) {
        s_abort_pending = true;
        notify_dap_task_isr(hpw);
        return;
    }
    if ((s_rx_acc_len + nbytes) > limit) {
        acc_flush_isr(hpw);
    }
    memcpy(&s_rx_acc[s_rx_acc_len], s_out_buf, nbytes);
    s_rx_acc_len = (uint16_t)(s_rx_acc_len + nbytes);

    if (s_compat_complete_len != 0U) {
        s_compat_host_mode = 2U; /* padded */
        s_compat_complete_us = esp_timer_get_time();
        if (nbytes < DAP_USB_EP_MPS || s_rx_acc_len >= limit) {
            acc_flush_isr(hpw);
        }
        return;
    }

    uint16_t needed = 0;
    const dap_measure_state_t st = dap_measure_request(s_rx_acc, s_rx_acc_len, limit, &needed);
    if (st == DAP_MEASURE_COMPLETE) {
        s_compat_complete_len = needed;
        s_compat_complete_us = esp_timer_get_time();
        if (nbytes < DAP_USB_EP_MPS || s_rx_acc_len >= limit || s_compat_host_mode == 1U) {
            acc_flush_isr(hpw);
        } else {
            notify_dap_task_isr(hpw);
        }
    } else if (st == DAP_MEASURE_INVALID || nbytes < DAP_USB_EP_MPS || s_rx_acc_len >= limit) {
        acc_flush_isr(hpw);
    }
}

static void dap_out_cb(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid;
    (void)ep;
    BaseType_t hpw = pdFALSE;
    if (nbytes > DAP_USB_EP_MPS) {
        nbytes = DAP_USB_EP_MPS;
    }
    portENTER_CRITICAL_SAFE(&s_usb_mux);
    if (s_pkt_compat) {
        compat_on_out_isr(nbytes, &hpw);
    } else {
        normal_on_out_isr(nbytes, &hpw);
    }
    s_out_idle = true;
    start_out_if_ready();
    portEXIT_CRITICAL_SAFE(&s_usb_mux);
    if (hpw == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

static void dap_in_cb(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)busid;
    (void)ep;
    (void)nbytes;
    portENTER_CRITICAL_SAFE(&s_usb_mux);
    if (s_in_zlp_pending) {
        s_in_zlp_pending = false;
        usbd_ep_start_write(TX_USB_BUS_ID, DAP_IN_EP, NULL, 0);
        portEXIT_CRITICAL_SAFE(&s_usb_mux);
        return;
    }
    s_in_idle = true;
    start_in_if_ready();
    portEXIT_CRITICAL_SAFE(&s_usb_mux);
}

static void usb_event_cb(uint8_t busid, uint8_t event)
{
    (void)busid;
    portENTER_CRITICAL_SAFE(&s_usb_mux);
    switch (event) {
    case USBD_EVENT_RESET:
        s_out_idle = true;
        s_in_idle = true;
        s_in_zlp_pending = false;
        session_reset_state(true);
        if (s_req_q) xQueueReset(s_req_q);
        if (s_resp_q) xQueueReset(s_resp_q);
        break;
    case USBD_EVENT_CONFIGURED:
        s_out_idle = true;
        s_in_idle = true;
        start_out_if_ready();
        break;
    default:
        break;
    }
    portEXIT_CRITICAL_SAFE(&s_usb_mux);
}

static struct usbd_endpoint s_out_ep = { .ep_addr = DAP_OUT_EP, .ep_cb = dap_out_cb };
static struct usbd_endpoint s_in_ep  = { .ep_addr = DAP_IN_EP,  .ep_cb = dap_in_cb };

static uint16_t make_info_str(const char *s, uint8_t *resp)
{
    const size_t len = strlen(s) + 1U;
    resp[0] = ID_DAP_Info;
    resp[1] = (uint8_t)len;
    memcpy(&resp[2], s, len);
    return (uint16_t)(2U + len);
}

static bool handle_local_cmd(const uint8_t *req, uint16_t req_len, uint8_t *resp, uint16_t *resp_len)
{
    if (req_len == 0U) return false;
    if (req[0] == ID_DAP_HostStatus) {
        resp[0] = ID_DAP_HostStatus;
        resp[1] = DAP_OK;
        *resp_len = 2U;
        return true;
    }
    if (req[0] != ID_DAP_Info) {
        return false;
    }
    if (req_len < 2U) {
        resp[0] = ID_DAP_Info;
        resp[1] = 0U;
        *resp_len = 2U;
        return true;
    }
    switch (req[1]) {
    case DAP_ID_VENDOR:          *resp_len = make_info_str(DAP_VENDOR_NAME, resp); return true;
    case DAP_ID_PRODUCT:         *resp_len = make_info_str(DAP_PRODUCT_NAME, resp); return true;
    case DAP_ID_SER_NUM:         *resp_len = make_info_str(s_serial_str, resp); return true;
    case DAP_ID_DAP_FW_VER:      *resp_len = make_info_str(DAP_FW_VERSION, resp); return true;
    case DAP_ID_CAPABILITIES:
        resp[0] = ID_DAP_Info; resp[1] = 1U;
        resp[2] = DAP_CAP_SWD | DAP_CAP_JTAG | DAP_CAP_ATOMIC_COMMANDS;
        *resp_len = 3U;
        return true;
    case DAP_ID_TIMESTAMP_CLOCK:
        resp[0] = ID_DAP_Info; resp[1] = 4U;
        resp[2] = (uint8_t)(DAP_TIMESTAMP_CLOCK_HZ >> 0);
        resp[3] = (uint8_t)(DAP_TIMESTAMP_CLOCK_HZ >> 8);
        resp[4] = (uint8_t)(DAP_TIMESTAMP_CLOCK_HZ >> 16);
        resp[5] = (uint8_t)(DAP_TIMESTAMP_CLOCK_HZ >> 24);
        *resp_len = 6U;
        return true;
    case DAP_ID_PACKET_COUNT:
        resp[0] = ID_DAP_Info; resp[1] = 1U; resp[2] = DAP_PACKET_QUEUE_COUNT;
        *resp_len = 3U;
        return true;
    case DAP_ID_PACKET_SIZE: {
        s_size_locked = true;
        const uint16_t sz = s_pkt_size;
        resp[0] = ID_DAP_Info; resp[1] = 2U;
        resp[2] = (uint8_t)(sz & 0xFFU);
        resp[3] = (uint8_t)((sz >> 8) & 0xFFU);
        *resp_len = 4U;
        app_state_set_dap_state(APP_DAP_STATE_SETUP);
        return true;
    }
    default:
        resp[0] = ID_DAP_Info; resp[1] = 0U; *resp_len = 2U;
        return true;
    }
}

static bool is_target_cmd(uint8_t id)
{
    switch (id) {
    case ID_DAP_Connect:
    case ID_DAP_Transfer:
    case ID_DAP_TransferBlock:
    case ID_DAP_WriteABORT:
    case ID_DAP_SWJ_Pins:
    case ID_DAP_SWJ_Clock:
    case ID_DAP_SWJ_Sequence:
    case ID_DAP_SWD_Sequence:
    case ID_DAP_JTAG_Sequence:
    case ID_DAP_JTAG_Configure:
    case ID_DAP_JTAG_IDCODE:
        return true;
    default:
        return false;
    }
}

static void dap_tx_task(void *arg)
{
    (void)arg;
    static dap_pkt_item_t req;
    static dap_pkt_item_t resp;

    for (;;) {
        if (s_abort_pending) {
            s_abort_pending = false;
            (void)wl_dap_send_abort(s_session_gen);
        }

        if (s_pkt_compat && s_compat_complete_len != 0U) {
            const int64_t elapsed = esp_timer_get_time() - s_compat_complete_us;
            const int64_t defer = (s_compat_host_mode == 2U) ? DAP_COMPAT_PADDED_DEFER_US : DAP_COMPAT_DEFER_US;
            if (elapsed >= defer) {
                if (s_size_locked && s_compat_host_mode == 0U) {
                    s_compat_host_mode = 1U;
                }
                portENTER_CRITICAL_SAFE(&s_usb_mux);
                uint16_t flen = s_compat_complete_len;
                if (flen == 0U || flen > s_rx_acc_len) flen = s_rx_acc_len;
                uint8_t tmp[DAP_PACKET_SIZE];
                memcpy(tmp, s_rx_acc, flen);
                acc_reset();
                portEXIT_CRITICAL_SAFE(&s_usb_mux);

                req.len = flen;
                req.gen = s_session_gen;
                memcpy(req.data, tmp, flen);
                (void)xQueueSend(s_req_q, &req, 0);
            } else {
                vTaskDelay(1);
                continue;
            }
        }

        if (xQueueReceive(s_req_q, &req, 0) != pdTRUE) {
            const TickType_t w = pdMS_TO_TICKS(5);
            (void)ulTaskNotifyTake(pdTRUE, w ? w : 1);
            continue;
        }

        uint16_t rlen = 0;
        if (handle_local_cmd(req.data, req.len, resp.data, &rlen)) {
            resp.len = rlen;
        } else {
            if (is_target_cmd(req.data[0])) {
                s_size_locked = true;
                s_controls_locked = true;
                app_state_set_dap_state(APP_DAP_STATE_ACTIVE);
            }
            rlen = sizeof(resp.data);
            const esp_err_t ret = wl_dap_exchange(req.data, req.len, resp.data, &rlen,
                                                  req.gen, DAP_REMOTE_TIMEOUT_MS);
            if (ret == ESP_OK) {
                resp.len = rlen;
            } else {
                ESP_LOGW(TAG, "DAP exchange failed: %s", esp_err_to_name(ret));
                resp.data[0] = req.data[0];
                resp.data[1] = DAP_ERROR;
                resp.len = 2U;
            }
            if (req.data[0] == ID_DAP_Disconnect) {
                portENTER_CRITICAL_SAFE(&s_usb_mux);
                session_reset_state(false);
                portEXIT_CRITICAL_SAFE(&s_usb_mux);
            }
        }

        if (resp.len > 0U && resp.gen == 0U) {
            resp.gen = req.gen;
        }
        if (resp.len > 0U) {
            (void)xQueueSend(s_resp_q, &resp, pdMS_TO_TICKS(50));
        }

        portENTER_CRITICAL_SAFE(&s_usb_mux);
        start_out_if_ready();
        start_in_if_ready();
        portEXIT_CRITICAL_SAFE(&s_usb_mux);
    }
}

esp_err_t usb_dap_mode_start(uint16_t packet_size, bool compat)
{
    uint8_t mac[6] = {0};
    wl_get_local_mac(mac);
    snprintf(s_serial_str, sizeof(s_serial_str), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    s_pkt_size = (packet_size == 64U || packet_size == 256U || packet_size == 1024U) ? packet_size : 1024U;
    s_pkt_compat = (s_pkt_size > 64U) ? compat : false;

    s_req_q = xQueueCreate(DAP_REQ_QUEUE_DEPTH, sizeof(dap_pkt_item_t));
    s_resp_q = xQueueCreate(DAP_REQ_QUEUE_DEPTH, sizeof(dap_pkt_item_t));
    if (!s_req_q || !s_resp_q) {
        return ESP_ERR_NO_MEM;
    }

    usbd_desc_register(TX_USB_BUS_ID, &s_usb_desc);
    usbd_add_interface(TX_USB_BUS_ID, &s_dap_intf);
    usbd_add_endpoint(TX_USB_BUS_ID, &s_out_ep);
    usbd_add_endpoint(TX_USB_BUS_ID, &s_in_ep);
    usbd_initialize(TX_USB_BUS_ID, (uintptr_t)ESP_USBD_BASE, usb_event_cb);

    xTaskCreatePinnedToCore(dap_tx_task, "dap_tx", 8192, NULL, 10, &s_dap_task, 0);
    ESP_LOGI(TAG, "USB CMSIS-DAP v2 started (0D28:0204, pkt=%u%s, ser=%s)",
             s_pkt_size, s_pkt_compat ? "-compat" : "", s_serial_str);
    return ESP_OK;
}

void usb_dap_mode_stop(void)
{
    usbd_deinitialize(TX_USB_BUS_ID);
}

bool usb_dap_mode_cycle_packet_size(uint16_t *new_size, bool *new_compat)
{
    if (s_size_locked || s_controls_locked) {
        return false;
    }
    const size_t n = sizeof(s_mode_opts) / sizeof(s_mode_opts[0]);
    size_t idx = 0;
    for (size_t i = 0; i < n; i++) {
        if (s_mode_opts[i].packet_size == s_pkt_size && s_mode_opts[i].compat == s_pkt_compat) {
            idx = (i + 1U) % n;
            break;
        }
    }
    s_pkt_size = s_mode_opts[idx].packet_size;
    s_pkt_compat = s_mode_opts[idx].compat;
    portENTER_CRITICAL_SAFE(&s_usb_mux);
    acc_reset();
    portEXIT_CRITICAL_SAFE(&s_usb_mux);
    app_state_set_dap_mode(s_pkt_size, s_pkt_compat);
    if (new_size) *new_size = s_pkt_size;
    if (new_compat) *new_compat = s_pkt_compat;
    return true;
}

bool usb_dap_mode_set_packet_size(uint16_t packet_size, bool compat)
{
    if (s_size_locked || s_controls_locked) {
        return false;
    }
    if (packet_size != 64U && packet_size != 256U && packet_size != 1024U) {
        return false;
    }
    s_pkt_size = packet_size;
    s_pkt_compat = (packet_size > 64U) ? compat : false;
    portENTER_CRITICAL_SAFE(&s_usb_mux);
    acc_reset();
    portEXIT_CRITICAL_SAFE(&s_usb_mux);
    app_state_set_dap_mode(s_pkt_size, s_pkt_compat);
    return true;
}

bool usb_dap_mode_are_controls_locked(void) { return s_controls_locked; }
bool usb_dap_mode_is_size_locked(void) { return s_size_locked; }
