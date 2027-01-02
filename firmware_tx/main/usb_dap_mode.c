#include "usb_dap_mode.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_state.h"
#include "dap_defs.h"
#include "dap_measure.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tx_board.h"
#include "usbd_core.h"
#include "wireless_link.h"

static const char *TAG = "usb_dap";

#define DAP_IN_EP                      0x81U
#define DAP_OUT_EP                     0x02U
#define USBD_VID                       0x0D28U
#define USBD_PID                       0x0204U
#define USBD_BCD_DEVICE                0x0105U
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
#define DAP_REQ_QUEUE_DEPTH            8U
#define DAP_REQ_QUEUE_MASK             (DAP_REQ_QUEUE_DEPTH - 1U)
#define DAP_INFLIGHT_MAX               4U
#define DAP_INFLIGHT_SLOTS             8U
#define DAP_RETRY_SLICE_MS             400U
#define DAP_RETRY_MAX                  16U

typedef struct {
    uint16_t packet_size;
    bool compat;
} dap_mode_opt_t;

typedef struct {
    uint16_t len;
    uint8_t gen;
    uint8_t data[DAP_PACKET_SIZE];
} dap_pkt_item_t;

typedef struct {
    uint8_t seq;
    uint8_t gen;
    uint8_t retries;
    uint8_t resp_ready;
    uint8_t is_queued;
    uint16_t req_len;
    uint16_t resp_len;
    TickType_t sent_tick;
    uint8_t req_data[DAP_PACKET_SIZE];
    uint8_t resp_data[DAP_PACKET_SIZE];
} dap_inflight_slot_t;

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

/* On-demand request/response ring buffers (allocated only in DAP mode to save ~34 KiB RAM in USB_ISP mode) */
static dap_pkt_item_t *s_req_ring;
static uint8_t s_req_head;
static uint8_t s_req_tail;
static volatile uint8_t s_req_count;

static dap_pkt_item_t *s_resp_ring;
static uint8_t s_resp_head;
static uint8_t s_resp_tail;
static volatile uint8_t s_resp_count;

static dap_inflight_slot_t *s_inflight;
static uint8_t s_inflight_cnt;

static TaskHandle_t s_dap_task;

static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t s_out_buf[DAP_USB_EP_MPS];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t s_in_buf[DAP_PACKET_SIZE];
static portMUX_TYPE s_usb_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_configured;
static volatile bool s_out_idle = true;
static volatile bool s_in_idle = true;
static volatile bool s_in_zlp_pending;
static volatile bool s_stopping;

static uint8_t s_rx_acc[DAP_PACKET_SIZE];
static uint16_t s_rx_acc_len;
static uint16_t s_rx_acc_needed;
static volatile uint16_t s_compat_complete_len;
static volatile int64_t s_compat_complete_us;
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
    s_rx_acc_needed = 0;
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
    if (s_stopping || !s_configured || !s_out_idle || s_req_count >= DAP_REQ_QUEUE_DEPTH) {
        return;
    }
    /* ALWAYS read 64B (FS MPS) so DWC2 never concatenates pipelined OUT packets */
    if (usbd_ep_start_read(TX_USB_BUS_ID, DAP_OUT_EP, s_out_buf, DAP_USB_EP_MPS) == 0) {
        s_out_idle = false;
    }
}

static void start_in_if_ready(void)
{
    if (s_stopping || !s_configured || !s_in_idle) {
        return;
    }
    /* Priority 1: retry any pending ZLP before sending the next response packet */
    if (s_in_zlp_pending) {
        s_in_idle = false;
        if (usbd_ep_start_write(TX_USB_BUS_ID, DAP_IN_EP, NULL, 0) == 0) {
            s_in_zlp_pending = false;
        } else {
            s_in_idle = true;
        }
        return;
    }
    if (s_resp_count == 0U) {
        return;
    }
    dap_pkt_item_t *tx_pkt = &s_resp_ring[s_resp_tail];
    const uint16_t len = tx_pkt->len;
    memcpy(s_in_buf, tx_pkt->data, len);
    const uint16_t limit = s_pkt_size;
    const bool zlp = (len > 0U && len < DAP_PACKET_SIZE &&
                      len < limit && ((len % DAP_USB_EP_MPS) == 0U));
    s_in_zlp_pending = zlp;
    s_in_idle = false;
    if (usbd_ep_start_write(TX_USB_BUS_ID, DAP_IN_EP, s_in_buf, len) == 0) {
        s_resp_tail = (uint8_t)((s_resp_tail + 1U) & DAP_REQ_QUEUE_MASK);
        s_resp_count--;
    } else {
        s_in_zlp_pending = false;
        s_in_idle = true;
    }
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
    if (s_req_count < DAP_REQ_QUEUE_DEPTH) {
        dap_pkt_item_t *slot = &s_req_ring[s_req_head];
        slot->len = len;
        slot->gen = s_session_gen;
        memcpy(slot->data, data, len);
        s_req_head = (uint8_t)((s_req_head + 1U) & DAP_REQ_QUEUE_MASK);
        s_req_count++;
    }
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

    /* Skip re-parsing incomplete multi-packet commands until s_rx_acc_needed bytes arrive */
    if (s_rx_acc_needed > s_rx_acc_len && nbytes == DAP_USB_EP_MPS && s_rx_acc_len < limit) {
        return;
    }
    uint16_t needed = 0;
    const dap_measure_state_t st = dap_measure_request(s_rx_acc, s_rx_acc_len, limit, &needed);
    s_rx_acc_needed = needed;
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
    BaseType_t hpw = pdFALSE;
    portENTER_CRITICAL_SAFE(&s_usb_mux);
    if (s_in_zlp_pending) {
        if (usbd_ep_start_write(TX_USB_BUS_ID, DAP_IN_EP, NULL, 0) == 0) {
            s_in_zlp_pending = false;
            portEXIT_CRITICAL_SAFE(&s_usb_mux);
            return;
        }
        /* Keep s_in_zlp_pending=true; self-heal in dap_tx_task will retry ZLP first */
        s_in_idle = true;
        notify_dap_task_isr(&hpw);
        portEXIT_CRITICAL_SAFE(&s_usb_mux);
        if (hpw == pdTRUE) {
            portYIELD_FROM_ISR();
        }
        return;
    }
    s_in_idle = true;
    start_in_if_ready();
    notify_dap_task_isr(&hpw);
    portEXIT_CRITICAL_SAFE(&s_usb_mux);
    if (hpw == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

static void usb_event_cb(uint8_t busid, uint8_t event)
{
    (void)busid;
    BaseType_t hpw = pdFALSE;
    portENTER_CRITICAL_SAFE(&s_usb_mux);
    switch (event) {
    case USBD_EVENT_RESET:
        s_configured = false;
        s_out_idle = true;
        s_in_idle = true;
        s_in_zlp_pending = false;
        session_reset_state(true);
        s_req_head = s_req_tail = s_req_count = 0U;
        s_resp_head = s_resp_tail = s_resp_count = 0U;
        notify_dap_task_isr(&hpw);
        break;
    case USBD_EVENT_CONFIGURED:
        s_configured = true;
        s_out_idle = true;
        s_in_idle = true;
        s_in_zlp_pending = false;
        start_out_if_ready();
        notify_dap_task_isr(&hpw);
        break;
    default:
        break;
    }
    portEXIT_CRITICAL_SAFE(&s_usb_mux);
    if (hpw == pdTRUE) {
        portYIELD_FROM_ISR();
    }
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

static bool is_local_cmd_id(uint8_t id)
{
    return (id == ID_DAP_Info || id == ID_DAP_HostStatus);
}

static void push_resp_ring(const uint8_t *data, uint16_t len, uint8_t gen)
{
    portENTER_CRITICAL_SAFE(&s_usb_mux);
    if (gen != s_session_gen) {
        portEXIT_CRITICAL_SAFE(&s_usb_mux);
        return;
    }
    if (s_resp_count < DAP_REQ_QUEUE_DEPTH) {
        dap_pkt_item_t *slot = &s_resp_ring[s_resp_head];
        slot->len = len;
        slot->gen = gen;
        if (len > 0U) {
            memcpy(slot->data, data, len);
        }
        s_resp_head = (uint8_t)((s_resp_head + 1U) & DAP_REQ_QUEUE_MASK);
        s_resp_count++;
    }
    start_in_if_ready();
    portEXIT_CRITICAL_SAFE(&s_usb_mux);
}

static void dap_tx_task(void *arg)
{
    (void)arg;
    static dap_pkt_item_t req;
    static dap_pkt_item_t resp;
    static uint8_t rx_buf[DAP_PACKET_SIZE];
    const TickType_t retry_ticks = pdMS_TO_TICKS(DAP_RETRY_SLICE_MS);

    wl_dap_set_rx_notify_task(xTaskGetCurrentTaskHandle());

    for (;;) {
        bool did_work = false;

        if (s_abort_pending) {
            s_abort_pending = false;
            (void)wl_dap_send_abort(s_session_gen);
            did_work = true;
        }

        /* Drop stale in-flight entries if USB reset bumped s_session_gen */
        if (s_inflight_cnt > 0U && s_inflight[0].gen != s_session_gen) {
            s_inflight_cnt = 0U;
        }

        if (s_pkt_compat) {
            const int64_t now_us = esp_timer_get_time();
            const int64_t defer = (s_compat_host_mode == 2U) ? DAP_COMPAT_PADDED_DEFER_US : DAP_COMPAT_DEFER_US;
            bool entered_setup = false;
            portENTER_CRITICAL_SAFE(&s_usb_mux);
            if (s_compat_complete_len != 0U && s_rx_acc_len > 0U && s_req_count < DAP_REQ_QUEUE_DEPTH) {
                const int64_t elapsed = now_us - s_compat_complete_us;
                if (elapsed >= defer) {
                    if (s_size_locked && s_compat_host_mode == 0U) {
                        s_compat_host_mode = 1U;
                    }
                    uint16_t flen = s_compat_complete_len;
                    if (flen > s_rx_acc_len) {
                        flen = s_rx_acc_len;
                    }
                    if (flen > 0U) {
                        if (flen >= 2U && s_rx_acc[0] == ID_DAP_Info && s_rx_acc[1] == DAP_ID_PACKET_SIZE) {
                            s_size_locked = true;
                            s_compat_host_mode = 0U;
                            entered_setup = true;
                        }
                        dap_pkt_item_t *slot = &s_req_ring[s_req_head];
                        slot->len = flen;
                        slot->gen = s_session_gen;
                        memcpy(slot->data, s_rx_acc, flen);
                        s_req_head = (uint8_t)((s_req_head + 1U) & DAP_REQ_QUEUE_MASK);
                        s_req_count++;
                        did_work = true;
                    }
                    acc_reset();
                }
            }
            portEXIT_CRITICAL_SAFE(&s_usb_mux);
            if (entered_setup) {
                app_state_set_dap_state(APP_DAP_STATE_SETUP);
            }
        }

        /* 1. Drain all ready wireless DAP responses and match by (seq, gen) */
        for (;;) {
            uint16_t rlen = sizeof(rx_buf);
            uint8_t rseq = 0U;
            uint8_t rgen = 0U;
            if (wl_dap_recv_response(rx_buf, &rlen, &rseq, &rgen, 0) != ESP_OK) {
                break;
            }
            did_work = true;
            for (uint8_t i = 0; i < s_inflight_cnt; i++) {
                dap_inflight_slot_t *sl = &s_inflight[i];
                if (!sl->resp_ready && sl->seq == rseq && sl->gen == rgen) {
                    sl->resp_len = rlen;
                    if (rlen > 0U) {
                        memcpy(sl->resp_data, rx_buf, rlen);
                    }
                    sl->resp_ready = 1U;
                    break;
                }
            }
        }

        /* 2. Flush completed responses strictly in FIFO order */
        while (s_inflight_cnt > 0U && s_inflight[0].resp_ready) {
            bool can_push = false;
            portENTER_CRITICAL_SAFE(&s_usb_mux);
            can_push = (s_resp_count < DAP_REQ_QUEUE_DEPTH);
            portEXIT_CRITICAL_SAFE(&s_usb_mux);
            if (!can_push) {
                break;
            }
            push_resp_ring(s_inflight[0].resp_data, s_inflight[0].resp_len, s_inflight[0].gen);
            s_inflight_cnt--;
            if (s_inflight_cnt > 0U) {
                memmove(&s_inflight[0], &s_inflight[1],
                        (size_t)s_inflight_cnt * sizeof(dap_inflight_slot_t));
            }
            did_work = true;
        }

        /* 3. Dispatch queued USB requests into up to DAP_INFLIGHT_MAX=4 concurrent RPCs */
        for (;;) {
            bool have_req = false;
            uint8_t peek_id = 0U;
            uint8_t cur_resp_cnt = 0U;
            portENTER_CRITICAL_SAFE(&s_usb_mux);
            if (s_req_count > 0U) {
                have_req = true;
                peek_id = s_req_ring[s_req_tail].data[0];
                cur_resp_cnt = s_resp_count;
            }
            portEXIT_CRITICAL_SAFE(&s_usb_mux);
            if (!have_req) {
                break;
            }

            const bool is_barrier = is_local_cmd_id(peek_id) || (peek_id == ID_DAP_Disconnect);
            if (is_barrier) {
                /* Wait for in-flight RPCs to drain so response order remains exact */
                if (s_inflight_cnt > 0U || cur_resp_cnt >= DAP_REQ_QUEUE_DEPTH) {
                    break;
                }
                portENTER_CRITICAL_SAFE(&s_usb_mux);
                dap_pkt_item_t *rslot = &s_req_ring[s_req_tail];
                req.len = rslot->len;
                req.gen = rslot->gen;
                memcpy(req.data, rslot->data, rslot->len);
                s_req_tail = (uint8_t)((s_req_tail + 1U) & DAP_REQ_QUEUE_MASK);
                s_req_count--;
                start_out_if_ready();
                portEXIT_CRITICAL_SAFE(&s_usb_mux);

                uint16_t rlen = 0U;
                if (handle_local_cmd(req.data, req.len, resp.data, &rlen)) {
                    resp.len = rlen;
                } else {
                    rlen = sizeof(resp.data);
                    const esp_err_t ret = wl_dap_exchange(req.data, req.len, resp.data, &rlen,
                                                          req.gen, DAP_REMOTE_TIMEOUT_MS);
                    if (ret == ESP_OK) {
                        resp.len = rlen;
                    } else {
                        ESP_LOGW(TAG, "DAP disconnect exchange failed: %s", esp_err_to_name(ret));
                        resp.data[0] = req.data[0];
                        resp.data[1] = DAP_ERROR;
                        resp.len = 2U;
                    }
                    portENTER_CRITICAL_SAFE(&s_usb_mux);
                    session_reset_state(false);
                    portEXIT_CRITICAL_SAFE(&s_usb_mux);
                }
                push_resp_ring(resp.data, resp.len, req.gen);
                did_work = true;
                continue;
            }

            if (peek_id == ID_DAP_QueueCommands) {
                uint8_t q_cnt = 0U;
                bool has_trigger = false;
                bool trigger_is_barrier = false;
                portENTER_CRITICAL_SAFE(&s_usb_mux);
                while (q_cnt < s_req_count && q_cnt < DAP_INFLIGHT_SLOTS) {
                    const uint8_t idx = (uint8_t)((s_req_tail + q_cnt) & DAP_REQ_QUEUE_MASK);
                    if (s_req_ring[idx].data[0] != ID_DAP_QueueCommands) {
                        has_trigger = true;
                        const uint8_t trig_id = s_req_ring[idx].data[0];
                        trigger_is_barrier = is_local_cmd_id(trig_id) || (trig_id == ID_DAP_Disconnect);
                        break;
                    }
                    q_cnt++;
                }
                portEXIT_CRITICAL_SAFE(&s_usb_mux);

                /* Hold queued packets until a trigger command arrives or the ring is full */
                if (!has_trigger && q_cnt < DAP_REQ_QUEUE_DEPTH) {
                    break;
                }
                if (s_inflight_cnt > 0U) {
                    break;
                }

                uint8_t batch_total = (has_trigger && !trigger_is_barrier) ? (uint8_t)(q_cnt + 1U) : q_cnt;
                if (batch_total > DAP_INFLIGHT_SLOTS) {
                    batch_total = DAP_INFLIGHT_SLOTS;
                }

                portENTER_CRITICAL_SAFE(&s_usb_mux);
                for (uint8_t i = 0; i < batch_total; i++) {
                    dap_pkt_item_t *rslot = &s_req_ring[s_req_tail];
                    dap_inflight_slot_t *sl = &s_inflight[i];
                    sl->req_len = rslot->len;
                    sl->gen = rslot->gen;
                    memcpy(sl->req_data, rslot->data, rslot->len);
                    sl->resp_ready = 0U;
                    sl->resp_len = 0U;
                    sl->retries = 0U;
                    sl->is_queued = (i + 1U < batch_total) ? 1U : 0U;
                    s_req_tail = (uint8_t)((s_req_tail + 1U) & DAP_REQ_QUEUE_MASK);
                    s_req_count--;
                }
                start_out_if_ready();
                portEXIT_CRITICAL_SAFE(&s_usb_mux);

                s_size_locked = true;
                s_controls_locked = true;
                app_state_set_dap_state(APP_DAP_STATE_ACTIVE);

                for (uint8_t i = 0; i + 1U < batch_total; i++) {
                    dap_inflight_slot_t *sl = &s_inflight[i];
                    uint8_t seq = 0U;
                    const esp_err_t eret = wl_dap_enqueue_request(sl->req_data, sl->req_len,
                                                                  sl->gen, &seq, DAP_REMOTE_TIMEOUT_MS);
                    if (eret != ESP_OK) {
                        ESP_LOGW(TAG, "DAP queue enqueue[%u] failed: %s", (unsigned)i, esp_err_to_name(eret));
                        sl->resp_data[0] = (sl->req_len > 0U) ? sl->req_data[0] : 0U;
                        sl->resp_data[1] = 0U;
                        sl->resp_len = 2U;
                        sl->resp_ready = 1U;
                    } else {
                        sl->seq = seq;
                    }
                }
                dap_inflight_slot_t *last = &s_inflight[batch_total - 1U];
                uint8_t seq = 0U;
                const esp_err_t sret = wl_dap_send_request(last->req_data, last->req_len, last->gen, &seq);
                if (sret == ESP_ERR_INVALID_ARG || sret == ESP_ERR_INVALID_STATE) {
                    ESP_LOGW(TAG, "DAP batch trigger rejected: %s", esp_err_to_name(sret));
                    last->resp_data[0] = (last->req_len > 0U) ? last->req_data[0] : 0U;
                    last->resp_data[1] = DAP_ERROR;
                    last->resp_len = 2U;
                    last->resp_ready = 1U;
                } else {
                    last->seq = seq;
                }

                const TickType_t now_tick = xTaskGetTickCount();
                for (uint8_t i = 0; i < batch_total; i++) {
                    s_inflight[i].sent_tick = now_tick;
                }
                s_inflight_cnt = batch_total;
                did_work = true;
                break;
            }

            if (s_inflight_cnt >= DAP_INFLIGHT_MAX) {
                break;
            }

            /* Pop remote command and immediately re-arm USB OUT to overlap Wi-Fi TX */
            dap_inflight_slot_t *sl = &s_inflight[s_inflight_cnt];
            portENTER_CRITICAL_SAFE(&s_usb_mux);
            dap_pkt_item_t *rslot = &s_req_ring[s_req_tail];
            sl->req_len = rslot->len;
            sl->gen = rslot->gen;
            memcpy(sl->req_data, rslot->data, rslot->len);
            s_req_tail = (uint8_t)((s_req_tail + 1U) & DAP_REQ_QUEUE_MASK);
            s_req_count--;
            start_out_if_ready();
            portEXIT_CRITICAL_SAFE(&s_usb_mux);

            if (sl->req_len > 0U && is_target_cmd(sl->req_data[0])) {
                s_size_locked = true;
                s_controls_locked = true;
                app_state_set_dap_state(APP_DAP_STATE_ACTIVE);
            }

            sl->resp_ready = 0U;
            sl->resp_len = 0U;
            sl->retries = 0U;
            sl->is_queued = 0U;
            sl->sent_tick = xTaskGetTickCount();
            uint8_t seq = 0U;
            const esp_err_t sret = wl_dap_send_request(sl->req_data, sl->req_len, sl->gen, &seq);
            if (sret == ESP_ERR_INVALID_ARG || sret == ESP_ERR_INVALID_STATE) {
                ESP_LOGW(TAG, "DAP send rejected (len=%u): %s", (unsigned)sl->req_len, esp_err_to_name(sret));
                sl->resp_data[0] = (sl->req_len > 0U) ? sl->req_data[0] : 0U;
                sl->resp_data[1] = DAP_ERROR;
                sl->resp_len = 2U;
                sl->resp_ready = 1U;
            } else {
                sl->seq = seq;
            }
            s_inflight_cnt++;
            did_work = true;
        }

        /* 4. Retransmit timed-out in-flight requests */
        TickType_t min_wait = pdMS_TO_TICKS(5);
        if (min_wait == 0) min_wait = 1;
        if (s_inflight_cnt > 0U) {
            const TickType_t now = xTaskGetTickCount();
            for (uint8_t i = 0; i < s_inflight_cnt; i++) {
                dap_inflight_slot_t *sl = &s_inflight[i];
                if (sl->resp_ready) {
                    continue;
                }
                const TickType_t elapsed = now - sl->sent_tick;
                if (elapsed >= retry_ticks) {
                    if (sl->retries >= DAP_RETRY_MAX) {
                        ESP_LOGW(TAG, "DAP pipeline seq=%u timed out after %u retries",
                                 sl->seq, sl->retries);
                        sl->resp_data[0] = sl->req_data[0];
                        sl->resp_data[1] = DAP_ERROR;
                        sl->resp_len = 2U;
                        sl->resp_ready = 1U;
                        did_work = true;
                    } else {
                        sl->retries++;
                        sl->sent_tick = now;
                        /* Preserve WL_FLAG_DAP_QUEUE on queued slots so RX hits s_dap_hist dedup
                         * and resends cached responses if the original response frame was lost. */
                        (void)wl_dap_resend_request(sl->req_data, sl->req_len,
                                                    sl->seq, sl->gen, sl->is_queued != 0U);
                    }
                } else {
                    const TickType_t rem = retry_ticks - elapsed;
                    if (rem < min_wait) {
                        min_wait = rem;
                    }
                }
            }
        } else if (s_pkt_compat && s_compat_complete_len != 0U) {
            min_wait = 1;
        }

        /* Self-healing USB EP re-arm check only when configured */
        if (s_configured && !s_stopping &&
            ((s_out_idle && s_req_count < DAP_REQ_QUEUE_DEPTH) ||
             (s_in_idle && (s_in_zlp_pending || s_resp_count > 0U)))) {
            portENTER_CRITICAL_SAFE(&s_usb_mux);
            start_out_if_ready();
            start_in_if_ready();
            portEXIT_CRITICAL_SAFE(&s_usb_mux);
        }

        if (!did_work) {
            (void)ulTaskNotifyTake(pdTRUE, min_wait ? min_wait : 1);
        }
    }
}

esp_err_t usb_dap_mode_start(uint16_t packet_size, bool compat)
{
    if (!s_req_ring) {
        s_req_ring = calloc(DAP_REQ_QUEUE_DEPTH, sizeof(dap_pkt_item_t));
    }
    if (!s_resp_ring) {
        s_resp_ring = calloc(DAP_REQ_QUEUE_DEPTH, sizeof(dap_pkt_item_t));
    }
    if (!s_inflight) {
        s_inflight = calloc(DAP_INFLIGHT_SLOTS, sizeof(dap_inflight_slot_t));
    }
    if (!s_req_ring || !s_resp_ring || !s_inflight) {
        free(s_req_ring);  s_req_ring = NULL;
        free(s_resp_ring); s_resp_ring = NULL;
        free(s_inflight);  s_inflight = NULL;
        ESP_LOGE(TAG, "Failed to allocate DAP ring buffers");
        return ESP_ERR_NO_MEM;
    }

    uint8_t mac[6] = {0};
    wl_get_local_mac(mac);
    snprintf(s_serial_str, sizeof(s_serial_str), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    s_pkt_size = (packet_size == 64U || packet_size == 256U || packet_size == 1024U) ? packet_size : 1024U;
    s_pkt_compat = (s_pkt_size > 64U) ? compat : false;
    wl_sys_set_local_dap_pkt_size(s_pkt_size);

    s_req_head = s_req_tail = s_req_count = 0U;
    s_resp_head = s_resp_tail = s_resp_count = 0U;
    s_inflight_cnt = 0U;

    usbd_desc_register(TX_USB_BUS_ID, &s_usb_desc);
    usbd_add_interface(TX_USB_BUS_ID, &s_dap_intf);
    usbd_add_endpoint(TX_USB_BUS_ID, &s_out_ep);
    usbd_add_endpoint(TX_USB_BUS_ID, &s_in_ep);
    usbd_initialize(TX_USB_BUS_ID, (uintptr_t)ESP_USBD_BASE, usb_event_cb);

    xTaskCreatePinnedToCore(dap_tx_task, "dap_tx", 8192, NULL, 18, &s_dap_task, 0);
    ESP_LOGI(TAG, "USB CMSIS-DAP v2 started (0D28:0204, pkt=%u%s, win=%u, ser=%s)",
             s_pkt_size, s_pkt_compat ? "-compat" : "", (unsigned)DAP_INFLIGHT_MAX, s_serial_str);
    return ESP_OK;
}

void usb_dap_mode_stop(void)
{
    portENTER_CRITICAL_SAFE(&s_usb_mux);
    s_stopping = true;
    portEXIT_CRITICAL_SAFE(&s_usb_mux);
    vTaskDelay(pdMS_TO_TICKS(15));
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
    wl_sys_set_local_dap_pkt_size(s_pkt_size);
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
    wl_sys_set_local_dap_pkt_size(s_pkt_size);
    portENTER_CRITICAL_SAFE(&s_usb_mux);
    acc_reset();
    portEXIT_CRITICAL_SAFE(&s_usb_mux);
    app_state_set_dap_mode(s_pkt_size, s_pkt_compat);
    return true;
}

bool usb_dap_mode_are_controls_locked(void) { return s_controls_locked; }
bool usb_dap_mode_is_size_locked(void) { return s_size_locked; }
