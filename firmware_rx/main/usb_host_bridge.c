#include "usb_host_bridge.h"

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "usb/cdc_acm_host.h"
#include "usb/usb_helpers.h"
#include "usb/usb_host.h"
#include "usb/vcp_ch34x.h"
#include "usb/vcp_cp210x.h"
#include "usb/vcp_ftdi.h"
#include "wireless_link.h"

static const char *TAG = "usb_bridge";

#define BRIDGE_BUF_SIZE        24576U  /* 24 KiB per direction for sliding-window bursts */
#define BRIDGE_CHUNK_SIZE      WL_MAX_PAYLOAD_LEN
#define CREDIT_UNIT            1440U
#define USB_CDC_IO_BUF_SIZE    1536U
#define BRIDGE_IDLE_FLUSH_US   2000LL  /* Flush <64B short packets immediately after idle */

/* Serial interface selection priority on multi-interface HUB boards (e.g. CH334F):
 * dedicated UART bridges > ESP32 native USB-Serial/JTAG > generic CDC-ACM. */
#define PRIO_CDC_GENERIC       1U
#define PRIO_ESP_USB           2U
#define PRIO_UART_BRIDGE       3U

typedef struct {
    uint8_t dev_addr;
    uint16_t vid;
    uint16_t pid;
    uint8_t drv_type;
    uint8_t intf_idx;
    uint8_t prio;
    char label[16];
} new_dev_evt_t;

typedef struct {
    uint8_t cmd;
    uint16_t len;
    uint8_t payload[16];
} ctrl_evt_t;

static volatile bool s_enabled;
static volatile bool s_loopback;
static cdc_acm_dev_hdl_t s_dev_hdl;
static uint8_t s_dev_prio;
static volatile uint32_t s_open_gen;
static volatile cdc_acm_dev_hdl_t s_disconn_hdl;
static probe_usb_target_info_t s_target_info;
static portMUX_TYPE s_info_mux = portMUX_INITIALIZER_UNLOCKED;

static probe_line_coding_t s_cached_lc = {
    .baud_rate = 115200U,
    .stop_bits = 0U,
    .parity = 0U,
    .data_bits = 8U,
};
static probe_line_state_t s_cached_ls = {
    .dtr = 0U,
    .rts = 0U,
};
static bool s_have_lc;
static bool s_have_ls;
static probe_line_coding_t s_applied_lc;
static bool s_applied_lc_valid;
static probe_line_state_t s_applied_ls;
static bool s_applied_ls_valid;

static StreamBufferHandle_t s_uplink_sb;   /* Target USB -> Wireless -> TX */
static StreamBufferHandle_t s_downlink_sb; /* TX -> Wireless -> Target USB */
static volatile bool s_dl_drain_req;
static volatile bool s_ul_drain_req;
static volatile bool s_apply_settings_req;
static volatile bool s_low_credit_latched;
static QueueHandle_t s_new_dev_q;
static QueueHandle_t s_ctrl_q;

static uint8_t compute_credits(void)
{
    if (!s_downlink_sb) {
        return 0U;
    }
    const size_t free_b = xStreamBufferSpacesAvailable(s_downlink_sb);
    const size_t c = free_b / CREDIT_UNIT;
    return (c > 255U) ? 255U : (uint8_t)c;
}

static void set_target_info(bool connected, uint8_t drv, uint16_t vid, uint16_t pid, const char *label)
{
    probe_usb_target_info_t info = {0};
    info.connected = connected ? 1U : 0U;
    info.driver_type = drv;
    info.vid = vid;
    info.pid = pid;
    if (label) {
        strncpy(info.label, label, sizeof(info.label) - 1U);
    }
    portENTER_CRITICAL(&s_info_mux);
    s_target_info = info;
    portEXIT_CRITICAL(&s_info_mux);
    (void)wl_sys_send_target_status(&info);
}

void usb_host_bridge_get_target_info(probe_usb_target_info_t *out)
{
    if (!out) {
        return;
    }
    portENTER_CRITICAL(&s_info_mux);
    *out = s_target_info;
    portEXIT_CRITICAL(&s_info_mux);
}

void usb_host_bridge_set_enabled(bool enabled)
{
    s_enabled = enabled;
    if (!enabled) {
        s_dl_drain_req = true;
        s_ul_drain_req = true;
        s_apply_settings_req = false;
    } else {
        /* Apply cached baud/DTR/RTS deferred while in DAP/JTAG mode (#6d) */
        s_apply_settings_req = true;
    }
}

void usb_host_bridge_set_loopback(bool enabled)
{
    s_loopback = enabled;
    s_dl_drain_req = true;
    s_ul_drain_req = true;
    if (enabled && s_dev_hdl == NULL) {
        set_target_info(true, PROBE_USB_DRV_CDC, 0xCAFE, 0x100B, "LOOPBACK");
        ESP_LOGI(TAG, "[LOOPBACK] Enabled (software echo active when no USB target attached)");
    } else if (!enabled && s_dev_hdl == NULL) {
        set_target_info(false, PROBE_USB_DRV_NONE, 0, 0, "NO TARGET");
        ESP_LOGI(TAG, "[LOOPBACK] Disabled");
    }
}

bool usb_host_bridge_is_loopback(void)
{
    return s_loopback;
}

bool usb_host_bridge_on_downlink_data(const uint8_t *data, uint16_t len, uint8_t *credits_out)
{
    bool accepted = true;
    if (s_enabled && s_downlink_sb && data && len > 0U) {
        if (xStreamBufferSpacesAvailable(s_downlink_sb) < len) {
            accepted = false; /* Do not partially write; trigger WL_ACK_NACK_BUSY */
        } else {
            (void)xStreamBufferSend(s_downlink_sb, data, len, 0);
        }
    }
    const uint8_t cur_credits = compute_credits();
    if (!accepted || cur_credits <= 3U) {
        portENTER_CRITICAL_SAFE(&s_info_mux);
        s_low_credit_latched = true;
        portEXIT_CRITICAL_SAFE(&s_info_mux);
    }
    if (credits_out) {
        *credits_out = cur_credits;
    }
    return accepted;
}

uint8_t usb_host_bridge_get_credits(void)
{
    return compute_credits();
}

bool usb_host_bridge_on_ctrl(uint8_t cmd, const uint8_t *payload, uint16_t len)
{
    if (!s_ctrl_q || len > sizeof(((ctrl_evt_t *)0)->payload)) {
        return false;
    }
    ctrl_evt_t evt = {
        .cmd = cmd,
        .len = len,
    };
    if (len > 0U && payload) {
        memcpy(evt.payload, payload, len);
    }
    return xQueueSend(s_ctrl_q, &evt, 0) == pdTRUE;
}

static bool cdc_rx_cb(const uint8_t *data, size_t data_len, void *user_arg)
{
    const uint32_t gen = (uint32_t)(uintptr_t)user_arg;
    if (gen != s_open_gen || !s_enabled || !s_uplink_sb || data_len == 0U) {
        return true;
    }
    const size_t avail = xStreamBufferSpacesAvailable(s_uplink_sb);
    if (avail >= data_len) {
        (void)xStreamBufferSend(s_uplink_sb, data, data_len, 0);
    } else if (avail > 0U) {
        (void)xStreamBufferSend(s_uplink_sb, data, avail, 0);
        ESP_LOGW(TAG, "Uplink SB full: dropped %u/%u B", (unsigned)(data_len - avail), (unsigned)data_len);
    } else {
        ESP_LOGW(TAG, "Uplink SB full: dropped %u B", (unsigned)data_len);
    }
    /* Always return true so ESP-IDF cdc_acm_host keeps full IN transfer buffer size */
    return true;
}

static void cdc_event_cb(const cdc_acm_host_dev_event_data_t *event, void *user_ctx)
{
    const uint32_t gen = (uint32_t)(uintptr_t)user_ctx;
    if (gen != s_open_gen) {
        return;
    }
    if (event->type == CDC_ACM_HOST_DEVICE_DISCONNECTED) {
        ESP_LOGI(TAG, "Target USB serial disconnected (gen=%lu)", (unsigned long)gen);
        /* Defer cdc_acm_host_close() to bridge_downlink_task to avoid racing TX */
        s_disconn_hdl = event->data.cdc_hdl;
    } else if (event->type == CDC_ACM_HOST_ERROR) {
        ESP_LOGW(TAG, "Target USB error=%d", event->data.error);
    }
}

static bool find_cdc_comm_intf(const usb_config_desc_t *cfg, uint8_t *intf_num_out)
{
    if (!cfg || !intf_num_out) {
        return false;
    }
    int offset = 0;
    const usb_standard_desc_t *desc = (const usb_standard_desc_t *)cfg;
    while ((desc = usb_parse_next_descriptor_of_type(
                desc, cfg->wTotalLength, USB_B_DESCRIPTOR_TYPE_INTERFACE, &offset)) != NULL) {
        const usb_intf_desc_t *intf = (const usb_intf_desc_t *)desc;
        if (intf->bInterfaceClass == USB_CLASS_COMM) {
            *intf_num_out = intf->bInterfaceNumber;
            return true;
        }
    }
    return false;
}

static void new_usb_dev_cb(usb_device_handle_t usb_dev)
{
    const usb_device_desc_t *desc = NULL;
    const usb_config_desc_t *cfg = NULL;
    usb_device_info_t info = {0};
    if (usb_host_get_device_descriptor(usb_dev, &desc) != ESP_OK || !desc) {
        return;
    }
    (void)usb_host_device_info(usb_dev, &info);
    if (desc->bDeviceClass == USB_CLASS_HUB) {
        ESP_LOGI(TAG, "USB HUB attached addr=%u VID=%04X PID=%04X",
                 info.dev_addr, desc->idVendor, desc->idProduct);
        return;
    }

    uint8_t cdc_intf = 0;
    bool has_cdc = false;
    if (usb_host_get_active_config_descriptor(usb_dev, &cfg) == ESP_OK && cfg) {
        has_cdc = find_cdc_comm_intf(cfg, &cdc_intf);
    }

    new_dev_evt_t evt = {
        .dev_addr = info.dev_addr,
        .vid = desc->idVendor,
        .pid = desc->idProduct,
    };

    /* Priority 3: Dedicated USB-UART bridge with hardware auto-reset */
    if (desc->idVendor == NANJING_QINHENG_MICROE_VID &&
        (desc->idProduct == CH340_PID || desc->idProduct == CH340_PID_1 || desc->idProduct == CH341_PID)) {
        evt.drv_type = PROBE_USB_DRV_CH34X;
        evt.intf_idx = 0;
        evt.prio = PRIO_UART_BRIDGE;
        strncpy(evt.label, "CH34x", sizeof(evt.label) - 1U);
    } else if (desc->idVendor == SILICON_LABS_VID) {
        evt.drv_type = PROBE_USB_DRV_CP210X;
        evt.intf_idx = 0;
        evt.prio = PRIO_UART_BRIDGE;
        strncpy(evt.label, "CP210x", sizeof(evt.label) - 1U);
    } else if (desc->idVendor == FTDI_VID) {
        evt.drv_type = PROBE_USB_DRV_FTDI;
        evt.intf_idx = 0;
        evt.prio = PRIO_UART_BRIDGE;
        strncpy(evt.label, "FTDI", sizeof(evt.label) - 1U);
    } else if (has_cdc && desc->idVendor == 0x1A86U &&
               (desc->idProduct == 0x55D2U || desc->idProduct == 0x55D3U ||
                desc->idProduct == 0x55D4U || desc->idProduct == 0x55D8U)) {
        evt.drv_type = PROBE_USB_DRV_CDC;
        evt.intf_idx = cdc_intf;
        evt.prio = PRIO_UART_BRIDGE;
        strncpy(evt.label, "CH343", sizeof(evt.label) - 1U);
    /* Priority 2: ESP32 native USB-Serial/JTAG */
    } else if (has_cdc && desc->idVendor == 0x303AU && desc->idProduct == 0x1001U) {
        evt.drv_type = PROBE_USB_DRV_CDC;
        evt.intf_idx = cdc_intf;
        evt.prio = PRIO_ESP_USB;
        strncpy(evt.label, "ESP-USB", sizeof(evt.label) - 1U);
    /* Priority 1: Generic CDC-ACM serial */
    } else if (has_cdc) {
        evt.drv_type = PROBE_USB_DRV_CDC;
        evt.intf_idx = cdc_intf;
        evt.prio = PRIO_CDC_GENERIC;
        strncpy(evt.label, "CDC-ACM", sizeof(evt.label) - 1U);
    } else {
        ESP_LOGI(TAG, "Ignoring non-serial USB device addr=%u VID=%04X PID=%04X class=0x%02X",
                 info.dev_addr, desc->idVendor, desc->idProduct, desc->bDeviceClass);
        return;
    }

    ESP_LOGI(TAG, "Queued serial candidate: %s addr=%u VID=%04X PID=%04X intf=%u prio=%u",
             evt.label, evt.dev_addr, evt.vid, evt.pid, evt.intf_idx, evt.prio);
    (void)xQueueSend(s_new_dev_q, &evt, 0);
}

static void apply_cached_settings(cdc_acm_dev_hdl_t h)
{
    if (!h) {
        return;
    }
    if (s_have_lc) {
        cdc_acm_line_coding_t lc = {
            .dwDTERate = s_cached_lc.baud_rate,
            .bCharFormat = s_cached_lc.stop_bits,
            .bParityType = s_cached_lc.parity,
            .bDataBits = s_cached_lc.data_bits,
        };
        const esp_err_t err = cdc_acm_host_line_coding_set(h, &lc);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "apply cached line_coding failed: %s", esp_err_to_name(err));
        } else {
            s_applied_lc = s_cached_lc;
            s_applied_lc_valid = true;
        }
    }
    if (s_have_ls) {
        const esp_err_t err = cdc_acm_host_set_control_line_state(
            h, s_cached_ls.dtr != 0U, s_cached_ls.rts != 0U);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "apply cached line_state failed: %s", esp_err_to_name(err));
        } else {
            s_applied_ls = s_cached_ls;
            s_applied_ls_valid = true;
        }
    }
}

static void close_active_device(bool report_disconnected)
{
    cdc_acm_dev_hdl_t h = s_dev_hdl;
    s_dev_hdl = NULL;
    s_dev_prio = 0;
    s_disconn_hdl = NULL;
    s_applied_lc_valid = false;
    s_applied_ls_valid = false;
    s_open_gen++;
    if (h) {
        (void)cdc_acm_host_close(h);
    }
    if (report_disconnected) {
        set_target_info(false, PROBE_USB_DRV_NONE, 0, 0, "NO TARGET");
    }
}

static void try_open_device(const new_dev_evt_t *evt)
{
    if (s_dev_hdl != NULL) {
        if (evt->prio <= s_dev_prio) {
            ESP_LOGI(TAG, "Keeping current serial (prio=%u), skipping %s (VID=%04X PID=%04X prio=%u)",
                     s_dev_prio, evt->label, evt->vid, evt->pid, evt->prio);
            return;
        }
        ESP_LOGI(TAG, "Preempting lower-priority serial (prio=%u) for %s (VID=%04X PID=%04X prio=%u)",
                 s_dev_prio, evt->label, evt->vid, evt->pid, evt->prio);
        close_active_device(false);
    }

    const uint32_t next_gen = s_open_gen + 1U;
    s_open_gen = next_gen;

    const cdc_acm_host_device_config_t dcfg = {
        .connection_timeout_ms = 1000,
        .out_buffer_size = USB_CDC_IO_BUF_SIZE,
        .in_buffer_size = USB_CDC_IO_BUF_SIZE,
        .event_cb = cdc_event_cb,
        .data_cb = cdc_rx_cb,
        .user_arg = (void *)(uintptr_t)next_gen,
    };

    cdc_acm_dev_hdl_t h = NULL;
    esp_err_t err = ESP_ERR_NOT_FOUND;

    if (evt->drv_type == PROBE_USB_DRV_CH34X) {
        err = ch34x_vcp_open(evt->pid, evt->intf_idx, &dcfg, &h);
    } else if (evt->drv_type == PROBE_USB_DRV_CP210X) {
        err = cp210x_vcp_open(evt->pid, evt->intf_idx, &dcfg, &h);
    } else if (evt->drv_type == PROBE_USB_DRV_FTDI) {
        err = ftdi_vcp_open(evt->pid, evt->intf_idx, &dcfg, &h);
    } else {
        const cdc_acm_host_open_config_t ocfg = {
            .vid = evt->vid,
            .pid = evt->pid,
            .interface_idx = evt->intf_idx,
            .dev_addr = evt->dev_addr,
            .connection_timeout_ms = 1000,
            .out_buffer_size = USB_CDC_IO_BUF_SIZE,
            .in_buffer_size = USB_CDC_IO_BUF_SIZE,
            .event_cb = cdc_event_cb,
            .data_cb = cdc_rx_cb,
            .user_arg = (void *)(uintptr_t)next_gen,
        };
        err = cdc_acm_host_open(&ocfg, &h);
    }

    if (err == ESP_OK && h) {
        s_dev_hdl = h;
        s_dev_prio = evt->prio;
        s_disconn_hdl = NULL;
        s_applied_lc_valid = false;
        s_applied_ls_valid = false;
        if (s_enabled) {
            apply_cached_settings(h);
        }
        ESP_LOGI(TAG, "Opened target USB serial: %s (addr=%u VID=%04X PID=%04X intf=%u prio=%u)",
                 evt->label, evt->dev_addr, evt->vid, evt->pid, evt->intf_idx, evt->prio);
        set_target_info(true, evt->drv_type, evt->vid, evt->pid, evt->label);
    } else {
        ESP_LOGW(TAG, "Failed to open USB serial %s (addr=%u VID=%04X PID=%04X intf=%u): %s",
                 evt->label, evt->dev_addr, evt->vid, evt->pid, evt->intf_idx, esp_err_to_name(err));
    }
}

static uint32_t calc_tx_timeout_ms(size_t bytes)
{
    /* Use currently active hardware baud rate so draining old bytes before a baud change
     * computes the timeout against the outgoing (old) baud rate, not the newly requested one. */
    uint32_t baud = s_applied_lc_valid ? s_applied_lc.baud_rate : s_cached_lc.baud_rate;
    if (baud < 300U) {
        baud = 115200U;
    }
    uint32_t ms = (uint32_t)(((uint64_t)bytes * 10000ULL) / (uint64_t)baud) + 250U;
    if (ms > 4000U) {
        ms = 4000U;
    }
    return ms;
}

static void drain_downlink_barrier(void)
{
    if (!s_dev_hdl || !s_enabled || !s_downlink_sb) {
        return;
    }
    uint8_t tmp[256];
    size_t n;
    while ((n = xStreamBufferReceive(s_downlink_sb, tmp, sizeof(tmp), 0)) > 0U) {
        const esp_err_t tx_err = cdc_acm_host_data_tx_blocking(s_dev_hdl, tmp, n, calc_tx_timeout_ms(n));
        if (tx_err != ESP_OK) {
            ESP_LOGW(TAG, "barrier tx failed: %s", esp_err_to_name(tx_err));
            break;
        }
    }
}

static void maybe_send_credit_update(void)
{
    bool should_try = false;
    portENTER_CRITICAL_SAFE(&s_info_mux);
    if (s_low_credit_latched) {
        should_try = true;
        s_low_credit_latched = false;
    }
    portEXIT_CRITICAL_SAFE(&s_info_mux);
    if (!should_try) {
        return;
    }
    const uint8_t c = compute_credits();
    if (c < 6U || wl_sys_send_credit_update(c) != ESP_OK || compute_credits() <= 3U) {
        portENTER_CRITICAL_SAFE(&s_info_mux);
        s_low_credit_latched = true;
        portEXIT_CRITICAL_SAFE(&s_info_mux);
    }
}

static void handle_ctrl_evt(const ctrl_evt_t *evt)
{
    if (evt->cmd == WL_CDC_CTRL_LINE_CODING && evt->len >= sizeof(probe_line_coding_t)) {
        memcpy(&s_cached_lc, evt->payload, sizeof(s_cached_lc));
        s_have_lc = true;
        /* Deduplicate redundant LINE_CODING sent by host drivers (e.g. Windows usbser.sys) */
        if (s_dev_hdl && s_enabled && s_applied_lc_valid &&
            memcmp(&s_cached_lc, &s_applied_lc, sizeof(s_cached_lc)) == 0) {
            return;
        }
        ESP_LOGI(TAG, "[CDC_RX_CTRL] LINE_CODING baud=%lu stop=%u parity=%u bits=%u",
                 (unsigned long)s_cached_lc.baud_rate, s_cached_lc.stop_bits,
                 s_cached_lc.parity, s_cached_lc.data_bits);
        if (s_dev_hdl && s_enabled) {
            /* Drain pending downlink bytes BEFORE changing baud rate (barrier semantics) */
            drain_downlink_barrier();
            cdc_acm_line_coding_t lc = {
                .dwDTERate = s_cached_lc.baud_rate,
                .bCharFormat = s_cached_lc.stop_bits,
                .bParityType = s_cached_lc.parity,
                .bDataBits = s_cached_lc.data_bits,
            };
            const esp_err_t err = cdc_acm_host_line_coding_set(s_dev_hdl, &lc);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "line_coding_set(%lu) failed: %s",
                         (unsigned long)s_cached_lc.baud_rate, esp_err_to_name(err));
            } else {
                s_applied_lc = s_cached_lc;
                s_applied_lc_valid = true;
            }
        }
    } else if (evt->cmd == WL_CDC_CTRL_LINE_STATE && evt->len >= sizeof(probe_line_state_t)) {
        memcpy(&s_cached_ls, evt->payload, sizeof(s_cached_ls));
        s_have_ls = true;
        if (s_dev_hdl && s_enabled && s_applied_ls_valid &&
            s_cached_ls.dtr == s_applied_ls.dtr &&
            s_cached_ls.rts == s_applied_ls.rts) {
            return;
        }
        ESP_LOGI(TAG, "[CDC_RX_CTRL] LINE_STATE dtr=%u rts=%u",
                 s_cached_ls.dtr, s_cached_ls.rts);
        if (s_dev_hdl && s_enabled) {
            drain_downlink_barrier();
            const esp_err_t err = cdc_acm_host_set_control_line_state(
                s_dev_hdl, s_cached_ls.dtr != 0U, s_cached_ls.rts != 0U);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "set_control_line_state(%u,%u) failed: %s",
                         s_cached_ls.dtr, s_cached_ls.rts, esp_err_to_name(err));
            } else {
                s_applied_ls = s_cached_ls;
                s_applied_ls_valid = true;
            }
        }
    } else if (evt->cmd == WL_CDC_CTRL_SEND_BREAK && evt->len >= 2U) {
        const uint16_t dur = (uint16_t)evt->payload[0] | ((uint16_t)evt->payload[1] << 8);
        ESP_LOGI(TAG, "[CDC_RX_CTRL] SEND_BREAK ms=%u", dur);
        if (s_dev_hdl && s_enabled) {
            drain_downlink_barrier();
            const esp_err_t err = cdc_acm_host_send_break(s_dev_hdl, dur ? dur : 100);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "send_break(%u) failed: %s", dur, esp_err_to_name(err));
            }
        }
    }
}

static void usb_lib_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t flags = 0;
        const esp_err_t err = usb_host_lib_handle_events(portMAX_DELAY, &flags);
        if (err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
}

static void bridge_downlink_task(void *arg)
{
    (void)arg;
    static uint8_t buf[BRIDGE_CHUNK_SIZE];
    new_dev_evt_t dev_evt;
    ctrl_evt_t ctrl_evt;

    for (;;) {
        if (s_dl_drain_req) {
            s_dl_drain_req = false;
            while (xStreamBufferReceive(s_downlink_sb, buf, sizeof(buf), 0) > 0U) {
            }
        }
        if (s_disconn_hdl != NULL && s_disconn_hdl == s_dev_hdl) {
            close_active_device(true);
        }
        while (xQueueReceive(s_new_dev_q, &dev_evt, 0) == pdTRUE) {
            try_open_device(&dev_evt);
        }
        if (s_apply_settings_req && s_enabled) {
            s_apply_settings_req = false;
            if (s_dev_hdl) {
                apply_cached_settings(s_dev_hdl);
            }
        }
        while (xQueueReceive(s_ctrl_q, &ctrl_evt, 0) == pdTRUE) {
            handle_ctrl_evt(&ctrl_evt);
        }

        const size_t n = xStreamBufferReceive(s_downlink_sb, buf, sizeof(buf), pdMS_TO_TICKS(10));
        if (n > 0U && s_enabled) {
            if (s_dev_hdl) {
                const esp_err_t tx_err = cdc_acm_host_data_tx_blocking(s_dev_hdl, buf, n, calc_tx_timeout_ms(n));
                if (tx_err != ESP_OK) {
                    ESP_LOGW(TAG, "downlink tx(%u) failed: %s", (unsigned)n, esp_err_to_name(tx_err));
                }
            } else if (s_loopback) {
                /* Software loopback echo for automated end-to-end wireless CDC test */
                size_t sent = 0;
                while (sent < n && s_enabled && s_loopback) {
                    const size_t w = xStreamBufferSend(s_uplink_sb, &buf[sent], n - sent, pdMS_TO_TICKS(50));
                    sent += w;
                }
            }
            maybe_send_credit_update();
        } else if (s_enabled) {
            maybe_send_credit_update();
        }
    }
}

static void bridge_uplink_task(void *arg)
{
    (void)arg;
    static uint8_t buf[BRIDGE_CHUNK_SIZE];
    int64_t last_tx_us = 0;
    for (;;) {
        if (s_ul_drain_req) {
            s_ul_drain_req = false;
            while (xStreamBufferReceive(s_uplink_sb, buf, sizeof(buf), 0) > 0U) {
            }
        }
        size_t got = xStreamBufferReceive(s_uplink_sb, buf, sizeof(buf), pdMS_TO_TICKS(50));
        if (got == 0U || !s_enabled) {
            if (s_enabled) {
                (void)wl_cdc_flush(300);
            }
            continue;
        }
        /* Flush short SLIP frames or <64B packets after idle with 0 ms wait */
        const int64_t now_us = esp_timer_get_time();
        const bool fast_flush = (got <= 64U && buf[got - 1U] == 0xC0U) ||
                                (got < 64U && (now_us - last_tx_us) >= BRIDGE_IDLE_FLUSH_US);
        if (!fast_flush) {
            while (got < sizeof(buf)) {
                const size_t more = xStreamBufferReceive(s_uplink_sb, &buf[got],
                                                         sizeof(buf) - got, 1);
                if (more == 0U) {
                    break;
                }
                got += more;
            }
        }
        esp_err_t sret = ESP_OK;
        for (uint8_t attempt = 0; attempt < 5U; attempt++) {
            sret = wl_cdc_send_data(buf, (uint16_t)got, 3000);
            if (sret == ESP_OK || !s_enabled || !wl_is_peer_online() || s_ul_drain_req) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        last_tx_us = esp_timer_get_time();
        if (sret != ESP_OK && s_enabled && wl_is_peer_online()) {
            ESP_LOGW(TAG, "uplink send(%u) failed after retries: %s", (unsigned)got, esp_err_to_name(sret));
        }
    }
}

esp_err_t usb_host_bridge_init(void)
{
    s_uplink_sb = xStreamBufferCreate(BRIDGE_BUF_SIZE, 1);
    s_downlink_sb = xStreamBufferCreate(BRIDGE_BUF_SIZE, 1);
    s_new_dev_q = xQueueCreate(8, sizeof(new_dev_evt_t));
    s_ctrl_q = xQueueCreate(16, sizeof(ctrl_evt_t));
    if (!s_uplink_sb || !s_downlink_sb || !s_new_dev_q || !s_ctrl_q) {
        return ESP_ERR_NO_MEM;
    }

    set_target_info(false, PROBE_USB_DRV_NONE, 0, 0, "NO TARGET");

    const usb_host_config_t host_cfg = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    esp_err_t err = usb_host_install(&host_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install failed: %s", esp_err_to_name(err));
        return err;
    }

    const cdc_acm_host_driver_config_t cdc_cfg = {
        .driver_task_stack_size = 4096,
        .driver_task_priority = 13,
        .xCoreID = 0,
        .new_dev_cb = new_usb_dev_cb,
    };
    err = cdc_acm_host_install(&cdc_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "cdc_acm_host_install failed: %s", esp_err_to_name(err));
        return err;
    }

    xTaskCreatePinnedToCore(usb_lib_task, "usb_lib", 4096, NULL, 15, NULL, 0);
    xTaskCreatePinnedToCore(bridge_downlink_task, "cdc_dl", 4096, NULL, 12, NULL, 0);
    xTaskCreatePinnedToCore(bridge_uplink_task, "cdc_ul", 4096, NULL, 11, NULL, 0);

    ESP_LOGI(TAG, "USB Host bridge ready (CDC-ACM, CH34x, CP210x, FTDI, HUB)");
    return ESP_OK;
}
