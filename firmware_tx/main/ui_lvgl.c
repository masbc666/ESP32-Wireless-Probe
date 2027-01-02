#include "ui_lvgl.h"

#include <stdio.h>

#include "app_settings.h"
#include "app_state.h"
#include "display_i80.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lcd_io_i80.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "touch_cst816d.h"
#include "tx_board.h"
#include "usb_dap_mode.h"

static const char *TAG = "ui";

#define LVGL_BUF_LINES   40U
#define LVGL_BUF_BYTES   (TX_LCD_H_RES * LVGL_BUF_LINES * 2U)
#define LVGL_TICK_MS     2U
#define LVGL_TASK_MS     5U

static lv_display_t *s_disp;
static SemaphoreHandle_t s_flush_sem;
static volatile bool s_force_redraw;
static volatile bool s_flip_req;

static lv_obj_t *s_link_label;
static lv_obj_t *s_mode_btn;
static lv_obj_t *s_mode_label;
static lv_obj_t *s_flip_btn;
static lv_obj_t *s_pkt_btn;
static lv_obj_t *s_pkt_label;
static lv_obj_t *s_spd_btn;
static lv_obj_t *s_spd_label;
static lv_obj_t *s_state_box;
static lv_obj_t *s_state_label;
static lv_obj_t *s_isp_card;
static lv_obj_t *s_tgt_label;
static lv_obj_t *s_baud_label;
static lv_obj_t *s_bytes_label;
static lv_obj_t *s_toast;
static lv_timer_t *s_toast_timer;

static void lv_tick_cb(void *arg)
{
    (void)arg;
    lv_tick_inc(LVGL_TICK_MS);
}

/* ISR context: signal DMA completion only; LVGL 9.6 wait_for_flushing() clears disp->flushing. */
static bool on_color_trans_done(esp_lcd_panel_io_handle_t io,
                                esp_lcd_panel_io_event_data_t *edata,
                                void *user_ctx)
{
    (void)io;
    (void)edata;
    (void)user_ctx;
    BaseType_t hp = pdFALSE;
    if (s_flush_sem) {
        xSemaphoreGiveFromISR(s_flush_sem, &hp);
    }
    return hp == pdTRUE;
}

static void flush_wait_cb(lv_display_t *disp)
{
    (void)disp;
    if (s_flush_sem) {
        (void)xSemaphoreTake(s_flush_sem, pdMS_TO_TICKS(100));
    }
}

static void lv_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    (void)disp;
    esp_lcd_panel_handle_t panel = display_i80_panel();
    if (!panel) {
        if (s_flush_sem) {
            xSemaphoreGive(s_flush_sem);
        }
        return;
    }
    /* Drain any stale completion token so flush_wait_cb strictly waits for THIS transfer */
    if (s_flush_sem) {
        (void)xSemaphoreTake(s_flush_sem, 0);
    }
    const esp_err_t err = esp_lcd_panel_draw_bitmap(panel,
                                                    area->x1, area->y1,
                                                    area->x2 + 1, area->y2 + 1,
                                                    px_map);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "draw_bitmap failed: %s", esp_err_to_name(err));
        if (s_flush_sem) {
            xSemaphoreGive(s_flush_sem);
        }
    }
}

static void lv_touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    int16_t x = 0, y = 0;
    bool pressed = false;
    touch_cst816d_read(&x, &y, &pressed, display_i80_is_flipped());
    if (!pressed) {
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }
    data->state = LV_INDEV_STATE_PRESSED;
    data->point.x = x;
    data->point.y = y;
}

static void toast_hide_cb(lv_timer_t *t)
{
    if (s_toast) {
        lv_obj_set_hidden(s_toast, true);
    }
    s_toast_timer = NULL;
    lv_timer_delete(t);
}

static void toast_show(const char *text)
{
    if (!s_toast) {
        return;
    }
    lv_label_set_text(s_toast, text);
    lv_obj_set_hidden(s_toast, false);
    lv_obj_move_foreground(s_toast);
    if (s_toast_timer) {
        lv_timer_delete(s_toast_timer);
    }
    s_toast_timer = lv_timer_create(toast_hide_cb, 1200, NULL);
    lv_timer_set_repeat_count(s_toast_timer, 1);
}

static void style_card(lv_obj_t *obj, uint32_t bg, uint32_t border)
{
    lv_obj_set_style_bg_color(obj, lv_color_hex(bg), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_color(obj, lv_color_hex(border), LV_PART_MAIN);
    lv_obj_set_style_border_width(obj, 2, LV_PART_MAIN);
    lv_obj_set_style_radius(obj, 10, LV_PART_MAIN);
    lv_obj_set_style_pad_all(obj, 0, LV_PART_MAIN);
    lv_obj_set_scrollable(obj, false);
}

static void style_btn_pressed(lv_obj_t *btn, uint32_t pressed_bg)
{
    lv_obj_set_style_bg_color(btn, lv_color_hex(pressed_bg), LV_PART_MAIN | LV_STATE_PRESSED);
    lv_obj_set_style_border_color(btn, lv_color_hex(0xF8FAFC), LV_PART_MAIN | LV_STATE_PRESSED);
}

static void on_flip_clicked(lv_event_t *e)
{
    (void)e;
    const bool nf = !display_i80_is_flipped();
    (void)display_i80_set_flipped(nf);
    app_state_set_flipped(nf);
    (void)app_settings_save_lcd_flipped(nf);
    s_force_redraw = true;
    ESP_LOGI(TAG, "FLIP -> %s", nf ? "180deg" : "normal");
    toast_show(nf ? "FLIPPED 180" : "NORMAL");
}

static void on_mode_clicked(lv_event_t *e)
{
    (void)e;
    app_state_snapshot_t st;
    app_state_get(&st);
    if (st.switching_mode) {
        return;
    }
    const probe_mode_t next = (st.mode == PROBE_MODE_DAP) ? PROBE_MODE_USB_ISP : PROBE_MODE_DAP;
    app_state_set_switching(true);
    toast_show(next == PROBE_MODE_USB_ISP ? "-> USB ISP" : "-> DAP/JTAG");
    app_state_request_mode_switch(next);
}

static void on_pkt_clicked(lv_event_t *e)
{
    (void)e;
    uint16_t sz = 0;
    bool cmp = false;
    if (usb_dap_mode_cycle_packet_size(&sz, &cmp)) {
        (void)app_settings_save_dap_mode(sz, cmp);
        char msg[24];
        snprintf(msg, sizeof(msg), cmp ? "PKT %uB-C" : "PKT %uB", (unsigned)sz);
        toast_show(msg);
        ESP_LOGI(TAG, "DAP packet mode -> %uB%s", sz, cmp ? "-compat" : "");
    } else {
        toast_show("LOCKED");
        ESP_LOGI(TAG, "DAP packet mode locked while session active");
    }
}

static void on_spd_clicked(lv_event_t *e)
{
    (void)e;
    app_state_snapshot_t st;
    app_state_get(&st);
    const bool next = !st.dap_fast_clk;
    app_state_set_dap_fast_clk(next);
    (void)app_settings_save_dap_fast_clk(next);
    app_state_request_dap_clk_sync(next);
    toast_show(next ? "CLK: HIGH" : "CLK: LOW");
    ESP_LOGI(TAG, "DAP clock mode -> %s", next ? "HIGH-SPEED" : "LOW-SPEED");
}

static void refresh_status_cb(lv_timer_t *t)
{
    (void)t;
    static app_state_snapshot_t s_prev;
    static bool s_has_prev;

    app_state_snapshot_t st;
    app_state_get(&st);

    /* Only touch LVGL styles/labels when values actually change to avoid 10Hz full-screen redraws */
    if (!s_has_prev || st.link_online != s_prev.link_online ||
        (st.link_online && st.rssi != s_prev.rssi)) {
        char link_buf[32];
        if (st.link_online) {
            snprintf(link_buf, sizeof(link_buf), "LINK %ddBm", (int)st.rssi);
            lv_obj_set_style_text_color(s_link_label, lv_color_hex(0x4ADE80), LV_PART_MAIN);
        } else {
            snprintf(link_buf, sizeof(link_buf), "OFFLINE");
            lv_obj_set_style_text_color(s_link_label, lv_color_hex(0xF87171), LV_PART_MAIN);
        }
        lv_label_set_text(s_link_label, link_buf);
    }

    if (st.switching_mode) {
        if (!s_has_prev || !s_prev.switching_mode) {
            lv_label_set_text(s_mode_label, "REBOOTING...");
            style_card(s_mode_btn, 0x3F2E10, 0xF59E0B);
        }
        s_prev = st;
        s_has_prev = true;
        return;
    }

    const bool mode_changed = !s_has_prev || (st.mode != s_prev.mode) || s_prev.switching_mode;
    if (st.mode == PROBE_MODE_DAP) {
        if (mode_changed) {
            style_card(s_mode_btn, 0x132A46, 0x38BDF8);
            lv_label_set_text(s_mode_label, "DAP / JTAG");
            lv_obj_set_hidden(s_pkt_btn, false);
            lv_obj_set_hidden(s_spd_btn, false);
            lv_obj_set_hidden(s_state_box, false);
            lv_obj_set_hidden(s_isp_card, true);
        }

        if (mode_changed || st.dap_packet_size != s_prev.dap_packet_size ||
            st.dap_compat != s_prev.dap_compat) {
            char pbuf[24];
            snprintf(pbuf, sizeof(pbuf), st.dap_compat ? "%uB-C" : "PKT %uB",
                     (unsigned)st.dap_packet_size);
            lv_label_set_text(s_pkt_label, pbuf);
        }

        if (mode_changed || st.dap_fast_clk != s_prev.dap_fast_clk) {
            if (st.dap_fast_clk) {
                style_card(s_spd_btn, 0x10333B, 0x22D3EE);
                lv_label_set_text(s_spd_label, "SPD: HI");
                lv_obj_set_style_text_color(s_spd_label, lv_color_hex(0xA5F3FC), LV_PART_MAIN);
            } else {
                style_card(s_spd_btn, 0x332410, 0xF59E0B);
                lv_label_set_text(s_spd_label, "SPD: LO");
                lv_obj_set_style_text_color(s_spd_label, lv_color_hex(0xFDE68A), LV_PART_MAIN);
            }
        }

        if (mode_changed || st.dap_state != s_prev.dap_state) {
            if (st.dap_state == APP_DAP_STATE_ACTIVE) {
                style_card(s_state_box, 0x3B1618, 0xF87171);
                lv_label_set_text(s_state_label, "ACTIVE");
                lv_obj_set_style_text_color(s_state_label, lv_color_hex(0xFECACA), LV_PART_MAIN);
            } else if (st.dap_state == APP_DAP_STATE_SETUP) {
                style_card(s_state_box, 0x383211, 0xFACC15);
                lv_label_set_text(s_state_label, "SETUP");
                lv_obj_set_style_text_color(s_state_label, lv_color_hex(0xFEF08A), LV_PART_MAIN);
            } else {
                style_card(s_state_box, 0x122D1D, 0x4ADE80);
                lv_label_set_text(s_state_label, "READY");
                lv_obj_set_style_text_color(s_state_label, lv_color_hex(0xBBF7D0), LV_PART_MAIN);
            }
        }
    } else {
        if (mode_changed) {
            style_card(s_mode_btn, 0x2E1A47, 0xA855F7);
            lv_label_set_text(s_mode_label, "USB ISP");
            lv_obj_set_hidden(s_pkt_btn, true);
            lv_obj_set_hidden(s_spd_btn, true);
            lv_obj_set_hidden(s_state_box, true);
            lv_obj_set_hidden(s_isp_card, false);
        }

        if (mode_changed || st.target.connected != s_prev.target.connected ||
            st.target.vid != s_prev.target.vid || st.target.pid != s_prev.target.pid ||
            strncmp(st.target.label, s_prev.target.label, sizeof(st.target.label)) != 0) {
            char tbuf[44];
            if (st.target.connected) {
                snprintf(tbuf, sizeof(tbuf), "TGT: %s (%04X:%04X)",
                         st.target.label, st.target.vid, st.target.pid);
                lv_obj_set_style_text_color(s_tgt_label, lv_color_hex(0x4ADE80), LV_PART_MAIN);
            } else {
                snprintf(tbuf, sizeof(tbuf), "TGT: NO TARGET");
                lv_obj_set_style_text_color(s_tgt_label, lv_color_hex(0x94A3B8), LV_PART_MAIN);
            }
            lv_label_set_text(s_tgt_label, tbuf);
        }

        if (mode_changed || st.baud_rate != s_prev.baud_rate ||
            st.dtr != s_prev.dtr || st.rts != s_prev.rts) {
            char bbuf[44];
            snprintf(bbuf, sizeof(bbuf), "%lu bps   DTR:%d  RTS:%d",
                     (unsigned long)st.baud_rate, st.dtr ? 1 : 0, st.rts ? 1 : 0);
            lv_label_set_text(s_baud_label, bbuf);
        }

        if (mode_changed || st.tx_bytes != s_prev.tx_bytes || st.rx_bytes != s_prev.rx_bytes) {
            char cbuf[44];
            snprintf(cbuf, sizeof(cbuf), "TX: %lu B    RX: %lu B",
                     (unsigned long)st.tx_bytes, (unsigned long)st.rx_bytes);
            lv_label_set_text(s_bytes_label, cbuf);
        }
    }

    s_prev = st;
    s_has_prev = true;
}

static void build_widgets(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0B1120), LV_PART_MAIN);
    lv_obj_set_scrollable(scr, false);

    /* Top Status Bar (y=0..32): pure info, zero tiny buttons */
    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "WirelessProbe");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_set_style_text_color(title, lv_color_hex(0xF8FAFC), LV_PART_MAIN);
    lv_obj_set_pos(title, 10, 7);

    s_link_label = lv_label_create(scr);
    lv_label_set_text(s_link_label, "OFFLINE");
    lv_obj_set_style_text_font(s_link_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_align(s_link_label, LV_ALIGN_TOP_RIGHT, -10, 8);

    /* Row 1 (y=36..98, height 62px): BIG MODE button + HUGE FLIP button */
    s_mode_btn = lv_button_create(scr);
    lv_obj_set_pos(s_mode_btn, 8, 36);
    lv_obj_set_size(s_mode_btn, 206, 62);
    style_card(s_mode_btn, 0x132A46, 0x38BDF8);
    style_btn_pressed(s_mode_btn, 0x1D4ED8);
    lv_obj_add_event_cb(s_mode_btn, on_mode_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_set_ext_click_area(s_mode_btn, 6);
    s_mode_label = lv_label_create(s_mode_btn);
    lv_label_set_text(s_mode_label, "DAP / JTAG");
    lv_obj_set_style_text_font(s_mode_label, &lv_font_montserrat_20, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_mode_label, lv_color_hex(0xF8FAFC), LV_PART_MAIN);
    lv_obj_center(s_mode_label);

    s_flip_btn = lv_button_create(scr);
    lv_obj_set_pos(s_flip_btn, 222, 36);
    lv_obj_set_size(s_flip_btn, 90, 62);
    style_card(s_flip_btn, 0x1E293B, 0x64748B);
    style_btn_pressed(s_flip_btn, 0x334155);
    lv_obj_add_event_cb(s_flip_btn, on_flip_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_set_ext_click_area(s_flip_btn, 8);
    lv_obj_t *flip_lbl = lv_label_create(s_flip_btn);
    lv_label_set_text(flip_lbl, "FLIP");
    lv_obj_set_style_text_font(flip_lbl, &lv_font_montserrat_20, LV_PART_MAIN);
    lv_obj_set_style_text_color(flip_lbl, lv_color_hex(0xF1F5F9), LV_PART_MAIN);
    lv_obj_center(flip_lbl);

    /* Row 2 (y=104..166, height 62px): DAP mode controls */
    s_pkt_btn = lv_button_create(scr);
    lv_obj_set_pos(s_pkt_btn, 8, 104);
    lv_obj_set_size(s_pkt_btn, 120, 62);
    style_card(s_pkt_btn, 0x1E293B, 0x475569);
    style_btn_pressed(s_pkt_btn, 0x334155);
    lv_obj_add_event_cb(s_pkt_btn, on_pkt_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_set_ext_click_area(s_pkt_btn, 4);
    s_pkt_label = lv_label_create(s_pkt_btn);
    lv_label_set_text(s_pkt_label, "PKT 1024B");
    lv_obj_set_style_text_font(s_pkt_label, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_pkt_label, lv_color_hex(0xE2E8F0), LV_PART_MAIN);
    lv_obj_center(s_pkt_label);

    s_spd_btn = lv_button_create(scr);
    lv_obj_set_pos(s_spd_btn, 136, 104);
    lv_obj_set_size(s_spd_btn, 94, 62);
    style_card(s_spd_btn, 0x10333B, 0x22D3EE);
    style_btn_pressed(s_spd_btn, 0x164E63);
    lv_obj_add_event_cb(s_spd_btn, on_spd_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_set_ext_click_area(s_spd_btn, 4);
    s_spd_label = lv_label_create(s_spd_btn);
    lv_label_set_text(s_spd_label, "SPD: HI");
    lv_obj_set_style_text_font(s_spd_label, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_spd_label, lv_color_hex(0xA5F3FC), LV_PART_MAIN);
    lv_obj_center(s_spd_label);

    s_state_box = lv_obj_create(scr);
    lv_obj_set_pos(s_state_box, 238, 104);
    lv_obj_set_size(s_state_box, 74, 62);
    style_card(s_state_box, 0x122D1D, 0x4ADE80);
    s_state_label = lv_label_create(s_state_box);
    lv_label_set_text(s_state_label, "READY");
    lv_obj_set_style_text_font(s_state_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_center(s_state_label);

    /* Row 2 (y=104..166, width 304px): USB ISP mode telemetry card */
    s_isp_card = lv_obj_create(scr);
    lv_obj_set_pos(s_isp_card, 8, 104);
    lv_obj_set_size(s_isp_card, 304, 62);
    style_card(s_isp_card, 0x18132B, 0x7E22CE);
    lv_obj_set_hidden(s_isp_card, true);

    s_tgt_label = lv_label_create(s_isp_card);
    lv_obj_set_style_text_font(s_tgt_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_pos(s_tgt_label, 12, 4);

    s_baud_label = lv_label_create(s_isp_card);
    lv_obj_set_style_text_font(s_baud_label, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_baud_label, lv_color_hex(0xE2E8F0), LV_PART_MAIN);
    lv_obj_set_pos(s_baud_label, 12, 23);

    s_bytes_label = lv_label_create(s_isp_card);
    lv_obj_set_style_text_font(s_bytes_label, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_bytes_label, lv_color_hex(0x94A3B8), LV_PART_MAIN);
    lv_obj_set_pos(s_bytes_label, 12, 42);

    /* Toast feedback badge (centered, hidden by default) */
    s_toast = lv_label_create(scr);
    lv_obj_set_style_text_font(s_toast, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_toast, lv_color_hex(0xFEF08A), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_toast, lv_color_hex(0x0F172A), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_toast, LV_OPA_90, LV_PART_MAIN);
    lv_obj_set_style_border_color(s_toast, lv_color_hex(0xFACC15), LV_PART_MAIN);
    lv_obj_set_style_border_width(s_toast, 2, LV_PART_MAIN);
    lv_obj_set_style_radius(s_toast, 8, LV_PART_MAIN);
    lv_obj_set_style_pad_all(s_toast, 8, LV_PART_MAIN);
    lv_obj_center(s_toast);
    lv_obj_set_hidden(s_toast, true);
}

void ui_lvgl_request_flip(void)
{
    s_flip_req = true;
}

static void lvgl_task(void *arg)
{
    (void)arg;
    esp_task_wdt_add(NULL);
    for (;;) {
        if (s_flip_req) {
            s_flip_req = false;
            const bool nf = !display_i80_is_flipped();
            (void)display_i80_set_flipped(nf);
            app_state_set_flipped(nf);
            (void)app_settings_save_lcd_flipped(nf);
            s_force_redraw = true;
            ESP_LOGI(TAG, "[CMD] FLIP -> %s", nf ? "180deg" : "normal");
            toast_show(nf ? "FLIPPED 180" : "NORMAL");
        }
        if (s_force_redraw) {
            s_force_redraw = false;
            lv_obj_invalidate(lv_screen_active());
        }
        lv_timer_handler();
        esp_task_wdt_reset();
        const TickType_t d = pdMS_TO_TICKS(LVGL_TASK_MS);
        vTaskDelay(d ? d : 1);
    }
}

esp_err_t ui_lvgl_init(void)
{
    app_state_snapshot_t st;
    app_state_get(&st);
    (void)display_i80_set_flipped(st.lcd_flipped);

    ESP_RETURN_ON_ERROR(display_i80_init(), TAG, "display init failed");

    esp_err_t terr = touch_cst816d_init();
    if (terr != ESP_OK) {
        ESP_LOGW(TAG, "Touch init failed: %s", esp_err_to_name(terr));
    }

    lv_init();

    s_disp = lv_display_create(TX_LCD_H_RES, TX_LCD_V_RES);
    if (!s_disp) {
        return ESP_ERR_NO_MEM;
    }
    lv_display_set_color_format(s_disp, LV_COLOR_FORMAT_RGB565);

    s_flush_sem = xSemaphoreCreateBinary();
    if (!s_flush_sem) {
        return ESP_ERR_NO_MEM;
    }
    lv_display_set_flush_wait_cb(s_disp, flush_wait_cb);

    void *buf1 = esp_lcd_i80_alloc_draw_buffer(display_i80_io(), LVGL_BUF_BYTES,
                                               MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    void *buf2 = esp_lcd_i80_alloc_draw_buffer(display_i80_io(), LVGL_BUF_BYTES,
                                               MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!buf1 || !buf2) {
        ESP_LOGE(TAG, "Failed to allocate LVGL draw buffers");
        return ESP_ERR_NO_MEM;
    }
    lv_display_set_buffers(s_disp, buf1, buf2, LVGL_BUF_BYTES, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(s_disp, lv_flush_cb);

    const esp_lcd_panel_io_callbacks_t cbs = {
        .on_color_trans_done = on_color_trans_done,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_register_event_callbacks(display_i80_io(), &cbs, s_disp),
                        TAG, "register trans callback failed");

    const esp_timer_create_args_t tick_args = {
        .callback = lv_tick_cb,
        .name = "lvgl_tick",
    };
    esp_timer_handle_t tick_timer = NULL;
    ESP_RETURN_ON_ERROR(esp_timer_create(&tick_args, &tick_timer), TAG, "tick timer failed");
    ESP_RETURN_ON_ERROR(esp_timer_start_periodic(tick_timer, LVGL_TICK_MS * 1000), TAG, "tick start failed");

    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, lv_touch_read_cb);
    lv_indev_set_display(indev, s_disp);

    build_widgets();
    lv_timer_create(refresh_status_cb, 100, NULL);
    refresh_status_cb(NULL);

    BaseType_t ok = xTaskCreatePinnedToCore(lvgl_task, "lvgl", 8192, NULL, 4, NULL, 1);
    if (ok != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "LVGL 9.6 UI ready (%dx%d, flip=%d, semaphore wait)",
             TX_LCD_H_RES, TX_LCD_V_RES, st.lcd_flipped ? 1 : 0);
    return ESP_OK;
}
