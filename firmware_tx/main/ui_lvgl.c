#include "ui_lvgl.h"

#include <stdio.h>

#include "app_settings.h"
#include "app_state.h"
#include "display_i80.h"
#include "esp_heap_caps.h"
#include "esp_lcd_io_i80.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "touch_cst816d.h"
#include "tx_board.h"
#include "usb_dap_mode.h"

static const char *TAG = "ui";

#define LVGL_BUF_LINES   40U
#define LVGL_BUF_BYTES   (TX_LCD_H_RES * LVGL_BUF_LINES * sizeof(uint16_t))

static lv_display_t *s_disp;
static lv_obj_t *s_link_label;
static lv_obj_t *s_mode_btn;
static lv_obj_t *s_mode_label;
static lv_obj_t *s_pkt_btn;
static lv_obj_t *s_pkt_label;
static lv_obj_t *s_state_box;
static lv_obj_t *s_state_label;
static lv_obj_t *s_isp_card;
static lv_obj_t *s_tgt_label;
static lv_obj_t *s_baud_label;
static lv_obj_t *s_bytes_label;
static volatile bool s_force_redraw;

static uint32_t lv_tick_get_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000LL);
}

static bool lcd_trans_done_cb(esp_lcd_panel_io_handle_t io,
                              esp_lcd_panel_io_event_data_t *edata,
                              void *user_ctx)
{
    (void)io;
    (void)edata;
    (void)user_ctx;
    if (s_disp) {
        lv_display_flush_ready(s_disp);
    }
    return false;
}

static void lv_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    esp_lcd_panel_handle_t panel = display_i80_panel();
    if (!panel) {
        lv_display_flush_ready(disp);
        return;
    }
    const esp_err_t err = esp_lcd_panel_draw_bitmap(panel,
                                                    area->x1, area->y1,
                                                    area->x2 + 1, area->y2 + 1,
                                                    px_map);
    if (err != ESP_OK) {
        lv_display_flush_ready(disp);
    }
}

static void lv_touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    int16_t x = 0, y = 0;
    bool pressed = false;
    touch_cst816d_read(&x, &y, &pressed, display_i80_is_flipped());
    data->state = pressed ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
    data->point.x = x;
    data->point.y = y;
}

static void style_card(lv_obj_t *obj, uint32_t bg, uint32_t border)
{
    lv_obj_set_style_bg_color(obj, lv_color_hex(bg), 0);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(obj, lv_color_hex(border), 0);
    lv_obj_set_style_border_width(obj, 2, 0);
    lv_obj_set_style_radius(obj, 8, 0);
    lv_obj_set_style_pad_all(obj, 0, 0);
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
}

static void on_flip_clicked(lv_event_t *e)
{
    (void)e;
    const bool nf = !display_i80_is_flipped();
    (void)display_i80_set_flipped(nf);
    app_state_set_flipped(nf);
    (void)app_settings_save_lcd_flipped(nf);
    s_force_redraw = true;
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
    lv_label_set_text(s_mode_label, "SWITCHING...");
    app_state_request_mode_switch(next);
}

static void on_pkt_clicked(lv_event_t *e)
{
    (void)e;
    uint16_t sz = 0;
    bool cmp = false;
    if (usb_dap_mode_cycle_packet_size(&sz, &cmp)) {
        (void)app_settings_save_dap_mode(sz, cmp);
        ESP_LOGI(TAG, "DAP packet mode -> %uB%s", sz, cmp ? "-compat" : "");
    } else {
        ESP_LOGI(TAG, "DAP packet mode locked while session active");
    }
}

static void refresh_ui(void)
{
    app_state_snapshot_t st;
    app_state_get(&st);

    char link_buf[32];
    if (st.link_online) {
        snprintf(link_buf, sizeof(link_buf), "LINK %ddBm", (int)st.rssi);
        lv_obj_set_style_text_color(s_link_label, lv_color_hex(0x4ADE80), 0);
    } else {
        snprintf(link_buf, sizeof(link_buf), "OFFLINE");
        lv_obj_set_style_text_color(s_link_label, lv_color_hex(0xF87171), 0);
    }
    lv_label_set_text(s_link_label, link_buf);

    if (st.switching_mode) {
        lv_label_set_text(s_mode_label, "REBOOTING...");
        style_card(s_mode_btn, 0x3F2E10, 0xF59E0B);
        return;
    }

    if (st.mode == PROBE_MODE_DAP) {
        style_card(s_mode_btn, 0x132A46, 0x38BDF8);
        lv_label_set_text(s_mode_label, "MODE: DAP / JTAG");
        lv_obj_remove_flag(s_pkt_btn, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_state_box, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_isp_card, LV_OBJ_FLAG_HIDDEN);

        char pbuf[24];
        if (st.dap_compat) {
            snprintf(pbuf, sizeof(pbuf), "PKT: %uB-C", st.dap_packet_size);
        } else {
            snprintf(pbuf, sizeof(pbuf), "PKT: %uB", st.dap_packet_size);
        }
        lv_label_set_text(s_pkt_label, pbuf);

        if (st.dap_state == APP_DAP_STATE_ACTIVE) {
            style_card(s_state_box, 0x3B1618, 0xF87171);
            lv_label_set_text(s_state_label, "ACTIVE");
            lv_obj_set_style_text_color(s_state_label, lv_color_hex(0xFECACA), 0);
        } else if (st.dap_state == APP_DAP_STATE_SETUP) {
            style_card(s_state_box, 0x383211, 0xFACC15);
            lv_label_set_text(s_state_label, "SETUP");
            lv_obj_set_style_text_color(s_state_label, lv_color_hex(0xFEF08A), 0);
        } else {
            style_card(s_state_box, 0x122D1D, 0x4ADE80);
            lv_label_set_text(s_state_label, "READY");
            lv_obj_set_style_text_color(s_state_label, lv_color_hex(0xBBF7D0), 0);
        }
    } else {
        style_card(s_mode_btn, 0x2E1A47, 0xA855F7);
        lv_label_set_text(s_mode_label, "MODE: USB ISP");
        lv_obj_add_flag(s_pkt_btn, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_state_box, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_isp_card, LV_OBJ_FLAG_HIDDEN);

        char tbuf[40];
        if (st.target.connected) {
            snprintf(tbuf, sizeof(tbuf), "TGT: %s (%04X:%04X)",
                     st.target.label, st.target.vid, st.target.pid);
            lv_obj_set_style_text_color(s_tgt_label, lv_color_hex(0x4ADE80), 0);
        } else {
            snprintf(tbuf, sizeof(tbuf), "TGT: NO TARGET");
            lv_obj_set_style_text_color(s_tgt_label, lv_color_hex(0x94A3B8), 0);
        }
        lv_label_set_text(s_tgt_label, tbuf);

        char bbuf[40];
        snprintf(bbuf, sizeof(bbuf), "%lu bps  DTR:%d RTS:%d",
                 (unsigned long)st.baud_rate, st.dtr ? 1 : 0, st.rts ? 1 : 0);
        lv_label_set_text(s_baud_label, bbuf);

        char cbuf[40];
        snprintf(cbuf, sizeof(cbuf), "TX:%luB  RX:%luB",
                 (unsigned long)st.tx_bytes, (unsigned long)st.rx_bytes);
        lv_label_set_text(s_bytes_label, cbuf);
    }
}

static void lvgl_task(void *arg)
{
    (void)arg;
    for (;;) {
        refresh_ui();
        if (s_force_redraw) {
            s_force_redraw = false;
            lv_obj_invalidate(lv_screen_active());
        }
        lv_timer_handler();
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

esp_err_t ui_lvgl_init(void)
{
    app_state_snapshot_t st;
    app_state_get(&st);
    (void)display_i80_set_flipped(st.lcd_flipped);

    esp_err_t err = display_i80_init(lcd_trans_done_cb, NULL);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Display init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = touch_cst816d_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Touch init failed: %s", esp_err_to_name(err));
    }

    lv_init();
    lv_tick_set_cb(lv_tick_get_ms);

    s_disp = lv_display_create(TX_LCD_H_RES, TX_LCD_V_RES);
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

    lv_indev_t *indev = lv_indev_create();
    lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(indev, lv_touch_read_cb);

    /* Root screen */
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0F172A), 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    /* Top Bar */
    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "WirelessProbe");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0xF8FAFC), 0);
    lv_obj_set_pos(title, 10, 8);

    s_link_label = lv_label_create(scr);
    lv_label_set_text(s_link_label, "OFFLINE");
    lv_obj_set_style_text_font(s_link_label, &lv_font_montserrat_12, 0);
    lv_obj_set_pos(s_link_label, 148, 10);

    lv_obj_t *flip_btn = lv_button_create(scr);
    lv_obj_set_size(flip_btn, 58, 28);
    lv_obj_set_pos(flip_btn, TX_LCD_H_RES - 66, 4);
    style_card(flip_btn, 0x1E293B, 0x475569);
    lv_obj_add_event_cb(flip_btn, on_flip_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_set_ext_click_area(flip_btn, 8);
    lv_obj_t *flip_lbl = lv_label_create(flip_btn);
    lv_label_set_text(flip_lbl, "FLIP");
    lv_obj_set_style_text_font(flip_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(flip_lbl, lv_color_hex(0xCBD5E1), 0);
    lv_obj_center(flip_lbl);

    /* Mode Switch Button (primary action) */
    s_mode_btn = lv_button_create(scr);
    lv_obj_set_size(s_mode_btn, TX_LCD_H_RES - 16, 48);
    lv_obj_set_pos(s_mode_btn, 8, 38);
    style_card(s_mode_btn, 0x132A46, 0x38BDF8);
    lv_obj_add_event_cb(s_mode_btn, on_mode_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_set_ext_click_area(s_mode_btn, 6);
    s_mode_label = lv_label_create(s_mode_btn);
    lv_label_set_text(s_mode_label, "MODE: DAP / JTAG");
    lv_obj_set_style_text_font(s_mode_label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_mode_label, lv_color_hex(0xF8FAFC), 0);
    lv_obj_center(s_mode_label);

    /* Bottom Area: DAP Mode */
    s_pkt_btn = lv_button_create(scr);
    lv_obj_set_size(s_pkt_btn, 168, 68);
    lv_obj_set_pos(s_pkt_btn, 8, 94);
    style_card(s_pkt_btn, 0x1E293B, 0x64748B);
    lv_obj_add_event_cb(s_pkt_btn, on_pkt_clicked, LV_EVENT_CLICKED, NULL);
    lv_obj_set_ext_click_area(s_pkt_btn, 6);
    s_pkt_label = lv_label_create(s_pkt_btn);
    lv_label_set_text(s_pkt_label, "PKT: 1024B");
    lv_obj_set_style_text_font(s_pkt_label, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_pkt_label, lv_color_hex(0xE2E8F0), 0);
    lv_obj_center(s_pkt_label);

    s_state_box = lv_obj_create(scr);
    lv_obj_set_size(s_state_box, 128, 68);
    lv_obj_set_pos(s_state_box, 184, 94);
    style_card(s_state_box, 0x122D1D, 0x4ADE80);
    s_state_label = lv_label_create(s_state_box);
    lv_label_set_text(s_state_label, "READY");
    lv_obj_set_style_text_font(s_state_label, &lv_font_montserrat_20, 0);
    lv_obj_center(s_state_label);

    /* Bottom Area: USB ISP Mode */
    s_isp_card = lv_obj_create(scr);
    lv_obj_set_size(s_isp_card, TX_LCD_H_RES - 16, 68);
    lv_obj_set_pos(s_isp_card, 8, 94);
    style_card(s_isp_card, 0x1E293B, 0x7E22CE);
    lv_obj_add_flag(s_isp_card, LV_OBJ_FLAG_HIDDEN);

    s_tgt_label = lv_label_create(s_isp_card);
    lv_obj_set_style_text_font(s_tgt_label, &lv_font_montserrat_14, 0);
    lv_obj_set_pos(s_tgt_label, 12, 6);

    s_baud_label = lv_label_create(s_isp_card);
    lv_obj_set_style_text_font(s_baud_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_baud_label, lv_color_hex(0xE2E8F0), 0);
    lv_obj_set_pos(s_baud_label, 12, 26);

    s_bytes_label = lv_label_create(s_isp_card);
    lv_obj_set_style_text_font(s_bytes_label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_bytes_label, lv_color_hex(0x94A3B8), 0);
    lv_obj_set_pos(s_bytes_label, 12, 46);

    refresh_ui();
    xTaskCreatePinnedToCore(lvgl_task, "lvgl", 6144, NULL, 4, NULL, 1);
    ESP_LOGI(TAG, "LVGL 9.6 UI ready");
    return ESP_OK;
}
