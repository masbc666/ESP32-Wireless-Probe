#include "display_i80.h"

#include "esp_check.h"
#include "esp_lcd_io_i80.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_log.h"
#include "tx_board.h"

static const char *TAG = "disp_i80";

#define LCD_MAX_TRANSFER_BYTES (TX_LCD_H_RES * 40 * 2)

static esp_lcd_panel_handle_t s_panel;
static esp_lcd_panel_io_handle_t s_io;
static bool s_flipped;

esp_err_t display_i80_init(esp_lcd_panel_io_color_trans_done_cb_t done_cb, void *user_ctx)
{
    esp_lcd_i80_bus_handle_t bus = NULL;
    const esp_lcd_i80_bus_config_t bus_cfg = {
        .clk_src = LCD_CLK_SRC_DEFAULT,
        .dc_gpio_num = TX_PIN_LCD_RS,
        .wr_gpio_num = TX_PIN_LCD_WR,
        .data_gpio_nums = {
            TX_PIN_LCD_D0, TX_PIN_LCD_D1, TX_PIN_LCD_D2, TX_PIN_LCD_D3,
            TX_PIN_LCD_D4, TX_PIN_LCD_D5, TX_PIN_LCD_D6, TX_PIN_LCD_D7,
        },
        .bus_width = 8,
        .max_transfer_bytes = LCD_MAX_TRANSFER_BYTES,
        .dma_burst_size = 64,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_i80_bus(&bus_cfg, &bus), TAG, "new i80 bus failed");

    const esp_lcd_panel_io_i80_config_t io_cfg = {
        .cs_gpio_num = TX_PIN_LCD_CS,
        .pclk_hz = TX_LCD_PCLK_HZ,
        .trans_queue_depth = 10,
        .on_color_trans_done = done_cb,
        .user_ctx = user_ctx,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .dc_levels = {
            .dc_idle_level = 0,
            .dc_cmd_level = 0,
            .dc_dummy_level = 0,
            .dc_data_level = 1,
        },
        .flags = {
            .cs_active_high = 0,
            .reverse_color_bits = 0,
            .swap_color_bytes = 1,
            .pclk_active_neg = 0,
            .pclk_idle_low = 0,
        },
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_i80(bus, &io_cfg, &s_io), TAG, "new i80 io failed");

    const esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = TX_PIN_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st7789(s_io, &panel_cfg, &s_panel), TAG, "new st7789 failed");

    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(s_panel), TAG, "reset failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_panel), TAG, "init failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_set_gap(s_panel, TX_LCD_GAP_X, TX_LCD_GAP_Y), TAG, "set gap failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_invert_color(s_panel, true), TAG, "invert color failed");
    ESP_RETURN_ON_ERROR(display_i80_set_flipped(s_flipped), TAG, "orientation failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_panel, true), TAG, "disp on failed");

    ESP_LOGI(TAG, "ST7789 I80 ready (%dx%d, %dMHz)",
             TX_LCD_H_RES, TX_LCD_V_RES, TX_LCD_PCLK_HZ / 1000000);
    return ESP_OK;
}

esp_err_t display_i80_set_flipped(bool flipped)
{
    s_flipped = flipped;
    if (!s_panel) {
        return ESP_OK;
    }
    ESP_RETURN_ON_ERROR(esp_lcd_panel_swap_xy(s_panel, true), TAG, "swap_xy failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_mirror(s_panel, flipped, !flipped), TAG, "mirror failed");
    return ESP_OK;
}

bool display_i80_is_flipped(void)
{
    return s_flipped;
}

esp_lcd_panel_handle_t display_i80_panel(void)
{
    return s_panel;
}

esp_lcd_panel_io_handle_t display_i80_io(void)
{
    return s_io;
}
