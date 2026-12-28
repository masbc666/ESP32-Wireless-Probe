#include "app_settings.h"

#include "dap_defs.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "settings";

#define NVS_NS           "wp_cfg"
#define KEY_MODE         "mode"
#define KEY_DAP_SIZE     "dap_sz"
#define KEY_DAP_COMPAT   "dap_cmp"
#define KEY_DAP_FAST_CLK "dap_fclk"
#define KEY_LCD_FLIP     "lcd_flp"

esp_err_t app_settings_init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    return ret;
}

void app_settings_load(app_settings_t *out)
{
    out->mode = PROBE_MODE_DAP;
    out->dap_packet_size = DAP_PACKET_SIZE;
    out->dap_compat = false;
    out->dap_fast_clk = true;
    out->lcd_flipped = false;

    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;
    }

    uint8_t u8 = 0;
    uint16_t u16 = 0;
    if (nvs_get_u8(h, KEY_MODE, &u8) == ESP_OK && (u8 == PROBE_MODE_DAP || u8 == PROBE_MODE_USB_ISP)) {
        out->mode = (probe_mode_t)u8;
    }
    if (nvs_get_u16(h, KEY_DAP_SIZE, &u16) == ESP_OK &&
        (u16 == 64U || u16 == 256U || u16 == 1024U)) {
        out->dap_packet_size = u16;
    }
    if (nvs_get_u8(h, KEY_DAP_COMPAT, &u8) == ESP_OK) {
        out->dap_compat = (u8 != 0U);
        if (out->dap_packet_size == 64U) {
            out->dap_compat = false;
        }
    }
    if (nvs_get_u8(h, KEY_DAP_FAST_CLK, &u8) == ESP_OK) {
        out->dap_fast_clk = (u8 != 0U);
    }
    if (nvs_get_u8(h, KEY_LCD_FLIP, &u8) == ESP_OK) {
        out->lcd_flipped = (u8 != 0U);
    }
    nvs_close(h);
    ESP_LOGI(TAG, "Loaded: mode=%s pkt=%u%s clk=%s flip=%d",
             (out->mode == PROBE_MODE_DAP) ? "DAP/JTAG" : "USB_ISP",
             out->dap_packet_size, out->dap_compat ? "-compat" : "",
             out->dap_fast_clk ? "HI" : "LO", out->lcd_flipped ? 1 : 0);
}

esp_err_t app_settings_save_mode(probe_mode_t mode)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (ret != ESP_OK) return ret;
    ret = nvs_set_u8(h, KEY_MODE, (uint8_t)mode);
    if (ret == ESP_OK) ret = nvs_commit(h);
    nvs_close(h);
    return ret;
}

esp_err_t app_settings_save_dap_mode(uint16_t packet_size, bool compat)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (ret != ESP_OK) return ret;
    ret = nvs_set_u16(h, KEY_DAP_SIZE, packet_size);
    if (ret == ESP_OK) ret = nvs_set_u8(h, KEY_DAP_COMPAT, compat ? 1U : 0U);
    if (ret == ESP_OK) ret = nvs_commit(h);
    nvs_close(h);
    return ret;
}

esp_err_t app_settings_save_dap_fast_clk(bool fast_clk)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (ret != ESP_OK) return ret;
    ret = nvs_set_u8(h, KEY_DAP_FAST_CLK, fast_clk ? 1U : 0U);
    if (ret == ESP_OK) ret = nvs_commit(h);
    nvs_close(h);
    return ret;
}

esp_err_t app_settings_save_lcd_flipped(bool flipped)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (ret != ESP_OK) return ret;
    ret = nvs_set_u8(h, KEY_LCD_FLIP, flipped ? 1U : 0U);
    if (ret == ESP_OK) ret = nvs_commit(h);
    nvs_close(h);
    return ret;
}
