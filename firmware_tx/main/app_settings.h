#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "probe_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    probe_mode_t mode;
    uint16_t dap_packet_size;
    bool dap_compat;
    bool dap_fast_clk;
    bool lcd_flipped;
} app_settings_t;

esp_err_t app_settings_init(void);
void app_settings_load(app_settings_t *out);
esp_err_t app_settings_save_mode(probe_mode_t mode);
esp_err_t app_settings_save_dap_mode(uint16_t packet_size, bool compat);
esp_err_t app_settings_save_dap_fast_clk(bool fast_clk);
esp_err_t app_settings_save_lcd_flipped(bool flipped);

#ifdef __cplusplus
}
#endif
