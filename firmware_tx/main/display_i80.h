#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t display_i80_init(esp_lcd_panel_io_color_trans_done_cb_t done_cb, void *user_ctx);
esp_err_t display_i80_set_flipped(bool flipped);
bool display_i80_is_flipped(void);
esp_lcd_panel_handle_t display_i80_panel(void);
esp_lcd_panel_io_handle_t display_i80_io(void);

#ifdef __cplusplus
}
#endif
