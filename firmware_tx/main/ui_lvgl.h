#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t ui_lvgl_init(void);
void ui_lvgl_request_flip(void);

#ifdef __cplusplus
}
#endif
