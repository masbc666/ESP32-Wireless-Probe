#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t touch_cst816d_init(void);
void touch_cst816d_read(int16_t *x, int16_t *y, bool *pressed, bool lcd_flipped);

#ifdef __cplusplus
}
#endif
