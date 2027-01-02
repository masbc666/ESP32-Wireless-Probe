#include "touch_cst816d.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "tx_board.h"

static const char *TAG = "touch";

#define TP_REG_DATA          0x02U
#define TP_DATA_LEN          7U
#define TP_XFER_TIMEOUT_MS   100U

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static SemaphoreHandle_t s_sem;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static bool s_pressed;
static uint16_t s_raw_x;
static uint16_t s_raw_y;
static int64_t s_last_evt_us;
static uint32_t s_pt_cnt;
static int64_t s_last_log_us;

static void IRAM_ATTR tp_int_isr(void *arg)
{
    (void)arg;
    BaseType_t hpw = pdFALSE;
    xSemaphoreGiveFromISR(s_sem, &hpw);
    if (hpw == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

static void tp_task(void *arg)
{
    (void)arg;
    const uint8_t reg = TP_REG_DATA;
    uint8_t buf[TP_DATA_LEN];
    for (;;) {
        (void)xSemaphoreTake(s_sem, portMAX_DELAY);
        if (i2c_master_transmit_receive(s_dev, &reg, 1, buf, sizeof(buf),
                                        TP_XFER_TIMEOUT_MS) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        /* CST816D INT is active-low; on POSEDGE buf[0] (FingerNum) may already be 0 while
         * buf[1..4] holds the tap coordinates. Release is handled by TX_TOUCH_RELEASE_TIMEOUT_MS. */
        const uint16_t x = (uint16_t)(((buf[1] & 0x0FU) << 8) | buf[2]);
        const uint16_t y = (uint16_t)(((buf[3] & 0x0FU) << 8) | buf[4]);
        const int64_t now_us = esp_timer_get_time();

        portENTER_CRITICAL(&s_mux);
        s_pressed = true;
        s_raw_x = x;
        s_raw_y = y;
        s_last_evt_us = now_us;
        portEXIT_CRITICAL(&s_mux);

        s_pt_cnt++;
    }
}

esp_err_t touch_cst816d_init(void)
{
    /* Proven CST816D reset sequence: high 200ms -> low 10ms -> high 200ms */
    const gpio_config_t rst_cfg = {
        .pin_bit_mask = BIT64(TX_PIN_TOUCH_RST),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&rst_cfg), TAG, "rst gpio failed");
    gpio_set_level(TX_PIN_TOUCH_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(200));
    gpio_set_level(TX_PIN_TOUCH_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(TX_PIN_TOUCH_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(200));

    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = TX_TOUCH_I2C_PORT,
        .sda_io_num = TX_PIN_TOUCH_SDA,
        .scl_io_num = TX_PIN_TOUCH_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags = { .enable_internal_pullup = true },
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_bus), TAG, "i2c bus failed");

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = TX_TOUCH_I2C_ADDR,
        .scl_speed_hz = TX_TOUCH_I2C_HZ,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev), TAG, "i2c add dev failed");

    s_sem = xSemaphoreCreateBinary();
    if (!s_sem) {
        return ESP_ERR_NO_MEM;
    }

    const gpio_config_t int_cfg = {
        .pin_bit_mask = BIT64(TX_PIN_TOUCH_INT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_POSEDGE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&int_cfg), TAG, "int gpio failed");
    esp_err_t err = gpio_install_isr_service(0);
    if (err == ESP_ERR_INVALID_STATE) {
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        err = gpio_isr_handler_add(TX_PIN_TOUCH_INT, tp_int_isr, NULL);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "INT isr unavailable: %s", esp_err_to_name(err));
    }

    /* Priority 3 < lvgl_task (4) so noisy touch interrupts can never starve UI TWDT */
    xTaskCreatePinnedToCore(tp_task, "tp_task", 3072, NULL, 3, NULL, 1);
    ESP_LOGI(TAG, "CST816D ready (I2C 400kHz, addr=0x%02X, POSEDGE, calibrated map)", TX_TOUCH_I2C_ADDR);
    return ESP_OK;
}

void touch_cst816d_read(int16_t *x, int16_t *y, bool *pressed, bool lcd_flipped)
{
    bool down = false;
    uint16_t rx = 0, ry = 0;
    const int64_t now_us = esp_timer_get_time();

    portENTER_CRITICAL(&s_mux);
    if (s_pressed && (now_us - s_last_evt_us) < ((int64_t)TX_TOUCH_RELEASE_TIMEOUT_MS * 1000LL)) {
        down = true;
        rx = s_raw_x;
        ry = s_raw_y;
    }
    portEXIT_CRITICAL(&s_mux);

    if (!down) {
        *pressed = false;
        *x = 0;
        *y = 0;
        return;
    }

    /* Calibrated mapping matching ST7789 MADCTL (display_i80_set_flipped):
     *   Unflipped (swap_xy=1, mirror_x=0, mirror_y=1): sx = (320 - 1) - ry, sy = rx
     *   Flipped   (swap_xy=1, mirror_x=1, mirror_y=0): ux = 319 - sx,       uy = 171 - sy */
    int16_t sx = (int16_t)(TX_LCD_NATIVE_H - 1) - (int16_t)ry;
    int16_t sy = (int16_t)rx;
    int16_t ux = lcd_flipped ? ((int16_t)(TX_LCD_H_RES - 1) - sx) : sx;
    int16_t uy = lcd_flipped ? ((int16_t)(TX_LCD_V_RES - 1) - sy) : sy;

    if (ux < 0) ux = 0;
    if (ux >= TX_LCD_H_RES) ux = TX_LCD_H_RES - 1;
    if (uy < 0) uy = 0;
    if (uy >= TX_LCD_V_RES) uy = TX_LCD_V_RES - 1;

    if ((now_us - s_last_log_us) > 250000LL) {
        s_last_log_us = now_us;
        ESP_LOGI(TAG, "touch #%lu raw=(%u,%u) -> ui=(%d,%d) flip=%d",
                 (unsigned long)s_pt_cnt, rx, ry, ux, uy, lcd_flipped ? 1 : 0);
    }

    *pressed = true;
    *x = ux;
    *y = uy;
}
