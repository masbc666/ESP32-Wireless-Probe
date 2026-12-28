#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#define JAM_CHANNEL        6U
#define JAM_MAX_LEN        1470U
#define ECHO_EXIT_MAGIC    "~~~EXIT~~~"
#define ECHO_EXIT_LEN      10U

static const uint8_t s_bcast_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static volatile bool s_jam_on = false;
static volatile bool s_echo_mode = false;
static volatile uint16_t s_pkt_len = JAM_MAX_LEN;

static volatile uint32_t s_tx_cb_ok = 0;
static volatile uint32_t s_tx_cb_fail = 0;
static volatile uint32_t s_tx_nomem = 0;
static volatile uint32_t s_tx_bytes = 0;
static volatile uint32_t s_last_pps = 0;
static volatile uint32_t s_last_kbps = 0;

static uint8_t s_payload[JAM_MAX_LEN];

static void uart_puts(const char *s)
{
    uart_write_bytes(UART_NUM_0, s, strlen(s));
}

static void print_stats(void)
{
    char buf[160];
    const int n = snprintf(
        buf, sizeof(buf),
        "[JAM] ch=%u on=%d len=%u tx_ok=%" PRIu32 " tx_fail=%" PRIu32
        " nomem=%" PRIu32 " pps=%" PRIu32 " kbps=%" PRIu32 "\r\n",
        (unsigned)JAM_CHANNEL,
        s_jam_on ? 1 : 0,
        (unsigned)s_pkt_len,
        s_tx_cb_ok,
        s_tx_cb_fail,
        s_tx_nomem,
        s_last_pps,
        s_last_kbps);
    if (n > 0) {
        uart_write_bytes(UART_NUM_0, buf, (size_t)n);
    }
}

static void espnow_send_cb(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
    (void)tx_info;
    if (status == ESP_NOW_SEND_SUCCESS) {
        s_tx_cb_ok++;
    } else {
        s_tx_cb_fail++;
    }
}

static void flood_task(void *arg)
{
    (void)arg;
    uint32_t seq = 0;
    uint32_t burst = 0;

    for (size_t i = 0; i < sizeof(s_payload); i++) {
        s_payload[i] = (uint8_t)((i * 37U + 0x5AU) & 0xFFU);
    }

    for (;;) {
        if (!s_jam_on) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        const uint16_t len = s_pkt_len;
        memcpy(s_payload, &seq, sizeof(seq));
        seq++;

        const esp_err_t err = esp_now_send(s_bcast_mac, s_payload, len);
        if (err == ESP_OK) {
            s_tx_bytes += len;
            if ((++burst & 0x07U) == 0U) {
                vTaskDelay(1);
            }
        } else if (err == ESP_ERR_ESPNOW_NO_MEM) {
            s_tx_nomem++;
            vTaskDelay(1);
        } else {
            s_tx_cb_fail++;
            vTaskDelay(1);
        }
    }
}

static void stats_task(void *arg)
{
    (void)arg;
    uint32_t prev_ok = 0;
    uint32_t prev_bytes = 0;
    int64_t prev_us = esp_timer_get_time();

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        const int64_t now_us = esp_timer_get_time();
        const uint32_t ok = s_tx_cb_ok;
        const uint32_t bytes = s_tx_bytes;
        const double dt = (double)(now_us - prev_us) / 1000000.0;
        if (dt > 0.05) {
            s_last_pps = (uint32_t)((double)(ok - prev_ok) / dt);
            s_last_kbps = (uint32_t)(((double)(bytes - prev_bytes) * 8.0) / (dt * 1000.0));
        }
        prev_ok = ok;
        prev_bytes = bytes;
        prev_us = now_us;

        if (!s_echo_mode) {
            print_stats();
        }
    }
}

static void handle_line(const char *line)
{
    if (strcmp(line, "START") == 0) {
        s_jam_on = true;
        uart_puts("[JAM] STARTED\r\n");
        print_stats();
    } else if (strcmp(line, "STOP") == 0) {
        s_jam_on = false;
        uart_puts("[JAM] STOPPED\r\n");
        print_stats();
    } else if (strncmp(line, "LEN ", 4) == 0) {
        int val = atoi(line + 4);
        if (val < 16) val = 16;
        if (val > (int)JAM_MAX_LEN) val = (int)JAM_MAX_LEN;
        s_pkt_len = (uint16_t)val;
        char resp[64];
        snprintf(resp, sizeof(resp), "[JAM] LEN=%u\r\n", (unsigned)s_pkt_len);
        uart_puts(resp);
    } else if (strcmp(line, "ECHO ON") == 0) {
        s_echo_mode = true;
        uart_puts("ECHO_READY\r\n");
    } else if (strcmp(line, "STATS") == 0) {
        print_stats();
    } else {
        uart_puts("[JAM] CMD: START | STOP | LEN <16..1470> | ECHO ON | STATS\r\n");
    }
}

static void uart_task(void *arg)
{
    (void)arg;
    static uint8_t buf[512];
    char line[64];
    size_t line_pos = 0;
    size_t magic_pos = 0;

    for (;;) {
        const int n = uart_read_bytes(UART_NUM_0, buf, sizeof(buf), pdMS_TO_TICKS(10));
        if (n <= 0) {
            continue;
        }
        if (s_echo_mode) {
            uart_write_bytes(UART_NUM_0, (const char *)buf, (size_t)n);
            for (int i = 0; i < n; i++) {
                const uint8_t ch = buf[i];
                if (ch == (uint8_t)ECHO_EXIT_MAGIC[magic_pos]) {
                    magic_pos++;
                    if (magic_pos == ECHO_EXIT_LEN) {
                        magic_pos = 0;
                        s_echo_mode = false;
                        uart_puts("\r\nECHO_EXIT\r\n");
                        break;
                    }
                } else {
                    magic_pos = (ch == (uint8_t)ECHO_EXIT_MAGIC[0]) ? 1U : 0U;
                }
            }
            continue;
        }

        for (int i = 0; i < n; i++) {
            const char ch = (char)buf[i];
            if (ch == '\r' || ch == '\n') {
                if (line_pos > 0) {
                    line[line_pos] = '\0';
                    line_pos = 0;
                    handle_line(line);
                }
            } else if (line_pos < sizeof(line) - 1U) {
                line[line_pos++] = ch;
            }
        }
    }
}

static esp_err_t init_espnow_jammer(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(JAM_CHANNEL, WIFI_SECOND_CHAN_NONE));
    (void)esp_wifi_set_max_tx_power(84);

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(espnow_send_cb));

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, s_bcast_mac, 6);
    peer.channel = JAM_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    return ESP_OK;
}

void app_main(void)
{
    /* Silence ESP_LOG so ECHO ON binary stream is completely clean */
    esp_log_level_set("*", ESP_LOG_NONE);

    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 4096, 4096, 0, NULL, 0));
    uart_puts("\r\n[JAM] ESP-NOW Channel 6 Jammer booting...\r\n");

    ESP_ERROR_CHECK(init_espnow_jammer());

    xTaskCreatePinnedToCore(uart_task, "jam_uart", 4096, NULL, 6, NULL, 0);
    xTaskCreatePinnedToCore(stats_task, "jam_stat", 3072, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(flood_task, "jam_tx", 4096, NULL, 5, NULL, 1);

    uart_puts("[JAM] Ready! Auto-starting len=1470 flood in 2s...\r\n");
    vTaskDelay(pdMS_TO_TICKS(2000));
    s_jam_on = true;
    uart_puts("[JAM] AUTO-STARTED len=1470\r\n");
}
