/**
 * @file main.c
 * @brief RC car remoter — joystick → NRF24L01+ TX at 50 Hz.
 *
 * OLED display (10 Hz update, row layout):
 *   Row 0:  REMOTER  CH:76
 *   Row 1:  VX: +0.85
 *   Row 2:  VY: +0.42
 *   Row 3:  SEQ: 00001234
 *   Row 4:  TX:OK  (or TX:MISS)
 *   Row 5:  50Hz
 */
#include "app_config.h"
#include "nrf24_tx.h"
#include "adc_joy.h"
#include "ssd1306_drv.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "remoter";

/* rc_cmd_t — must match receiver definition */
typedef struct __attribute__((packed)) {
    float vx, vy;
    uint32_t seq;
} rc_cmd_t;  /* 12 bytes */

static i2c_master_bus_handle_t s_i2c;

static void init_i2c(void)
{
    i2c_master_bus_config_t bc = {
        .i2c_port      = I2C_MASTER_PORT,
        .sda_io_num    = I2C_SDA_GPIO,
        .scl_io_num    = I2C_SCL_GPIO,
        .clk_source    = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &s_i2c));
}

void app_main(void)
{
    ESP_LOGI(TAG, "RC Platoon Remoter booting...");

    /* ── Hardware init ─────────────────────────────────────────── */
    init_i2c();
    ESP_ERROR_CHECK(oled_init(s_i2c, OLED_I2C_ADDR));

    nrf24_tx_config_t nrf = {
        .mosi       = NRF_GPIO_MOSI, .miso = NRF_GPIO_MISO,
        .sck        = NRF_GPIO_SCK,  .csn  = NRF_GPIO_CSN,
        .ce         = NRF_GPIO_CE,
        .spi_host   = NRF_SPI_HOST,
        .channel    = NRF_RF_CHANNEL,
        .payload_len = NRF_PAYLOAD_BYTES,
    };
    ESP_ERROR_CHECK(nrf24_tx_init(&nrf));
    ESP_ERROR_CHECK(adc_joy_init());

    /* ── Splash screen ─────────────────────────────────────────── */
    oled_clear();
    oled_draw_str(0, 2, "  RC REMOTER");
    oled_draw_str(0, 4, "  NRF24 TX");
    oled_flush();
    vTaskDelay(pdMS_TO_TICKS(1000));

    /* ── 50 Hz transmit loop ────────────────────────────────────── */
    rc_cmd_t cmd = {0};
    uint32_t ok_count  = 0;
    uint32_t miss_count = 0;
    TickType_t wake   = xTaskGetTickCount();
    TickType_t oled_wake = wake;
    char buf[22];

    ESP_LOGI(TAG, "transmit loop started");

    while (1) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20)); /* 50 Hz */

        /* 1. Read joystick */
        joy_data_t joy;
        adc_joy_read(&joy);
        cmd.vx  = joy.vx;
        cmd.vy  = joy.vy;
        cmd.seq++;

        /* 2. Transmit */
        esp_err_t ret = nrf24_tx_send((const uint8_t*)&cmd, sizeof(cmd));
        if (ret == ESP_OK) { ok_count++; } else { miss_count++; }

        /* 3. Update OLED at 10 Hz */
        if ((xTaskGetTickCount() - oled_wake) >= pdMS_TO_TICKS(100)) {
            oled_wake = xTaskGetTickCount();
            oled_clear();

            snprintf(buf, sizeof(buf), "REMOTER  CH:%d", NRF_RF_CHANNEL);
            oled_draw_str(0, 0, buf);

            snprintf(buf, sizeof(buf), "VX: %+.2f", (double)cmd.vx);
            oled_draw_str(0, 1, buf);

            snprintf(buf, sizeof(buf), "VY: %+.2f", (double)cmd.vy);
            oled_draw_str(0, 2, buf);

            snprintf(buf, sizeof(buf), "SEQ:%-8lu", (unsigned long)cmd.seq);
            oled_draw_str(0, 3, buf);

            snprintf(buf, sizeof(buf), "OK:%-5lu MISS:%-4lu", (unsigned long)ok_count, (unsigned long)miss_count);
            oled_draw_str(0, 4, buf);

            oled_draw_str(0, 5, "50Hz NRF24 TX");
            oled_flush();
        }
    }
}
