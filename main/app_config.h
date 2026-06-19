#pragma once
/* ─── NRF24L01+ (SPI2) ────────────────────────────────────────── */
#define NRF_SPI_HOST      1     /* SPI2_HOST = 1 */
#define NRF_GPIO_MOSI     13
#define NRF_GPIO_MISO     14
#define NRF_GPIO_SCK      12
#define NRF_GPIO_CSN      11
#define NRF_GPIO_CE       10
#define NRF_RF_CHANNEL    76
#define NRF_PAYLOAD_BYTES 12   /* sizeof(rc_cmd_t) */

/* ─── Joystick ADC ────────────────────────────────────────────── */
#define JS_VX_ADC_UNIT    ADC_UNIT_1
#define JS_VY_ADC_UNIT    ADC_UNIT_1
#define JS_VX_ADC_CHAN    ADC_CHANNEL_2   /* GPIO3 – steering  */
#define JS_VY_ADC_CHAN    ADC_CHANNEL_3   /* GPIO4 – throttle  */
#define JS_ADC_ATTEN      ADC_ATTEN_DB_12
#define JS_ADC_BITWIDTH   ADC_BITWIDTH_12
#define JS_DEADZONE       0.08f

/* ─── OLED SSD1306 (I2C) ──────────────────────────────────────── */
#define I2C_MASTER_PORT   0
#define I2C_SDA_GPIO      39
#define I2C_SCL_GPIO      40
#define I2C_SPEED_HZ      400000
#define OLED_I2C_ADDR     0x3C
