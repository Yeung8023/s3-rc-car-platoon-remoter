/**
 * @file nrf24_tx.c
 * @brief NRF24L01+ transmit-only driver — IDF v6, SPI polling.
 *
 * Enhanced ShockBurst TX with auto-ack.  TX_ADDR = RX_ADDR_P0 =
 * 0xE7E7E7E7E7 (power-on reset default) which matches the car receiver.
 *
 * Transmission timing at 1 Mbps, 12-byte payload:
 *   ~320 µs on-air + 1 retry budget → ≤ 1.5 ms per send.
 *   Leaves >18 ms margin at 50 Hz.
 */
#include "nrf24_tx.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

static const char *TAG = "nrf_tx";

/* NRF commands */
#define NRF_CMD_W_REG        0x20u
#define NRF_CMD_R_REG        0x00u
#define NRF_CMD_W_TX_PAYLOAD 0xA0u
#define NRF_CMD_FLUSH_TX     0xE1u
#define NRF_CMD_NOP          0xFFu

/* Registers */
#define REG_CONFIG     0x00u
#define REG_EN_AA      0x01u
#define REG_EN_RXADDR  0x02u
#define REG_SETUP_AW   0x03u
#define REG_SETUP_RETR 0x04u
#define REG_RF_CH      0x05u
#define REG_RF_SETUP   0x06u
#define REG_STATUS     0x07u
#define REG_TX_ADDR    0x10u
#define REG_RX_ADDR_P0 0x0Au
#define REG_RX_PW_P0   0x11u

/* CONFIG_TX: PWR_UP=1, EN_CRC=1, CRCO=1(2byte), PRIM_RX=0 */
#define CONFIG_TX 0x0Eu

/* Default pipe-0 address (NRF24 power-on reset value) */
static const uint8_t k_addr[5] = {0xE7,0xE7,0xE7,0xE7,0xE7};

static spi_device_handle_t s_spi;
static nrf24_tx_config_t   s_cfg;

static void csn_lo(void) { gpio_set_level(s_cfg.csn, 0); }
static void csn_hi(void) { gpio_set_level(s_cfg.csn, 1); }

static uint8_t spi_byte(uint8_t tx)
{
    uint8_t rx = 0;
    spi_transaction_t t = {.length=8, .tx_buffer=&tx, .rx_buffer=&rx};
    spi_device_polling_transmit(s_spi, &t);
    return rx;
}

static void wreg(uint8_t reg, uint8_t val)
{
    csn_lo(); spi_byte(NRF_CMD_W_REG|(reg&0x1Fu)); spi_byte(val); csn_hi();
}

static uint8_t rreg(uint8_t reg)
{
    uint8_t v;
    csn_lo(); spi_byte(NRF_CMD_R_REG|(reg&0x1Fu)); v=spi_byte(NRF_CMD_NOP); csn_hi();
    return v;
}

static void wreg_n(uint8_t reg, const uint8_t *buf, uint8_t n)
{
    csn_lo(); spi_byte(NRF_CMD_W_REG|(reg&0x1Fu));
    for (int i=0;i<n;i++) spi_byte(buf[i]);
    csn_hi();
}

esp_err_t nrf24_tx_init(const nrf24_tx_config_t *cfg)
{
    s_cfg = *cfg;
    spi_bus_config_t bus = {
        .mosi_io_num=cfg->mosi, .miso_io_num=cfg->miso,
        .sclk_io_num=cfg->sck, .quadwp_io_num=-1, .quadhd_io_num=-1,
    };
    if (spi_bus_initialize(cfg->spi_host, &bus, SPI_DMA_CH_AUTO) != ESP_OK &&
        spi_bus_initialize(cfg->spi_host, &bus, SPI_DMA_CH_AUTO) != ESP_ERR_INVALID_STATE) {
        /* bus may already be initialized — ignore ESP_ERR_INVALID_STATE */
    }
    spi_device_interface_config_t dev = {
        .clock_speed_hz = 4000000, .mode=0, .spics_io_num=-1, .queue_size=1
    };
    ESP_ERROR_CHECK(spi_bus_add_device(cfg->spi_host, &dev, &s_spi));

    gpio_set_direction(cfg->csn, GPIO_MODE_OUTPUT); csn_hi();
    gpio_set_direction(cfg->ce,  GPIO_MODE_OUTPUT); gpio_set_level(cfg->ce, 0);
    vTaskDelay(pdMS_TO_TICKS(5));

    wreg(REG_CONFIG,     CONFIG_TX);
    wreg(REG_EN_AA,      0x01u);          /* auto-ack on pipe 0 — matches car RX */
    wreg(REG_EN_RXADDR,  0x01u);
    wreg(REG_SETUP_AW,   0x03u);          /* 5-byte address width */
    wreg(REG_SETUP_RETR, 0x13u);          /* 1 retry, 500 µs ARD */
    wreg(REG_RF_CH,      cfg->channel);
    wreg(REG_RF_SETUP,   0x06u);          /* 1 Mbps, 0 dBm */
    wreg_n(REG_TX_ADDR,    k_addr, 5);
    wreg_n(REG_RX_ADDR_P0, k_addr, 5);   /* must match TX_ADDR for auto-ack */
    wreg(REG_RX_PW_P0,   cfg->payload_len);

    /* Enter Standby-I (CE=0, PWR_UP=1, PRIM_RX=0) */
    vTaskDelay(pdMS_TO_TICKS(2));

    ESP_LOGI(TAG, "NRF24 TX ready  ch=%d payload=%d CONFIG=0x%02X",
             cfg->channel, cfg->payload_len, rreg(REG_CONFIG));
    return ESP_OK;
}

esp_err_t nrf24_tx_send(const uint8_t *data, uint8_t len)
{
    /* Flush any leftover TX FIFO entries */
    csn_lo(); spi_byte(NRF_CMD_FLUSH_TX); csn_hi();
    /* Clear TX_DS and MAX_RT flags from previous send */
    wreg(REG_STATUS, 0x30u);

    /* Write payload */
    csn_lo(); spi_byte(NRF_CMD_W_TX_PAYLOAD);
    for (int i=0; i<len; i++) spi_byte(data[i]);
    csn_hi();

    /* Pulse CE ≥ 10 µs → triggers one-packet TX */
    gpio_set_level(s_cfg.ce, 1);
    esp_rom_delay_us(15);
    gpio_set_level(s_cfg.ce, 0);

    /* Poll STATUS: wait for TX_DS (0x20) or MAX_RT (0x10), 5 ms timeout */
    int64_t deadline = esp_timer_get_time() + 5000;
    uint8_t st;
    do { st = rreg(REG_STATUS); } while (!(st & 0x30u) && esp_timer_get_time() < deadline);

    wreg(REG_STATUS, 0x70u); /* clear RX_DR | TX_DS | MAX_RT */

    if (st & 0x10u) {
        /* MAX_RT: car not responding — flush FIFO so next send is clean */
        csn_lo(); spi_byte(NRF_CMD_FLUSH_TX); csn_hi();
        return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}
