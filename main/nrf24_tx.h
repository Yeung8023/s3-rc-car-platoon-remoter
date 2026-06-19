#pragma once
/**
 * @file nrf24_tx.h
 * @brief NRF24L01+ transmit-only driver — IDF v6.
 *
 * Uses Enhanced ShockBurst with auto-ack (EN_AA=1) so that it is
 * compatible with the receiver, which also uses EN_AA=1.
 * If the car does not ACK (e.g. not powered on yet), MAX_RT fires
 * after one retry and we move on — no blocking.
 */
#include "esp_err.h"
#include <stdint.h>

typedef struct {
    int mosi, miso, sck, csn, ce;
    int spi_host;
    uint8_t channel;
    uint8_t payload_len;
} nrf24_tx_config_t;

esp_err_t nrf24_tx_init(const nrf24_tx_config_t *cfg);

/**
 * @brief Transmit one fixed-length payload.
 * Blocks until TX_DS or MAX_RT (≤ ~2 ms).
 */
esp_err_t nrf24_tx_send(const uint8_t *data, uint8_t len);
