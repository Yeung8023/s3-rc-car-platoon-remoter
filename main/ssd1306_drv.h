#pragma once
#include "driver/i2c_master.h"
#include "esp_err.h"
#include <stdint.h>

#define OLED_WIDTH  128
#define OLED_PAGES  8

esp_err_t oled_init(i2c_master_bus_handle_t bus, uint8_t addr);
void oled_clear(void);
void oled_flush(void);
void oled_draw_str(uint8_t col, uint8_t row, const char *s);
