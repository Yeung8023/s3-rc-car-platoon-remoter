#pragma once
/**
 * @file adc_joy.h
 * @brief 2-axis ADC joystick reader for the remoter.
 *
 * Reads VX (steering) and VY (throttle) from two ADC channels.
 * Normalises to [-1.0, +1.0] with dead-zone applied.
 */
#include "esp_err.h"

typedef struct {
    float vx;  /* steering  [-1.0, +1.0], dead-zone applied */
    float vy;  /* throttle  [-1.0, +1.0], dead-zone applied */
} joy_data_t;

esp_err_t adc_joy_init(void);
void      adc_joy_read(joy_data_t *out);
