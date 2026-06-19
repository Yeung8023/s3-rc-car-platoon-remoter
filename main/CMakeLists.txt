idf_component_register(
    SRCS "main.c" "nrf24_tx.c" "adc_joy.c" "ssd1306_drv.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_driver_spi
        esp_driver_i2c
        esp_driver_gpio
        esp_adc
        esp_timer
        esp_common
        freertos
        log
)
