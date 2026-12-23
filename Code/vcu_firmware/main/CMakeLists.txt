# Source files of the "main" component, and the ESP-IDF components they use.
# ESP-IDF v6 needs every driver listed by name (the old catch-all "driver" component is gone).
idf_component_register(SRCS "main.c" "crsf.c" "vcu_control.c" "pwm_out.c" "tof_sensor.c" "bq34z100.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_uart esp_driver_gpio esp_driver_ledc esp_driver_i2c
                                     esp_adc esp_timer esp_rom)
