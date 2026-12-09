# Source files of the "main" component. Add each .c file here as you create it.
# NOTE: main.c calls functions that will live in vcu_control.c, tof_sensor.c and pwm_out.c, so the project will
# NOT link until those files exist (headers alone are not enough).
idf_component_register(SRCS "main.c" "crsf.c"
                            # "vcu_control.c"
                            # "tof_sensor.c"
                            # "pwm_out.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_uart esp_driver_gpio esp_timer
                       # Add as the matching code is written (ESP-IDF v6 needs each driver listed by name):
                       #   esp_driver_ledc (PWM)   esp_driver_i2c (ToF)   esp_adc (motor temp)
                       #   esp_driver_pcnt or esp_driver_mcpwm (Hall speed / BMS PWM inputs)
                       )
