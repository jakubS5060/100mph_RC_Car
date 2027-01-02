# Tells ESP-IDF which source files make up the "main" component.
idf_component_register(SRCS "crsf.c" "main.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES esp_driver_uart esp_driver_gpio esp_timer)
