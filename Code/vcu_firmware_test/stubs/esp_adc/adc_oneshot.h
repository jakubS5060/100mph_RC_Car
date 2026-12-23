#pragma once
#include "../driver/gpio.h"
typedef int adc_channel_t; typedef int adc_unit_t; typedef void *adc_oneshot_unit_handle_t;
enum { ADC_UNIT_1 = 0, ADC_ATTEN_DB_12 = 3, ADC_BITWIDTH_DEFAULT = 0, ADC_ULP_MODE_DISABLE = 0 };
typedef struct { int unit_id; int ulp_mode; } adc_oneshot_unit_init_cfg_t;
typedef struct { int atten; int bitwidth; } adc_oneshot_chan_cfg_t;
esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *c, adc_oneshot_unit_handle_t *h);
esp_err_t adc_oneshot_io_to_channel(int io, adc_unit_t *u, adc_channel_t *c);
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t h, adc_channel_t c, const adc_oneshot_chan_cfg_t *cfg);
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t h, adc_channel_t c, int *raw);
