#pragma once
#include "adc_cali.h"
typedef struct { int unit_id; int chan; int atten; int bitwidth; } adc_cali_curve_fitting_config_t;
esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t *c, adc_cali_handle_t *h);
