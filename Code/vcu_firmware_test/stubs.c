#include <string.h>
#include "driver/gpio.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "pwm_out.h"
#include "tof_sensor.h"
#include "bq34z100.h"
int64_t g_now_us;
esp_err_t gpio_config(const gpio_config_t *c) { (void)c; return 0; }
int g_gpio_level[64];
esp_err_t gpio_set_level(int p, uint32_t l) { g_gpio_level[p] = (int)l; return 0; }
esp_err_t gpio_set_direction(int p, gpio_mode_t m) { (void)p; (void)m; return 0; }
esp_err_t gpio_install_isr_service(int f) { (void)f; return 0; }
esp_err_t gpio_isr_handler_add(int p, void (*fn)(void *), void *a) { (void)p; (void)fn; (void)a; return 0; }
esp_err_t adc_oneshot_new_unit(const adc_oneshot_unit_init_cfg_t *c, adc_oneshot_unit_handle_t *h) { (void)c; (void)h; return 1; }
esp_err_t adc_oneshot_io_to_channel(int io, adc_unit_t *u, adc_channel_t *c) { (void)io; (void)u; (void)c; return 1; }
esp_err_t adc_oneshot_config_channel(adc_oneshot_unit_handle_t h, adc_channel_t c, const adc_oneshot_chan_cfg_t *cfg) { (void)h; (void)c; (void)cfg; return 1; }
esp_err_t adc_oneshot_read(adc_oneshot_unit_handle_t h, adc_channel_t c, int *raw) { (void)h; (void)c; (void)raw; return 1; }
esp_err_t adc_cali_raw_to_voltage(adc_cali_handle_t h, int raw, int *mv) { (void)h; (void)raw; (void)mv; return 1; }
esp_err_t adc_cali_create_scheme_curve_fitting(const adc_cali_curve_fitting_config_t *c, adc_cali_handle_t *h) { (void)c; (void)h; return 1; }
void vTaskDelay(TickType_t t) { (void)t; }
BaseType_t xTaskCreate(void (*fn)(void*), const char *n, uint32_t s, void *a, int p, void *h) { (void)fn; (void)n; (void)s; (void)a; (void)p; (void)h; return 1; }
int g_sound_log[64]; int g_sound_n;
QueueHandle_t xQueueCreate(int l, int s) { (void)l; (void)s; return (void *)1; }
BaseType_t xQueueReceive(QueueHandle_t q, void *i, TickType_t t) { (void)q; (void)i; (void)t; return 0; }
BaseType_t xQueueSend(QueueHandle_t q, const void *i, TickType_t t) { (void)q; (void)t; if (g_sound_n < 64) g_sound_log[g_sound_n++] = *(const int *)i; return 1; }
BaseType_t xQueueReset(QueueHandle_t q) { (void)q; return 1; }
/* pwm recorder */
uint16_t g_pulse[PWM_OUT_COUNT]; uint16_t g_duty[PWM_OUT_COUNT];
void pwm_init_all(void) {}
void pwm_set_pulse_us(pwm_out_t o, uint16_t us) { g_pulse[o] = us; }
void pwm_set_duty_thousandths(pwm_out_t o, uint16_t d) { g_duty[o] = d; }
void pwm_set_frequency(pwm_out_t o, uint32_t f) { (void)o; (void)f; }
void pwm_stop(pwm_out_t o) { (void)o; }
/* controllable ToF and gauge */
tof_reading_t g_tof; tof_status_t g_tof_ret = TOF_OK;
tof_status_t tof_init(const tof_config_t *c) { (void)c; return TOF_OK; }
tof_status_t tof_read(tof_reading_t *o) { *o = g_tof; return g_tof_ret; }
bq34z100_data_t g_gauge; int64_t g_gauge_age = 0; bool g_gauge_ok = true;
bool bq34z100_init(int a, int b) { (void)a; (void)b; return true; }
bool bq34z100_get(bq34z100_data_t *o, int64_t *age) { *o = g_gauge; if (age) *age = g_gauge_age; return g_gauge_ok; }
