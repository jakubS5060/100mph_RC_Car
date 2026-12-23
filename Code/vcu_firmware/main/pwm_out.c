/*
 * pwm_out.c - implements pwm_out.h with the ESP32-S3 "LEDC" PWM peripheral.
 *
 * The S3 has 4 LEDC timers and 8 channels (low-speed mode only). A TIMER sets the frequency and the resolution;
 * a CHANNEL ties one timer to one output pin. Allocation used here:
 *   timer 0 (50 Hz, 14 bit): channel 0 = ESC, channel 1 = steering servo   (they must share the same frequency)
 *   timer 1 (FAN_PWM_FREQ_HZ, 10 bit): channel 2 = motor fan
 *   timer 2 (changes with each note, 10 bit): channel 3 = buzzer
 */
#include "pwm_out.h"

#include <stdint.h>

#include "driver/ledc.h"
#include "esp_log.h"

#include "vcu_config.h"

static const char *TAG = "pwm";

#define LEDC_MODE LEDC_LOW_SPEED_MODE

typedef struct {
    ledc_channel_t   channel;
    ledc_timer_t     timer;
    int              gpio;
    ledc_timer_bit_t bits;
    uint32_t         freq_hz;
    uint32_t         idle_duty;      /* duty to start with, in raw LEDC counts, filled in by pwm_init_all */
} pwm_cfg_t;

static pwm_cfg_t s_cfg[PWM_OUT_COUNT] = {
    [PWM_OUT_ESC]    = { LEDC_CHANNEL_0, LEDC_TIMER_0, PIN_ESC_PWM,   LEDC_TIMER_14_BIT, PWM_ESC_FREQ_HZ,   0 },
    [PWM_OUT_SERVO]  = { LEDC_CHANNEL_1, LEDC_TIMER_0, PIN_SERVO_PWM, LEDC_TIMER_14_BIT, PWM_SERVO_FREQ_HZ, 0 },
    [PWM_OUT_FAN]    = { LEDC_CHANNEL_2, LEDC_TIMER_1, PIN_FAN_PWM,   LEDC_TIMER_10_BIT, FAN_PWM_FREQ_HZ,   0 },
    [PWM_OUT_BUZZER] = { LEDC_CHANNEL_3, LEDC_TIMER_2, PIN_BUZZER,    LEDC_TIMER_10_BIT, 2000,              0 },
};

static bool s_ready;

/* Pulse width (us) -> LEDC counts: counts = pulse * frequency * 2^bits / 1e6 */
static uint32_t pulse_to_duty(const pwm_cfg_t *c, uint32_t pulse_us)
{
    uint64_t full = 1ULL << c->bits;
    uint64_t duty = (uint64_t)pulse_us * c->freq_hz * full / 1000000ULL;
    return (uint32_t)(duty > full ? full : duty);
}

static void apply_duty(const pwm_cfg_t *c, uint32_t duty)
{
    ledc_set_duty(LEDC_MODE, c->channel, duty);
    ledc_update_duty(LEDC_MODE, c->channel);
}

void pwm_init_all(void)
{
    /* the three timers */
    const ledc_timer_t timers[3] = { LEDC_TIMER_0, LEDC_TIMER_1, LEDC_TIMER_2 };
    const pwm_out_t    owner[3]  = { PWM_OUT_ESC, PWM_OUT_FAN, PWM_OUT_BUZZER };
    for (int i = 0; i < 3; i++) {
        const pwm_cfg_t *c = &s_cfg[owner[i]];
        ledc_timer_config_t t = {
            .speed_mode = LEDC_MODE,
            .duty_resolution = c->bits,
            .timer_num = timers[i],
            .freq_hz = c->freq_hz,
            .clk_cfg = LEDC_AUTO_CLK,
        };
        esp_err_t err = ledc_timer_config(&t);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "timer %d config failed (%s)", i, esp_err_to_name(err));
            return;
        }
    }

    /* starting values: ESC neutral, servo centered, fan and buzzer off */
    s_cfg[PWM_OUT_ESC].idle_duty   = pulse_to_duty(&s_cfg[PWM_OUT_ESC],   ESC_NEUTRAL_US);
    s_cfg[PWM_OUT_SERVO].idle_duty = pulse_to_duty(&s_cfg[PWM_OUT_SERVO], SERVO_CENTER_US);
    s_cfg[PWM_OUT_FAN].idle_duty = 0;
    s_cfg[PWM_OUT_BUZZER].idle_duty = 0;

    for (int i = 0; i < PWM_OUT_COUNT; i++) {
        const pwm_cfg_t *c = &s_cfg[i];
        ledc_channel_config_t ch = {
            .gpio_num = c->gpio,
            .speed_mode = LEDC_MODE,
            .channel = c->channel,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = c->timer,
            .duty = c->idle_duty,
            .hpoint = 0,
        };
        esp_err_t err = ledc_channel_config(&ch);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "channel %d (GPIO %d) config failed (%s)", i, c->gpio, esp_err_to_name(err));
            return;
        }
    }
    s_ready = true;
    ESP_LOGI(TAG, "PWM ready: ESC GPIO%d, servo GPIO%d, fan GPIO%d, buzzer GPIO%d",
             PIN_ESC_PWM, PIN_SERVO_PWM, PIN_FAN_PWM, PIN_BUZZER);
}

void pwm_set_pulse_us(pwm_out_t out, uint16_t pulse_us)
{
    if (!s_ready || out >= PWM_OUT_COUNT) {
        return;
    }
    if (pulse_us < 1000) pulse_us = 1000;          /* clamp so a bug can never ask for nonsense */
    if (pulse_us > 2000) pulse_us = 2000;
    apply_duty(&s_cfg[out], pulse_to_duty(&s_cfg[out], pulse_us));
}

void pwm_set_duty_thousandths(pwm_out_t out, uint16_t duty_permille)
{
    if (!s_ready || out >= PWM_OUT_COUNT) {
        return;
    }
    if (duty_permille > 1000) duty_permille = 1000;
    const pwm_cfg_t *c = &s_cfg[out];
    uint32_t duty = (uint32_t)(((uint64_t)duty_permille << c->bits) / 1000ULL);
    apply_duty(c, duty);
}

void pwm_set_frequency(pwm_out_t out, uint32_t frequency_hz)
{
    if (!s_ready || out >= PWM_OUT_COUNT || frequency_hz == 0) {
        return;
    }
    /* ESC and servo share timer 0, so their frequency is fixed: refuse to change it */
    if (out == PWM_OUT_ESC || out == PWM_OUT_SERVO) {
        return;
    }
    esp_err_t err = ledc_set_freq(LEDC_MODE, s_cfg[out].timer, frequency_hz);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "could not set %lu Hz on output %d (%s)", (unsigned long)frequency_hz, (int)out, esp_err_to_name(err));
        return;
    }
    s_cfg[out].freq_hz = frequency_hz;
}

void pwm_stop(pwm_out_t out)
{
    if (!s_ready || out >= PWM_OUT_COUNT) {
        return;
    }
    ledc_stop(LEDC_MODE, s_cfg[out].channel, 0);   /* pin idles low */
}
