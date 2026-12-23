/*
 * vcu_control.c - implements vcu_control.h: sensors, faults, state machine, outputs, fan, sound, watchdog.
 *
 * READING ORDER (top to bottom, the same order the main loop in main.c uses them):
 *   1. wheel speed (Hall sensor)          5. sound
 *   2. thermistors (ADC)                  6. driving: stick mapping, ESC and servo
 *   3. sensor functions get_*()           7. motor fan
 *   4. vcu_read_all_sensors()             8. faults, warnings, state machine, outputs, watchdog, init
 */
#include "vcu_control.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "bq34z100.h"
#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *TAG = "vcu";

#define US(ms) ((int64_t)(ms) * 1000)

/* ===================================================================================================
 * 1. WHEEL SPEED: Hall sensor pulses
 * ---------------------------------------------------------------------------------------------------
 * Every time a magnet passes the sensor its (open-drain) output falls, which triggers an interrupt. The
 * interrupt only records the time between this pulse and the previous one. get_speed() turns that interval into
 * a speed: one wheel turn takes (interval * pulses per turn), and speed = wheel circumference / turn time.
 * ================================================================================================= */
static portMUX_TYPE s_hall_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t  s_hall_last_us;          /* time of the newest pulse (0 = none yet) */
static uint32_t s_hall_interval_us;      /* time between the last two pulses */
static bool     s_hall_ready;

static void IRAM_ATTR hall_isr(void *arg)
{
    (void)arg;
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL_ISR(&s_hall_lock);
    if (s_hall_last_us != 0) {
        int64_t dt = now - s_hall_last_us;
        if (dt < HALL_MIN_PULSE_INTERVAL_US) {            /* too close to the last pulse: noise, ignore */
            portEXIT_CRITICAL_ISR(&s_hall_lock);
            return;
        }
        s_hall_interval_us = (dt > 0xFFFFFFFFLL) ? 0xFFFFFFFFu : (uint32_t)dt;
    }
    s_hall_last_us = now;
    portEXIT_CRITICAL_ISR(&s_hall_lock);
}

static void hall_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_HALL_SPEED,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,                 /* the sensor output is open-drain: it needs a pull-up */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&io);
    esp_err_t e = gpio_install_isr_service(0);
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {      /* INVALID_STATE = service already installed, fine */
        ESP_LOGE(TAG, "gpio isr service failed (%s)", esp_err_to_name(e));
        return;
    }
    s_hall_ready = (gpio_isr_handler_add(PIN_HALL_SPEED, hall_isr, NULL) == ESP_OK);
}

bool get_speed(uint16_t *speed_cm_s)
{
    if (!s_hall_ready) {
        *speed_cm_s = 0;
        return false;
    }
    int64_t last;
    uint32_t interval;
    portENTER_CRITICAL(&s_hall_lock);
    last = s_hall_last_us;
    interval = s_hall_interval_us;
    portEXIT_CRITICAL(&s_hall_lock);

    int64_t now = esp_timer_get_time();
    if (last == 0 || interval == 0 || (now - last) > US(HALL_TIMEOUT_MS)) {
        *speed_cm_s = 0;                                  /* no recent pulse: stopped */
        return true;
    }
    /* cm/s = circumference(mm) * 1e5 / (interval(us) * pulses_per_turn) */
    uint64_t v = (uint64_t)WHEEL_CIRCUMFERENCE_MM * 100000ULL / ((uint64_t)interval * HALL_PULSES_PER_WHEEL_REV);
    *speed_cm_s = (uint16_t)(v > 0xFFFF ? 0xFFFF : v);
    return true;
}

/* ===================================================================================================
 * 2. THERMISTORS read by the ESP32 ADC (motor, and the second battery sensor)
 * ---------------------------------------------------------------------------------------------------
 * Divider: NTC_SUPPLY_MV -- NTC_SERIES_OHM -- (ADC pin) -- NTC -- GND.
 * Resistance of the NTC from the voltage:   R = R_series * V / (V_supply - V)
 * Temperature from the "beta" model:         1/T = 1/T25 + ln(R / R25) / B        (T in kelvin)
 * ================================================================================================= */
typedef struct {
    int                 gpio;
    adc_channel_t       channel;
    adc_cali_handle_t   cali;        /* factory-calibration conversion; NULL = use a rough linear fallback */
    bool                configured;
    bool                valid;
    int16_t             temp_dc;
    int64_t             last_sample_us;
} ntc_t;

static adc_oneshot_unit_handle_t s_adc;
static ntc_t s_ntc_motor = { .gpio = PIN_MOTOR_TEMP_ADC };
static ntc_t s_ntc_batt2 = { .gpio = PIN_BATT_TEMP2_ADC };

static void ntc_setup(ntc_t *n)
{
    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(n->gpio, &unit, &n->channel) != ESP_OK || unit != ADC_UNIT_1) {
        ESP_LOGE(TAG, "GPIO %d is not an ADC1 pin: thermistor disabled", n->gpio);
        return;
    }
    adc_oneshot_chan_cfg_t cc = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
    if (adc_oneshot_config_channel(s_adc, n->channel, &cc) != ESP_OK) {
        return;
    }
    adc_cali_curve_fitting_config_t cal = {
        .unit_id = ADC_UNIT_1, .chan = n->channel, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cal, &n->cali) != ESP_OK) {
        n->cali = NULL;
        ESP_LOGW(TAG, "ADC calibration not available on GPIO %d: readings will be less accurate", n->gpio);
    }
    n->configured = true;
}

static void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t u = { .unit_id = ADC_UNIT_1, .ulp_mode = ADC_ULP_MODE_DISABLE };
    if (adc_oneshot_new_unit(&u, &s_adc) != ESP_OK) {
        ESP_LOGE(TAG, "ADC unit init failed: thermistors disabled");
        return;
    }
    ntc_setup(&s_ntc_motor);
    ntc_setup(&s_ntc_batt2);
}

/* Average 16 samples to reduce noise. Returns the pin voltage in mV, or -1 on error. */
static int ntc_read_mv(const ntc_t *n)
{
    int sum = 0, count = 0;
    for (int i = 0; i < 16; i++) {
        int raw;
        if (adc_oneshot_read(s_adc, n->channel, &raw) != ESP_OK) {
            continue;
        }
        int mv;
        if (n->cali && adc_cali_raw_to_voltage(n->cali, raw, &mv) == ESP_OK) {
            sum += mv;
        } else {
            sum += raw * 3100 / 4095;                     /* rough fallback for 12 dB attenuation */
        }
        count++;
    }
    return count ? sum / count : -1;
}

/* Reads the thermistor if it is time, caches the result. Updates n->valid / n->temp_dc. */
static void ntc_update(ntc_t *n)
{
    int64_t now = esp_timer_get_time();
    if (!n->configured || !s_adc || (now - n->last_sample_us) < US(NTC_SAMPLE_PERIOD_MS)) {
        return;
    }
    n->last_sample_us = now;
    int mv = ntc_read_mv(n);
    /* a pin voltage near 0 or near the supply means a shorted or unplugged thermistor */
    if (mv < 60 || mv > NTC_SUPPLY_MV - 60) {
        n->valid = false;
        return;
    }
    float r = (float)NTC_SERIES_OHM * (float)mv / (float)(NTC_SUPPLY_MV - mv);
    float t_k = 1.0f / (1.0f / 298.15f + logf(r / (float)NTC_R25_OHM) / (float)NTC_BETA_K);
    int dc = (int)lroundf((t_k - 273.15f) * 10.0f);
    if (dc < -400 || dc > 2000) {                         /* outside -40 C .. +200 C: not believable */
        n->valid = false;
        return;
    }
    n->temp_dc = (int16_t)dc;
    n->valid = true;
}

/* ===================================================================================================
 * 3. SENSOR FUNCTIONS
 * ================================================================================================= */
bool get_distance(uint16_t *distance_mm)
{
    tof_reading_t r;
    tof_status_t st = tof_read(&r);
    if (st != TOF_OK || r.distance_mm == 0xFFFF || (esp_timer_get_time() - r.timestamp_us) > US(TOF_MAX_AGE_MS)) {
        *distance_mm = 0;
        return false;
    }
    *distance_mm = r.distance_mm;
    return true;
}

bool get_motor_temp(int16_t *temp_dc)
{
    ntc_update(&s_ntc_motor);
    *temp_dc = s_ntc_motor.valid ? s_ntc_motor.temp_dc : 0;
    return s_ntc_motor.valid;
}

/* Battery temperatures: [0] = the gauge's thermistor, [1] = the second thermistor on the ESP32 ADC.
 * If only one of them works, both entries hold that reading so "the hottest one" is still right. */
bool get_battery_temps(int16_t temps_dc[2])
{
    bq34z100_data_t d;
    int64_t age;
    bool gauge_ok = bq34z100_get(&d, &age) && age < US(BMS_STALE_MS) && d.temp_valid;
    ntc_update(&s_ntc_batt2);
    bool adc_ok = s_ntc_batt2.valid;
    if (gauge_ok && adc_ok) {
        temps_dc[0] = d.temp_dc;
        temps_dc[1] = s_ntc_batt2.temp_dc;
    } else if (gauge_ok) {
        temps_dc[0] = temps_dc[1] = d.temp_dc;
    } else if (adc_ok) {
        temps_dc[0] = temps_dc[1] = s_ntc_batt2.temp_dc;
    } else {
        temps_dc[0] = temps_dc[1] = 0;
        return false;
    }
    return true;
}

bool get_battery_current(int32_t *current_ma)
{
    bq34z100_data_t d;
    int64_t age;
    if (!bq34z100_get(&d, &age) || age > US(BMS_STALE_MS)) {
        *current_ma = 0;
        return false;
    }
    *current_ma = d.current_ma;
    return true;
}

bool get_battery_voltage(uint16_t *voltage_mv)
{
    bq34z100_data_t d;
    int64_t age;
    if (!bq34z100_get(&d, &age) || age > US(BMS_STALE_MS)) {
        *voltage_mv = 0;
        return false;
    }
    *voltage_mv = d.voltage_mv;
    return true;
}

/* ===================================================================================================
 * 4. READ EVERYTHING
 * ================================================================================================= */
void vcu_read_all_sensors(vcu_sensor_data_t *out)
{
    uint16_t valid = 0;
    if (get_speed(&out->speed_cm_s))              valid |= SENSOR_VALID_SPEED;
    if (get_distance(&out->distance_mm))          valid |= SENSOR_VALID_DISTANCE;
    if (get_motor_temp(&out->motor_temp_dc))      valid |= SENSOR_VALID_MOTOR_TEMP;
    if (get_battery_temps(out->battery_temp_dc))  valid |= SENSOR_VALID_BATT_TEMP;
    if (get_battery_current(&out->battery_current_ma)) valid |= SENSOR_VALID_BATT_CURRENT;
    if (get_battery_voltage(&out->battery_voltage_mv)) valid |= SENSOR_VALID_BATT_VOLTAGE;
    out->valid = valid;
    out->timestamp_us = esp_timer_get_time();
}

/* ===================================================================================================
 * 5. SOUND (piezo buzzer)
 * ---------------------------------------------------------------------------------------------------
 * sound_play() only drops the sound number into a queue and returns at once. A small background task takes
 * sounds from the queue and plays each step (a tone of some frequency for some milliseconds).
 * ================================================================================================= */
static const tone_step_t SND_STARTUP[]  = { {1200, 80}, {0, 40}, {1800, 80}, {0, 40}, {2400, 140} };
static const tone_step_t SND_LINK_OK[]  = { {1800, 60}, {0, 30}, {2400, 100} };
static const tone_step_t SND_LINK_LOST[] = { {2400, 100}, {0, 50}, {1200, 220} };
static const tone_step_t SND_ARMED[]    = { {2000, 100}, {0, 60}, {2000, 100} };
static const tone_step_t SND_DISARMED[] = { {1500, 160} };
static const tone_step_t SND_WARNING[]  = { {2600, 120}, {0, 90}, {2600, 120} };
static const tone_step_t SND_FAULT[]    = { {3000, 300}, {0, 100}, {3000, 300}, {0, 100}, {3000, 300} };

#define PATTERN(a) { (a), (uint8_t)(sizeof(a) / sizeof((a)[0])) }
const sound_pattern_t sound_patterns[SOUND_COUNT] = {
    [SOUND_STARTUP]       = PATTERN(SND_STARTUP),
    [SOUND_LINK_ACQUIRED] = PATTERN(SND_LINK_OK),
    [SOUND_LINK_LOST]     = PATTERN(SND_LINK_LOST),
    [SOUND_ARMED]         = PATTERN(SND_ARMED),
    [SOUND_DISARMED]      = PATTERN(SND_DISARMED),
    [SOUND_WARNING]       = PATTERN(SND_WARNING),
    [SOUND_FAULT]         = PATTERN(SND_FAULT),
};

static QueueHandle_t s_sound_queue;

static void sound_task(void *arg)
{
    (void)arg;
    sound_id_t id;
    while (1) {
        if (xQueueReceive(s_sound_queue, &id, portMAX_DELAY) != pdTRUE || id >= SOUND_COUNT) {
            continue;
        }
        const sound_pattern_t *p = &sound_patterns[id];
        for (uint8_t i = 0; i < p->count; i++) {
            const tone_step_t *s = &p->steps[i];
            if (s->freq_hz == 0) {
                pwm_set_duty_thousandths(PWM_OUT_BUZZER, 0);
            } else {
                pwm_set_frequency(PWM_OUT_BUZZER, s->freq_hz);
                pwm_set_duty_thousandths(PWM_OUT_BUZZER, 500);      /* 50 % duty = loudest square wave */
            }
            TickType_t ticks = pdMS_TO_TICKS(s->duration_ms);
            vTaskDelay(ticks ? ticks : 1);
        }
        pwm_set_duty_thousandths(PWM_OUT_BUZZER, 0);
    }
}

void sound_play(sound_id_t id)
{
    if (!s_sound_queue || id >= SOUND_COUNT) {
        return;
    }
    if (id == SOUND_FAULT) {
        xQueueReset(s_sound_queue);                          /* a fault jumps the queue */
    }
    xQueueSend(s_sound_queue, &id, 0);                       /* never waits; a full queue just drops the sound */
}

/* ===================================================================================================
 * 6. DRIVING: stick mapping, ESC and servo
 * ================================================================================================= */
static uint16_t s_last_esc_us = ESC_NEUTRAL_US;
static uint16_t s_last_servo_us = SERVO_CENTER_US;

static int clampi(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* Stick (1000..2000) -> servo pulse. Deadband around center; the two sides are scaled separately so the
 * servo limits do not have to be symmetric. */
static uint16_t map_steering(uint16_t in_us)
{
    int d = clampi(in_us, RC_US_MIN, RC_US_MAX) - RC_US_MID;
    if (abs(d) <= RC_DEADBAND_US) {
        return SERVO_CENTER_US;
    }
    int span_in = (RC_US_MAX - RC_US_MID) - RC_DEADBAND_US;           /* usable stick travel after the deadband */
    if (d > 0) {
        return (uint16_t)(SERVO_CENTER_US + (d - RC_DEADBAND_US) * (SERVO_MAX_US - SERVO_CENTER_US) / span_in);
    }
    return (uint16_t)(SERVO_CENTER_US - (-d - RC_DEADBAND_US) * (SERVO_CENTER_US - SERVO_MIN_US) / span_in);
}

/* Stick (1000..2000) -> ESC pulse. Center = neutral. Both directions are scaled by THROTTLE_LIMIT_PERCENT. */
static uint16_t map_throttle(uint16_t in_us)
{
    int d = clampi(in_us, RC_US_MIN, RC_US_MAX) - RC_US_MID;
    if (abs(d) <= RC_DEADBAND_US) {
        return ESC_NEUTRAL_US;
    }
    int span_in = (RC_US_MAX - RC_US_MID) - RC_DEADBAND_US;
    if (d > 0) {
        int fwd_span = (ESC_MAX_US - ESC_NEUTRAL_US) * THROTTLE_LIMIT_PERCENT / 100;
        return (uint16_t)(ESC_NEUTRAL_US + (d - RC_DEADBAND_US) * fwd_span / span_in);
    }
#if ESC_REVERSE_ENABLED
    int rev_span = (ESC_NEUTRAL_US - ESC_MIN_US) * THROTTLE_LIMIT_PERCENT / 100;
    return (uint16_t)(ESC_NEUTRAL_US - (-d - RC_DEADBAND_US) * rev_span / span_in);
#else
    return ESC_BRAKE_US;                                              /* below center = brake, never reverse */
#endif
}

/* Sends the two commands and remembers them (vcu_apply_outputs reports them in the status struct). */
static void drive_outputs(uint16_t esc_us, uint16_t servo_us)
{
    s_last_esc_us = esc_us;
    s_last_servo_us = servo_us;
    pwm_set_pulse_us(PWM_OUT_ESC, esc_us);
    pwm_set_pulse_us(PWM_OUT_SERVO, servo_us);
}

void controller_to_motors(uint16_t steering_us, uint16_t throttle_us)
{
    drive_outputs(map_throttle(throttle_us), map_steering(steering_us));
}

/* ===================================================================================================
 * 7. MOTOR FAN: one target temperature with feedback
 * ---------------------------------------------------------------------------------------------------
 * Every FAN_UPDATE_PERIOD_MS: duty = previous duty + (how far above the target) + (how fast it is rising).
 * Above target the fan speeds up each step; below target it slows down each step. A missing temperature reading
 * puts the fan at full speed (fail safe). The throttle argument is no longer used (kept so main.c did not change).
 * ================================================================================================= */
void adjust_motor_fan(fan_state_t *fan, const vcu_sensor_data_t *sensors, uint16_t throttle_us)
{
    (void)throttle_us;
    static int64_t last_us = 0;
    static bool have_prev = false;
    int64_t now = esp_timer_get_time();

    if (!(sensors->valid & SENSOR_VALID_MOTOR_TEMP)) {
        fan->duty_permille = FAN_MAX_DUTY_PERMILLE;
        have_prev = false;
    } else if ((now - last_us) >= US(FAN_UPDATE_PERIOD_MS)) {
        last_us = now;
        int error = sensors->motor_temp_dc - FAN_TARGET_TEMP_DC;                          /* 0.1 C, positive = too hot */
        int rise = have_prev ? (sensors->motor_temp_dc - fan->last_temp_dc) : 0;          /* 0.1 C since last update */
        int duty = (int)fan->duty_permille + (error * FAN_GAIN_I_X10) / 10 + (rise * FAN_GAIN_D) / 10;
        fan->duty_permille = (uint16_t)clampi(duty, FAN_MIN_DUTY_PERMILLE, FAN_MAX_DUTY_PERMILLE);
        fan->last_temp_dc = sensors->motor_temp_dc;
        have_prev = true;
    }
    pwm_set_duty_thousandths(PWM_OUT_FAN, fan->duty_permille);
}

/* ===================================================================================================
 * 8a. FAULTS AND WARNINGS (decide only; nothing here moves the car)
 * ================================================================================================= */
/* Distance the car needs to stop from this speed: reaction distance + braking distance + margin. In mm. */
static uint32_t braking_distance_mm(uint16_t speed_cm_s)
{
    uint64_t v = (uint64_t)speed_cm_s * 10;                                  /* mm/s */
    uint64_t d = v * COLLISION_LATENCY_MS / 1000ULL
               + (v * v) / (2ULL * COLLISION_DECEL_MM_S2)
               + COLLISION_MARGIN_MM;
    return (uint32_t)(d > 0xFFFF ? 0xFFFF : d);
}

enum { F_BATT_TEMP, F_BATT_CURRENT, F_OVERVOLT, F_UNDERVOLT, F_MOTOR_TEMP, F_DISTANCE, F_SENSOR, F_COUNT };

/* True only after "condition" has been continuously true for 'ms'. One timer per fault. */
static bool persists(int idx, bool condition, uint32_t ms, int64_t now)
{
    static int64_t since[F_COUNT];
    if (!condition) {
        since[idx] = 0;
        return false;
    }
    if (since[idx] == 0) {
        since[idx] = now;
    }
    return (now - since[idx]) >= US(ms);
}

vcu_fault_flags_t check_faults(const vcu_sensor_data_t *s)
{
    int64_t now = esp_timer_get_time();
    vcu_fault_flags_t f = 0;

    if (s->valid & SENSOR_VALID_BATT_TEMP) {
        int hot = s->battery_temp_dc[0] > s->battery_temp_dc[1] ? s->battery_temp_dc[0] : s->battery_temp_dc[1];
        if (persists(F_BATT_TEMP, hot >= MAX_BATTERY_TEMP_DC, FAULT_DEBOUNCE_MS, now)) f |= FAULT_BATTERY_TEMP;
    } else {
        persists(F_BATT_TEMP, false, 0, now);
    }
    if (s->valid & SENSOR_VALID_BATT_CURRENT) {
        if (persists(F_BATT_CURRENT, s->battery_current_ma >= MAX_BATTERY_CURRENT_MA, FAULT_DEBOUNCE_MS, now)) f |= FAULT_BATTERY_CURRENT;
    } else {
        persists(F_BATT_CURRENT, false, 0, now);
    }
    if (s->valid & SENSOR_VALID_BATT_VOLTAGE) {
        if (persists(F_OVERVOLT, s->battery_voltage_mv >= MAX_BATTERY_VOLTS_MV, FAULT_DEBOUNCE_MS, now)) f |= FAULT_BATTERY_OVERVOLT;
        if (persists(F_UNDERVOLT, s->battery_voltage_mv <= MIN_BATTERY_VOLTS_MV, FAULT_DEBOUNCE_UNDERVOLT_MS, now)) f |= FAULT_BATTERY_UNDERVOLT;
    } else {
        persists(F_OVERVOLT, false, 0, now);
        persists(F_UNDERVOLT, false, 0, now);
    }
    if (s->valid & SENSOR_VALID_MOTOR_TEMP) {
        if (persists(F_MOTOR_TEMP, s->motor_temp_dc >= MAX_MOTOR_TEMP_DC, FAULT_DEBOUNCE_MS, now)) f |= FAULT_MOTOR_TEMP;
    } else {
        persists(F_MOTOR_TEMP, false, 0, now);
    }

    /* obstacle too close for the current speed (non-latching: see vcu_state_update / vcu_apply_outputs) */
    bool collision = false;
    if ((s->valid & SENSOR_VALID_DISTANCE) && (s->valid & SENSOR_VALID_SPEED) && s->speed_cm_s >= COLLISION_MIN_SPEED_CM_S) {
        uint32_t limit = braking_distance_mm(s->speed_cm_s);
        if (limit < MIN_DISTANCE_MM) limit = MIN_DISTANCE_MM;
        collision = s->distance_mm < limit;
    }
    if (persists(F_DISTANCE, collision, FAULT_DEBOUNCE_DISTANCE_MS, now)) f |= FAULT_DISTANCE;

    /* a safety-critical sensor that is missing (only counts as a fault if the bench-test switches say so) */
    bool critical_missing = (VCU_REQUIRE_BATTERY_DATA && !((s->valid & SENSOR_VALID_BATT_VOLTAGE) && (s->valid & SENSOR_VALID_BATT_CURRENT)))
                         || (VCU_REQUIRE_MOTOR_TEMP && !(s->valid & SENSOR_VALID_MOTOR_TEMP));
    if (persists(F_SENSOR, critical_missing, FAULT_DEBOUNCE_SENSOR_MS, now)) f |= FAULT_SENSOR_INVALID;
    return f;
}

vcu_warning_flags_t check_warnings(const vcu_sensor_data_t *s)
{
    vcu_warning_flags_t w = 0;
    if (s->valid & SENSOR_VALID_BATT_TEMP) {
        int hot = s->battery_temp_dc[0] > s->battery_temp_dc[1] ? s->battery_temp_dc[0] : s->battery_temp_dc[1];
        if (hot >= WARNING_BATTERY_TEMP_DC) w |= WARNING_BATTERY_TEMP;
    }
    if ((s->valid & SENSOR_VALID_BATT_CURRENT) && s->battery_current_ma >= WARNING_BATTERY_CURRENT_MA) w |= WARNING_BATTERY_CURRENT;
    if ((s->valid & SENSOR_VALID_BATT_VOLTAGE) && s->battery_voltage_mv <= WARNING_BATTERY_LOW_VOLTS_MV) w |= WARNING_BATTERY_LOW_VOLTS;
    if ((s->valid & SENSOR_VALID_MOTOR_TEMP) && s->motor_temp_dc >= WARNING_MOTOR_TEMP_DC) w |= WARNING_MOTOR_TEMP;
    if ((s->valid & SENSOR_VALID_DISTANCE) && (s->valid & SENSOR_VALID_SPEED) && s->speed_cm_s >= COLLISION_MIN_SPEED_CM_S) {
        uint32_t limit = braking_distance_mm(s->speed_cm_s) * COLLISION_WARN_FACTOR_PCT / 100;
        if (limit < WARNING_DISTANCE_MM) limit = WARNING_DISTANCE_MM;
        if (s->distance_mm < limit) w |= WARNING_DISTANCE;
    }
    /* sensors that are not working: speed/distance always count as a warning; the safety-critical ones
     * become a FAULT instead when the VCU_REQUIRE_* switches are on */
    bool noncritical_missing = !(s->valid & SENSOR_VALID_SPEED) || !(s->valid & SENSOR_VALID_DISTANCE);
    bool critical_missing = !(s->valid & SENSOR_VALID_BATT_VOLTAGE) || !(s->valid & SENSOR_VALID_BATT_CURRENT)
                         || !(s->valid & SENSOR_VALID_MOTOR_TEMP) || !(s->valid & SENSOR_VALID_BATT_TEMP);
    if (noncritical_missing || (critical_missing && !(VCU_REQUIRE_BATTERY_DATA && VCU_REQUIRE_MOTOR_TEMP))) {
        w |= WARNING_SENSOR_INVALID;
    }
    return w;
}

/* ===================================================================================================
 * 8b. STATE MACHINE (decides only: no hardware access)
 * ================================================================================================= */
void vcu_state_update(vcu_status_t *st, const vcu_rc_input_t *rc, int64_t now_us)
{
    static bool arm_ready = false;            /* the arm switch must be seen OFF (with a link) before arming is allowed */
    static int64_t clear_since_us = 0;        /* since when no hard fault has been present (for FAULT_BRAKING) */

    st->faults_latched |= st->faults;
    /* FAULT_DISTANCE is a temporary "brake assist", not a latched fault: it never moves the state machine */
    vcu_fault_flags_t hard = st->faults & (vcu_fault_flags_t)~FAULT_DISTANCE;

    bool arm_on = rc->ch_us[CH_ARM] > ARM_SWITCH_THRESHOLD_US;
    bool throttle_neutral = abs((int)rc->ch_us[CH_THROTTLE] - RC_US_MID) <= ARM_THROTTLE_BAND_US;
    if (rc->link_ok && !arm_on) {
        arm_ready = true;
    }

    switch (st->state) {
    case VCU_STATE_INIT:
        st->state = rc->link_ok ? VCU_STATE_DISARMED : VCU_STATE_NO_LINK;
        break;

    case VCU_STATE_NO_LINK:
    case VCU_STATE_DISARMED:
    case VCU_STATE_ARMED:
        if (hard) {                                                   /* any hard fault: start braking, remember when */
            st->state = VCU_STATE_FAULT_BRAKING;
            st->fault_start_us = now_us;
            clear_since_us = 0;
        } else if (!rc->link_ok) {
            st->state = VCU_STATE_NO_LINK;
            arm_ready = false;
        } else if (st->state == VCU_STATE_NO_LINK) {
            st->state = VCU_STATE_DISARMED;                           /* link is back; the driver must re-arm */
        } else if (st->state == VCU_STATE_DISARMED) {
            if (arm_on && arm_ready && throttle_neutral) {
                st->state = VCU_STATE_ARMED;
                arm_ready = false;                                    /* used up: switch must go OFF and ON again next time */
            }
        } else if (!arm_on) {                                         /* ARMED and the switch was turned off */
            st->state = VCU_STATE_DISARMED;
        }
        break;

    case VCU_STATE_FAULT_BRAKING:
        if (hard) {
            clear_since_us = 0;
            if ((now_us - st->fault_start_us) >= US(FAULT_BRAKE_TIMEOUT_MS)) {
                st->state = VCU_STATE_FAULT_LATCHED;                  /* did not clear in time: cut motor power */
            }
        } else {
            if (clear_since_us == 0) {
                clear_since_us = now_us;
            } else if ((now_us - clear_since_us) >= US(FAULT_CLEAR_HOLD_MS)) {
                st->state = VCU_STATE_DISARMED;                       /* fault went away: allowed to re-arm */
                arm_ready = false;
            }
        }
        break;

    case VCU_STATE_FAULT_LATCHED:
        break;                                                        /* only a power cycle gets out of here */
    }
}

/* ===================================================================================================
 * 8c. OUTPUTS: watchdog, fault line, and what each state does to the motors
 * ================================================================================================= */
void watchdog_kick(void)
{
    static int level = 0;
    static bool enabled = false;
#if PIN_WATCHDOG_EN >= 0
    if (!enabled) {
        /* pull EN low: from now on the watchdog is active. (Before this, a pull-up on the board keeps it off while
         * the ESP32 boots, which takes longer than the 102 ms timeout.) */
        gpio_set_level(PIN_WATCHDOG_EN, 0);
        gpio_set_direction(PIN_WATCHDOG_EN, GPIO_MODE_OUTPUT);
    }
#endif
    enabled = true;
    level = !level;
    gpio_set_level(PIN_WATCHDOG_KICK, level);        /* every edge restarts the watchdog timer */
}

void vcu_fault_line_set(bool fault)
{
    gpio_set_level(PIN_VCU_FAULT_OUT, fault ? VCU_FAULT_LINE_ACTIVE_LEVEL : !VCU_FAULT_LINE_ACTIVE_LEVEL);
}

void vcu_apply_outputs(vcu_status_t *st, const vcu_rc_input_t *rc)
{
    static vcu_state_t prev_state = VCU_STATE_INIT;
    static vcu_warning_flags_t prev_warnings = 0;
    uint16_t steer_in = rc->ch_us[CH_STEERING];
    uint16_t thr_in = rc->ch_us[CH_THROTTLE];
    bool fault_line = false;

    switch (st->state) {
    case VCU_STATE_INIT:
    case VCU_STATE_NO_LINK:
        drive_outputs(ESC_NEUTRAL_US, SERVO_CENTER_US);
        break;
    case VCU_STATE_DISARMED:
        drive_outputs(ESC_NEUTRAL_US, map_steering(steer_in));       /* steering can be tested while disarmed */
        break;
    case VCU_STATE_ARMED:
        if (st->faults & FAULT_DISTANCE) {
            /* collision assist: an obstacle is inside the braking distance. Forward throttle is replaced by the
             * brake command; the driver can still steer, coast or reverse away. */
            uint16_t esc = map_throttle(thr_in);
            if (esc > ESC_NEUTRAL_US) {
                esc = ESC_BRAKE_US;
            }
            drive_outputs(esc, map_steering(steer_in));
        } else {
            controller_to_motors(steer_in, thr_in);
        }
        break;
    case VCU_STATE_FAULT_BRAKING:
        drive_outputs(ESC_BRAKE_US, rc->link_ok ? map_steering(steer_in) : SERVO_CENTER_US);
        break;
    case VCU_STATE_FAULT_LATCHED:
        drive_outputs(ESC_NEUTRAL_US, rc->link_ok ? map_steering(steer_in) : SERVO_CENTER_US);
        fault_line = true;                                           /* "VCU Faults" line asserted: shutdown board cuts power */
        break;
    }
    vcu_fault_line_set(fault_line);
    st->fault_line_on = fault_line;
    st->esc_us_cmd = s_last_esc_us;
    st->servo_us_cmd = s_last_servo_us;

    /* sounds, only when something CHANGES */
    if (st->state != prev_state) {
        if (st->state == VCU_STATE_ARMED) {
            sound_play(SOUND_ARMED);
        } else if (st->state == VCU_STATE_DISARMED && prev_state == VCU_STATE_ARMED) {
            sound_play(SOUND_DISARMED);
        } else if (st->state == VCU_STATE_NO_LINK && prev_state != VCU_STATE_INIT) {
            sound_play(SOUND_LINK_LOST);
        } else if (prev_state == VCU_STATE_NO_LINK && st->state == VCU_STATE_DISARMED) {
            sound_play(SOUND_LINK_ACQUIRED);
        } else if (st->state == VCU_STATE_FAULT_BRAKING || st->state == VCU_STATE_FAULT_LATCHED) {
            sound_play(SOUND_FAULT);
        }
        prev_state = st->state;
    }
    if (st->warnings != 0 && prev_warnings == 0) {
        sound_play(SOUND_WARNING);
    }
    prev_warnings = st->warnings;
}

/* ===================================================================================================
 * 8d. STARTUP
 * ================================================================================================= */
void vcu_init(void)
{
    /* 1. The fault line starts in the FAULT level (power cut). It only goes to "healthy" once the main loop is running
     *    and vcu_apply_outputs() releases it. An external pull-down does the same job while the ESP32 is still booting. */
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_VCU_FAULT_OUT) | (1ULL << PIN_WATCHDOG_KICK),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&out);
    vcu_fault_line_set(true);
    gpio_set_level(PIN_WATCHDOG_KICK, 0);
#if PIN_WATCHDOG_EN >= 0
    gpio_config_t en = { .pin_bit_mask = 1ULL << PIN_WATCHDOG_EN, .mode = GPIO_MODE_INPUT };   /* floating: the pull-up holds EN high */
    gpio_config(&en);
#endif

    /* 2. PWM outputs (ESC at neutral, servo centered, fan and buzzer off) */
    pwm_init_all();

    /* 3. sound task */
    s_sound_queue = xQueueCreate(4, sizeof(sound_id_t));
    xTaskCreate(sound_task, "sound", 2048, NULL, 2, NULL);

    /* 4. sensors. A sensor that is not there does not stop startup: its readings are simply marked invalid. */
    adc_init();
    hall_init();
    tof_config_t tcfg = {
        .sda_gpio = PIN_TOF_SDA, .scl_gpio = PIN_TOF_SCL,
        .address_7bit = TOF_I2C_ADDRESS, .clock_hz = TOF_I2C_MAX_SPEED_HZ,
    };
    tof_status_t ts = tof_init(&tcfg);
    bool gauge = bq34z100_init(PIN_BMS_SDA, PIN_BMS_SCL);

    ESP_LOGI(TAG, "init done: ToF %s, battery gauge %s", ts == TOF_OK ? "ok" : "NOT FOUND", gauge ? "ok" : "NOT FOUND");
    if (!VCU_REQUIRE_BATTERY_DATA || !VCU_REQUIRE_MOTOR_TEMP) {
        ESP_LOGW(TAG, "BENCH MODE: missing battery/motor-temperature sensors do NOT stop the car "
                      "(VCU_REQUIRE_BATTERY_DATA=%d, VCU_REQUIRE_MOTOR_TEMP=%d). Set both to 1 before real driving.",
                 VCU_REQUIRE_BATTERY_DATA, VCU_REQUIRE_MOTOR_TEMP);
    }
}
