/*
 * pwm_out.h - all PWM outputs (ESC, steering servo, motor fan, buzzer) 
 *
 * The ESP32-S3 has a limited number of PWM channels and timers (the "LEDC" peripheral),
 * so handing them out once, in one place, avoids two parts of the code fighting over the same channel.
 * Planned allocation: ESC and servo share one 50 Hz timer, the fan gets its own timer (about 25 kHz), the
 * buzzer gets its own timer (its frequency changes with each note).
 *
 * 
 */
#ifndef PWM_OUT_H
#define PWM_OUT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PWM_OUT_ESC = 0,
    PWM_OUT_SERVO,
    PWM_OUT_FAN,
    PWM_OUT_BUZZER,
    PWM_OUT_COUNT
} pwm_out_t;

void pwm_init_all(void);
/* Sets up every output. ESC and servo START at neutral/center (an ESC must see neutral at power-up to arm). */

void pwm_set_pulse_us(pwm_out_t out, uint16_t pulse_us);
/* For the ESC and servo: pulse width in microseconds. Values outside 1000..2000 are clamped. */

void pwm_set_duty_thousandths(pwm_out_t out, uint16_t duty_permille);
/* For the fan and buzzer: duty cycle in thousandths (0..1000 = 0..100 %). */

void pwm_set_frequency(pwm_out_t out, uint32_t frequency_hz);
/* Changes an output's frequency (buzzer notes). Not used for the ESC/servo. */

void pwm_stop(pwm_out_t out);
/* Output off. NEVER use this on the ESC as a "stop": send neutral instead; a missing signal is a failsafe. */

#ifdef __cplusplus
}
#endif
#endif /* PWM_OUT_H */
