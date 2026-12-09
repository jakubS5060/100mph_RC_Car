/*
 * vcu_control.h - the main code to do all VCU needed controls
 * This includes PWM interpretation and output, intepreting sensors
 * and other data from GPIOs, and any other function like lights and 
 * shutdown control
 * 
 * This is v1 providing mostly just definitions and a code frame. I am highkey not
 * a CS or CSE major so it I am not going to attempt to code this all myself
 * since it is not worth the time and is quite complicated for some functions
 * Claude will make fixes and actually implement more complicated areas that I didn't
 * even attempt to provide some input due again to complexity.
 *
 * v2 (Claude): fixed errors and split the file up. What lives where now:
 *   vcu_config.h   - every pin, limit, timing and channel number (your #defines moved there, with units)
 *   vcu_types.h    - the structs/enums (sensor data, faults, state, sounds)
 *   tof_sensor.h   - the ToF sensor and its I2C complexity
 *   pwm_out.h      - the PWM outputs (replaces PWM_output)
 *   main.c         - startup, CRSF receive, the main loop and the serial status display (condition_output)
 *   vcu_control.h  - this file: the VCU's own functions
 * Pin numbers are no longer passed into each function: they are fixed once in vcu_config.h (PIN_...) and
 * set up once in vcu_init().
 * 
 * See Claude organized it much better, thanks Claude, now it easier to work with and modify stuff
 */
#ifndef VCU_CONTROL_H
#define VCU_CONTROL_H

#include <stdint.h>              /* CHANGED from <cstdint>, which is C++ only */
#include <stdbool.h>

#include "vcu_config.h"
#include "vcu_types.h"
#include "pwm_out.h"
#include "tof_sensor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================== Startup (NEW) ============================== */
void vcu_init(void);
/* Sets up every pin, the ADC, PWM outputs, I2C/ToF, the speaker and the fault line. Outputs must start in the SAFE
 * state: ESC neutral, servo centered, "VCU Faults" line in the level that does NOT cut power unless that is intended
 * (see VCU_FAULT_LINE_ACTIVE_LEVEL). Called once from app_main before the main loop. */

/* ============================== Sensors ============================== */
/* CHANGED: each get_ function now returns true if the reading is trustworthy (false = sensor missing / out of
 * range) and hands the value back through a pointer, so "no reading" can never be mistaken for a real zero.
 * The pin arguments were removed (see vcu_config.h). Units are in vcu_config.h. */

bool get_speed(uint16_t *speed_cm_s);
//Used for calulating car speed from a hall effect sensor's digital input and converting to cm/s
// Needs a pulse counter or an interrupt on PIN_HALL_SPEED; the scaling constants are 
// HALL_PULSES_PER_WHEEL_REV and WHEEL_CIRCUMFERENCE_MM.

bool get_distance(uint16_t *distance_mm);
//See tof_sensor.h. This function is only a thin wrapper around tof_read().)

bool get_motor_temp(int16_t *temp_dc);
//Used for getting motor temp ADC value and converting to celcius, 0.1 step
//(CHANGED: result is in 0.1 C units and signed. The ADC-to-temperature conversion depends on the sensor part.)
//Yes temp sensor needs to be chosen, technically unsigned would be fine cause it'll never get below 0 C here lol

bool get_battery_temps(int16_t temps_dc[2]);
//Used for getting battery temp PWM values from BMS and converting to celcius, 0.1 step
//(CHANGED: both temperatures come back through the array, 0.1 C units. TODO: how to read a PWM-encoded signal is still
// open: measure its duty cycle with a timer capture, or filter it to a voltage and use the ADC.)

bool get_battery_current(int32_t *current_ma);
//Used for getting battery current PWM value from BMS and converting to milliamps
//(CHANGED: milliamps, signed, because amps as a whole number is too coarse and a 6S car can exceed 65 A.)

bool get_battery_voltage(uint16_t *voltage_mv);
//Used for getting battery voltage PWM value from BMS and converting to millivolts
//(CHANGED: millivolts)

void vcu_read_all_sensors(vcu_sensor_data_t *out);
/* NEW: calls every get_ function above, fills the struct and sets the "valid" bits. This is the one call the main
 * loop uses. */

void sound_play(sound_id_t id);
//Define the "modes" somewhere earlier, and the output will be to a piezo 
//buzzer and each mode has the parameters for the PWM output function
//which will be used, except for time, which can vary depending on purpose
//(CHANGED: was sound_output(int mode[], uint8_t duration). The modes are now the sound_id_t list in vcu_types.h and
// each mode carries its own tone durations, so no duration argument is needed. It should return IMMEDIATELY and
// play the sound in the background, or the 100 Hz control loop would stall while the buzzer beeps.)

extern const sound_pattern_t sound_patterns[SOUND_COUNT];
/* The actual note lists. Defined (with real tones) in vcu_control.c later. */

void watchdog_kick(void);
//Watchdog signal to be sent to watchdog timer, need to look into datasheet
//and configuration
// Must be called only from the main loop, so that if the loop freezes the pulses stop and the watchdog trips.

void vcu_fault_line_set(bool fault);
/* NEW: drives the "VCU Faults" line from the block diagram to the Switch/Shutdown board. true = request that motor
 * power be cut. Level and polarity: VCU_FAULT_LINE_ACTIVE_LEVEL in vcu_config.h. */

/* ============================== Driving ============================== */
void controller_to_motors(uint16_t steering_us, uint16_t throttle_us);
//Converts control stick movement into throttle and steering
//ch3 is right stick left/right, ch1 is left stick up/down for throttle (counting from 0 index)
//ch1 and 2 will not be used as of now
//(CHANGED: takes the two stick values in microseconds (1000..2000) and sends the result to the ESC and the servo through
// pwm_out.h. It applies the deadband, the THROTTLE_LIMIT_PERCENT cap, and the servo limits. The channel numbers are
// CH_STEERING and CH_THROTTLE in vcu_config.h.

void adjust_motor_fan(fan_state_t *fan, const vcu_sensor_data_t *sensors, uint16_t throttle_us);
//Adjusts motor fan speed based on temperature sensor readings as needed
//Additional feedback so fan will increase or decrease to try meeting the 
//target temp based on the last measured temp. 
//(CHANGED: the "last" values are no longer passed in every call. They are kept inside the fan_state_t that main.c owns,
// and the function updates them itself. If the motor temperature is invalid it should fail safe (fan on).)

/* ============================== Faults, warnings and state ============================== */
vcu_fault_flags_t check_faults(const vcu_sensor_data_t *sensors);
//Checks all faults against max fault values and slows down car to stop, I think only
//condition shutdown circuit output will trip is if watchdog connection severs or emergency
//button is pressed, VCU itself will try to bring the car to a stop though. If the fault still doesn't clear
//after a while motor should lose power.
//(CHANGED: this function only DECIDES which faults are active and returns them as flag bits. It does not move the car.
// The reaction ("slow down to a stop, then cut motor power after FAULT_BRAKE_TIMEOUT_MS") is the state machine in
// vcu_state_update() / vcu_apply_outputs() below. Splitting "decide" from "act" makes the logic easy to test on a PC.)

vcu_warning_flags_t check_warnings(const vcu_sensor_data_t *sensors);
//same as faults but for warnings, need to put all warning params in header
//Both faults and warnings conditions should be stored in bools and displayed
//at the end of the loop to the user every n seconds the display for stuff on 
//serial monitor is to show
//(CHANGED: stored as flag bits in vcu_status_t (one bit per condition) instead of separate bools. The display is in main.c.)

void vcu_state_update(vcu_status_t *status, const vcu_rc_input_t *rc, int64_t now_us);
/* NEW: the decision logic. Looks at status->faults, the radio link and the arm switch, and moves the state machine:
 *   INIT -> NO_LINK -> DISARMED -> ARMED, and ARMED -> FAULT_BRAKING -> FAULT_LATCHED when a fault appears.
 * Also records latched faults and the time a fault began. Contains no hardware access. */

void vcu_apply_outputs(vcu_status_t *status, const vcu_rc_input_t *rc);
/* NEW: does what the current state requires: calls controller_to_esc() when ARMED, sends neutral/stops the car in
 * NO_LINK, DISARMED and FAULT_BRAKING, drives the "VCU Faults" line, plays the matching sound, and stores the
 * commands it sent in status->esc_us_cmd / servo_us_cmd. */

/* condition_output() was MOVED to main.c (as print_status), where its comment is kept. */

#ifdef __cplusplus
}
#endif
#endif /* VCU_CONTROL_H */
