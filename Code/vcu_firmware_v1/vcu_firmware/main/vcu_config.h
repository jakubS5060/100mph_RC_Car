/*
 * vcu_config.h - every tunable number for the VCU in one place: pins, limits, timing, stick-channel map.
 *
 * Nothing in this file is code. To change a pin, a limit or a timing, edit it here and rebuild; no other
 * file needs to change. Everything marked PLACEHOLDER / TODO is a guess by Claude that MUST be replaced
 * with a real value from a datasheet, your wiring, or testing before the car moves.
 *
 * UNITS (used everywhere so integers can be used instead of decimals):
 *   temperature = 0.1 degree C  ("dc": 312 means 31.2 C)      voltage = millivolts (mV)
 *   current     = milliamps (mA)                                distance = millimetres (mm)
 *   speed       = centimetres per second (cm/s)                 PWM pulse widths = microseconds (us)
 */
#ifndef VCU_CONFIG_H
#define VCU_CONFIG_H

/* ============================ 1. PIN ASSIGNMENTS (GPIO numbers) ============================
 * ALL PLACEHOLDERS except the two CRSF pins (those are the ones you tested). Rules used when choosing:
 *  - avoid ESP32-S3 strapping pins (GPIO0, 3, 45, 46), the USB pins (19, 20), and flash/PSRAM pins (26-37)
 *  - analog inputs on ADC1 pins (GPIO1-10), because ADC2 cannot be used while WiFi is on
 */
#define PIN_CRSF_RX            4    /* receiver TX pad -> here */
#define PIN_CRSF_TX            5    /* here -> receiver RX pad (telemetry back to the radio) */
#define PIN_ESC_PWM            6
#define PIN_SERVO_PWM          7
#define PIN_TOF_SDA            8    /* I2C data  */
#define PIN_TOF_SCL            9    /* I2C clock */
#define PIN_HALL_SPEED        10    /* Hall effect wheel speed pulses */
#define PIN_MOTOR_TEMP_ADC     1    /* analog input (ADC1 channel 0) */
#define PIN_BATT_TEMP1        11    /* BMS outputs (described as PWM-encoded; decoding method still TBD) */
#define PIN_BATT_TEMP2        12
#define PIN_BATT_CURRENT      13
#define PIN_BATT_VOLTAGE      14
#define PIN_FAN_PWM           15
#define PIN_BUZZER            16
#define PIN_WATCHDOG_KICK     17    /* toggled every loop for the external watchdog IC (not in the block diagram yet) */
#define PIN_VCU_FAULT_OUT     18    /* the "VCU Faults" line to the Switch/Shutdown board */
#define VCU_FAULT_LINE_ACTIVE_LEVEL 1  /* TODO: depends on the shutdown board's logic (fail-safe polarity) */

/* ============================ 2. STICK / SWITCH CHANNEL MAP ============================
 * CHANNEL INDEXES START AT 0 here, but the serial output labels them CH1, CH2, ... So index 0 = "CH1".
 */
#define CH_STEERING            1    /* right stick up/down */
#define CH_THROTTLE            2    /* left stick left/right */
#define CH_ARM                 4    /* switch that must be ON to allow motor output (TODO choose the real switch) */
#define RC_US_MIN           1000    /* stick range as sent by the receiver, microseconds */
#define RC_US_MID           1500
#define RC_US_MAX           2000
#define RC_DEADBAND_US        20    /* +/- around center treated as "zero"*/
#define ARM_SWITCH_THRESHOLD_US 1500
#define ARM_THROTTLE_BAND_US   60   /* throttle must be this close to neutral before arming is allowed */

/* ============================ 3. TIMING ============================ */
#define VCU_LOOP_PERIOD_MS     10   /* main loop runs at 100 Hz */
#define RC_FAILSAFE_TIMEOUT_MS 250  /* no valid RC frame for this long = link lost */
#define STATUS_PRINT_PERIOD_MS 1000 /* serial status block every 1 s */
#define TELEMETRY_PERIOD_MS    500  /* battery telemetry back to the radio twice a second */
#define FAULT_BRAKE_TIMEOUT_MS 3000 /* TODO: after a fault, how long the VCU tries to stop the car before motor power is cut */

/* ============================ 4. ESC AND STEERING SERVO ============================ */
#define PWM_ESC_FREQ_HZ        50   /* standard servo/ESC frame rate */
#define PWM_SERVO_FREQ_HZ      50
#define ESC_NEUTRAL_US       1500
#define ESC_MIN_US           1000
#define ESC_MAX_US           2000
#define SERVO_CENTER_US      1500
#define SERVO_MIN_US         1000   /* TODO: limit to the car's real steering range so the servo never binds */
#define SERVO_MAX_US         2000
#define THROTTLE_LIMIT_PERCENT 25   /* TODO: keep LOW for first driving tests (100 = no limit) */
#define ESC_REVERSE_ENABLED     1

/* ============================ 5. LIMITS (all PLACEHOLDERS: set from datasheets) ============================ */
//Fault conditions
#define MAX_BATTERY_TEMP_DC         600     /* 60.0 C */
#define MAX_BATTERY_CURRENT_MA    80000     /* 80 A: depends on motor/ESC/pack */
#define MAX_BATTERY_VOLTS_MV      25500     /* over-voltage; 6S full charge is 25.2 V */
#define MIN_BATTERY_VOLTS_MV      19800     /* NEW: under-voltage, 3.3 V per cell. A LiPo must not be run flat */
#define MAX_MOTOR_TEMP_DC          1000     /* 100.0 C */
#define MIN_DISTANCE_MM             300     /* 30cm, might make this higher for more margin, need to test first though*/

//Warning conditions
#define WARNING_BATTERY_TEMP_DC         500
#define WARNING_BATTERY_CURRENT_MA    60000
#define WARNING_BATTERY_LOW_VOLTS_MV  21000 /* 3.5 V per cell. (Replaces WARNING_BATTERY_VOLTS: low voltage is the usual LiPo warning) */
#define WARNING_MOTOR_TEMP_DC           850
#define WARNING_DISTANCE_MM             800 /* TODO: the safe distance really depends on speed */
                                            /* True, probably instead of set constant it can be calculated based on impact
                                               time and current speed */
#define BATTERY_FULL_MV               25200 /* used only for the rough "percent remaining" in telemetry */
/* TODO: add hysteresis (a small gap between "raise" and "clear" levels) so warnings do not flicker on and off. */
/* Yes a lot of data to determine*/

/* ============================ 6. SENSOR SCALING (TODO measure / choose parts) ============================ */
#define HALL_PULSES_PER_WHEEL_REV   1       /* number of magnets passing the sensor per wheel turn */
#define WHEEL_CIRCUMFERENCE_MM      250     /* measure the real tyre */
/* Motor temperature sensor: add the thermistor constants here once the part is chosen. */

/* ToF sensor (I2C). ESP-IDF wants the 7-bit address. */
#define TOF_I2C_ADDRESS          0x29   //Default address for I2C
#define TOF_I2C_MAX_SPEED_HZ   400000   //Default operating frequency

/* ============================ 7. MOTOR FAN ============================ */
#define FAN_PWM_FREQ_HZ         25000   /* TODO: depends on the fan (25 kHz is typical for 4-wire PC fans) */
#define FAN_TARGET_TEMP_DC        600   /* TODO: temperature the fan tries to hold the motor at */
#define FAN_MIN_DUTY_PERMILLE       0   /* duty cycle in thousandths: 0..1000 = 0..100 % */
#define FAN_MAX_DUTY_PERMILLE    1000

#endif /* VCU_CONFIG_H */
