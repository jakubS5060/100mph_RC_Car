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
 * ALL PLACEHOLDERS except the two CRSF pins. Rules used when choosing:
 *  - avoid ESP32-S3 strapping pins (GPIO0, 3, 45, 46), the USB pins (19, 20), and flash/PSRAM pins (26-37)
 *  - analog inputs on ADC1 pins (GPIO1-10), because ADC2 cannot be used while WiFi is on
 */
#define PIN_CRSF_RX            4    /* Goes to receiver TX */
#define PIN_CRSF_TX            5    /* Goes to receiver RC */
#define PIN_ESC_PWM            6
#define PIN_SERVO_PWM          7
#define PIN_TOF_SDA            8    /* I2C data  */
#define PIN_TOF_SCL            9    /* I2C clock */
#define PIN_HALL_SPEED        10    /* Hall effect wheel speed pulses */
#define PIN_MOTOR_TEMP_ADC     1    /* analog input (ADC1 channel 0) */
#define PIN_BMS_RXD           11    /* Goes to BMS UART TX */
#define PIN_BMS_TXD           12    /* Goes to BMS UART RX */
#define PIN_FAN_PWM           15
#define PIN_BUZZER            16
#define PIN_WATCHDOG_KICK     17    /* toggled every loop for the external watchdog IC (not in the block diagram yet) */
#define PIN_VCU_FAULT_OUT     18    /* the "VCU Faults" line to the Switch/Shutdown board */
#define VCU_FAULT_LINE_ACTIVE_LEVEL 0  /* Will be active low */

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
#define FAN_TARGET_TEMP_DC        600   /* temperature the fan tries to hold the motor at */
#define FAN_MIN_DUTY_PERMILLE       0   /* duty cycle in thousandths: 0..1000 = 0..100 % */
#define FAN_MAX_DUTY_PERMILLE    1000


/* ============================ 8. ADDED BY CLAUDE WHEN WRITING THE .c FILES ============================
 * Your existing values above are untouched. These are new names the code needed. All are PLACEHOLDERS.
 */

/* --- Battery gauge: TI BQ34Z100-G1 on the ESP32-S3's SECOND I2C controller (the ToF sensor uses the first) --- */
#define PIN_BMS_SDA            11   /* gauge I2C data.  Same pins as the old BMS UART pair (PIN_BMS_RXD / PIN_BMS_TXD), which are now unused */
#define PIN_BMS_SCL            12   /* gauge I2C clock */
#define BMS_I2C_ADDRESS      0x55   /* 7-bit address, fixed by the chip */
#define BMS_I2C_SPEED_HZ   100000   /* 100 kHz to start: the gauge can stretch the clock for several ms */
#define BMS_POLL_PERIOD_MS    250   /* how often the background task reads the gauge */
#define BMS_STALE_MS         3000   /* gauge data older than this counts as "no reading" */
#define BMS_CURRENT_SIGN      (-1)  /* the gauge reports DISCHARGE as negative; the VCU wants discharge positive. Flip if your sense resistor is wired the other way */
#define BMS_CURRENT_SCALE       1   /* TODO: the gauge's current register stops at +/-32.7 A. For more, set SCALED mode in the gauge and put the same factor here */

/* --- Thermistors read by the ESP32 ADC (motor, and the second battery sensor) ---
 * Wiring assumed: 3.3 V -- NTC_SERIES_OHM -- (ADC pin) -- NTC -- GND, with the NTC on the GROUND side.
 * Defaults are for the Vishay NTCLE100E3103JB0 (10 k, B = 3977 K). */
#define PIN_BATT_TEMP2_ADC      2   /* second battery thermistor (ADC1 channel 1) */
#define NTC_R25_OHM         10000
#define NTC_BETA_K           3977
#define NTC_SERIES_OHM      10000   /* use a 0.1 % resistor */
#define NTC_SUPPLY_MV        3300   /* voltage feeding the divider */
#define NTC_SAMPLE_PERIOD_MS  100   /* thermistors change slowly: read them 10 times a second (16 samples averaged each time) */

/* --- Bench-test switches. 0 = a missing sensor only raises a WARNING, so you can test with parts unplugged.
 *     1 = a missing sensor is a FAULT (the car will stop). TODO: set both to 1 before the car drives for real. --- */
#define VCU_REQUIRE_BATTERY_DATA 0
#define VCU_REQUIRE_MOTOR_TEMP   0

/* --- Fault filtering: how long a bad value must persist before it counts --- */
#define FAULT_DEBOUNCE_MS             50   /* ignores single-sample glitches */
#define FAULT_DEBOUNCE_UNDERVOLT_MS  500   /* battery voltage sags under load, so be patient */
#define FAULT_DEBOUNCE_SENSOR_MS    1000   /* how long a safety-critical sensor may be missing */
#define FAULT_DEBOUNCE_DISTANCE_MS   100   /* about 2-3 ToF measurements */
#define FAULT_CLEAR_HOLD_MS         1000   /* a fault must stay gone this long before FAULT_BRAKING returns to DISARMED */

/* --- ESC braking. Equal to neutral = rely on the ESC's own drag brake. Set BELOW neutral for active braking
 *     once you have checked how YOUR ESC treats it (many go into reverse after the car has stopped!). --- */
#define ESC_BRAKE_US     ESC_NEUTRAL_US

/* --- Collision assist (speed-dependent distance limits; replaces the fixed MIN/WARNING distance when moving).
 *     distance needed = speed * latency + speed^2 / (2 * deceleration) + margin.  MIN_DISTANCE_MM and
 *     WARNING_DISTANCE_MM above are kept as the floor values. --- */
#define COLLISION_LATENCY_MS            100   /* sensor + loop + ESC reaction */
#define COLLISION_DECEL_MM_S2         10000   /* 10 m/s^2: TODO measure the car's real braking */
#define COLLISION_MARGIN_MM             150
#define COLLISION_WARN_FACTOR_PCT       150   /* warning distance = 1.5 x the braking distance */
#define COLLISION_MIN_SPEED_CM_S         50   /* below 0.5 m/s the assist is off, so you can creep up to things */

/* --- Wheel speed sensor --- */
#define HALL_MIN_PULSE_INTERVAL_US      300   /* ignore pulses closer together than this (noise) */
#define HALL_TIMEOUT_MS                1000   /* no pulse for this long = stopped */

/* --- ToF sensor timing --- */
#define TOF_TIMING_BUDGET_US          33000   /* shortest budget the long distance mode allows */
#define TOF_PERIOD_MS                    33   /* measurement every 33 ms (about 30 Hz) */
#define TOF_MAX_AGE_MS                  300   /* a reading older than this is not used */

/* --- Motor fan feedback (one target temperature, FAN_TARGET_TEMP_DC above) --- */
#define FAN_UPDATE_PERIOD_MS            500   /* the fan is adjusted twice a second: motor temperature changes slowly */
#define FAN_GAIN_I_X10                    5   /* duty change per update = error(0.1 C) * 5 / 10 permille */
#define FAN_GAIN_D                       10   /* extra duty per 0.1 C of temperature rise since the last update */

/* --- Optional external watchdog enable pin (STWD100 EN). -1 = not used (EN tied low in hardware) --- */
#define PIN_WATCHDOG_EN                  21   /* held high by a pull-up so the watchdog is OFF until the firmware is running */

#endif /* VCU_CONFIG_H */
