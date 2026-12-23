# vcu_firmware - ESP32-S3 vehicle control unit (ESP-IDF v6)

## Files (main/)
| File | What it does |
|---|---|
| main.c | startup, CRSF receive task, 100 Hz main loop, serial status display, telemetry (unchanged) |
| crsf.c/.h | CRSF protocol (tested earlier on the bench) |
| vcu_control.c/.h | the VCU logic: sensors, faults/warnings, state machine, outputs, fan, sound, watchdog, init |
| pwm_out.c/.h | ESC, servo, fan and buzzer outputs (LEDC) |
| tof_sensor.c/.h | VL53L1X distance sensor driver (port of Pololu's library, BSD license text kept in the file) |
| bq34z100.c/.h | TI BQ34Z100-G1 battery gauge on the second I2C controller (replaces the UART BMS link) |
| vcu_config.h | every pin / limit / timing. Section 8 at the bottom holds the new names added for the .c files |
| vcu_types.h | shared structs and enums |

## What was checked
- Builds and links for esp32s3 with ESP-IDF v6.0.2 with no warnings (image about 242 KB).
- host_test/run_test.sh: 45 scripted checks of vcu_control.c logic, all passing.
- NOT tested on hardware: I2C devices (ToF, gauge), ADC thermistors, Hall input, PWM outputs, sound.

## Before the car drives (all in vcu_config.h)
- VCU_REQUIRE_BATTERY_DATA and VCU_REQUIRE_MOTOR_TEMP are 0 (bench mode): set both to 1.
- Confirm CH_STEERING / CH_THROTTLE / CH_ARM (watch the "sticks" line of the status print).
- Limits, pins, collision constants and ESC_BRAKE_US are placeholders.
- BQ34Z100: configure and calibrate it with TI's tools; set BMS_CURRENT_SCALE if the pack current can exceed 32.7 A.
