/*
 * bq34z100.h - battery data from a TI BQ34Z100-G1 fuel gauge, read over I2C (the ESP32-S3's SECOND I2C controller).
 *
 * This replaces the old UART "BMS link": there is no BMS microcontroller any more, the gauge chip is read directly.
 * A background task polls the gauge a few times a second and keeps the newest values; the VCU functions
 * get_battery_voltage() / get_battery_current() / get_battery_temps() read that cache, so the 100 Hz control loop
 * never waits on I2C.
 *
 * THINGS TO KNOW ABOUT THIS CHIP (details in the notes that came with these files):
 *  - It is a fuel gauge, not a protector: no cell balancing, no per-cell voltages, no FET control, no fast fault output.
 *  - Its values are only correct after it has been configured and calibrated (TI's bqStudio / GaugeStudio):
 *    cell count, voltage divider, sense resistor, chemistry, temperature source.
 *  - Its current register is a signed 16-bit number of mA, so the plain range is +/-32.7 A (see BMS_CURRENT_SCALE).
 *  - It refreshes its measurements about once a second, so treat the data as slow telemetry.
 */
#ifndef BQ34Z100_H
#define BQ34Z100_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t voltage_mv;     /* whole-pack voltage */
    int32_t  current_ma;     /* VCU convention: DISCHARGE is positive (see BMS_CURRENT_SIGN / BMS_CURRENT_SCALE) */
    int16_t  temp_dc;        /* gauge thermistor in 0.1 C. Only meaningful if temp_valid */
    bool     temp_valid;
    uint8_t  soc_pct;        /* the gauge's state of charge estimate */
    uint16_t flags;          /* raw Flags() register, for debugging */
} bq34z100_data_t;

bool bq34z100_init(int sda_gpio, int scl_gpio);
/* Creates the I2C bus (second controller), checks that the gauge answers, and starts the polling task.
 * Returns false if the gauge did not answer; the VCU keeps running and the battery readings are simply "invalid". */

bool bq34z100_get(bq34z100_data_t *out, int64_t *age_us);
/* Copies the newest reading. Returns false if nothing has been read yet. *age_us (if not NULL) is how old it is. */

#ifdef __cplusplus
}
#endif
#endif /* BQ34Z100_H */
