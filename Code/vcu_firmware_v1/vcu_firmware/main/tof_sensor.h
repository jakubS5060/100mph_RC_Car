/*
 * tof_sensor.h - the front time-of-flight (ToF) distance sensor, kept in its own file because the I2C
 * communication and the sensor maker's driver are the most complicated part of the VCU's inputs.
 *
 * What changed from your struct: I2C details such as the clock speed, the acknowledge bits ("tof_Am/tof_Ac")
 * and the register index are handled INSIDE the ESP-IDF I2C driver and the sensor's driver, so the rest of the
 * code never sees them. What the rest of the code needs is: how to start the sensor, and a distance reading with a status.
 *
 * TODO confirm the exact sensor model (VL53L0X, VL53L1X, ...). Your "STM API" comment is right: ST supplies
 * a C driver that talks to the sensor and returns the distance in millimetres. Which driver depends on the model.
 * Yes Claude is correct, but this sensor can wait for now, it is not the main function that needs to be prioritized
 */
#ifndef TOF_SENSOR_H
#define TOF_SENSOR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    TOF_OK = 0,
    TOF_ERR_NO_DEVICE,      /* nothing answered at the I2C address (unplugged / wrong address) */
    TOF_ERR_BUS,            /* I2C communication error */
    TOF_ERR_TIMEOUT,        /* sensor did not finish a measurement in time */
    TOF_ERR_OUT_OF_RANGE,   /* nothing detected within the sensor's range */
} tof_status_t;

typedef struct {            /* For ToF sensor (what used to be your tof_SCL / tof_address) */
    int      sda_gpio;
    int      scl_gpio;
    uint8_t  address_7bit;  /* Beginning I2C address (see TOF_I2C_ADDRESS in vcu_config.h) */
    uint32_t clock_hz;      /* Chosen I2C clock speed */
} tof_config_t;

typedef struct {
    uint16_t     distance_mm;   //Actual ToF distance data. The ST driver does the interpreting
    tof_status_t status;
    int64_t      timestamp_us;  /* when this measurement finished */
} tof_reading_t;

tof_status_t tof_init(const tof_config_t *cfg);
/* Starts the I2C bus and the sensor. Called once from vcu_init(). */

tof_status_t tof_read(tof_reading_t *out);
/* Returns the newest measurement. Meant to be NON-BLOCKING (the sensor measures continuously in the
 * background) so that the 100 Hz control loop is never held up waiting for it. */

#ifdef __cplusplus
}
#endif
#endif /* TOF_SENSOR_H */
