/*
 * vcu_types.h - the shared data containers ("structs") and lists ("enums") used by every VCU file.
 *
 * WHY A SEPARATE FILE: main.c, vcu_control.c and the other files all need to agree on what a "sensor reading"
 * or a "fault" looks like. Defining them once here avoids copies that drift apart.
 *
 * Only definitions live here; there is no code to run.
 */
#ifndef VCU_TYPES_H
#define VCU_TYPES_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VCU_RC_CHANNELS 16      /* CRSF carries 16 channels */

/* ---------------------------------------------------------------------------------------------
 * 1. Sensor data
 * --------------------------------------------------------------------------------------------- */
/* CHECKED: yes, this is the right approach. One struct holds the latest reading of every sensor, and the
 * main loop passes a pointer to it to the functions that need it. CHANGES: every field now has its unit in
 * its name */

/* Bits for "valid": a sensor that is unplugged, out of range or not yet read must NOT be treated as a real
 * measurement of zero. Example: a missing temperature sensor would otherwise read 0 C and look perfectly safe. */
typedef enum {
    SENSOR_VALID_SPEED        = 1u << 0,
    SENSOR_VALID_DISTANCE     = 1u << 1,
    SENSOR_VALID_MOTOR_TEMP   = 1u << 2,
    SENSOR_VALID_BATT_TEMP    = 1u << 3,
    SENSOR_VALID_BATT_CURRENT = 1u << 4,
    SENSOR_VALID_BATT_VOLTAGE = 1u << 5,
} sensor_valid_t;

typedef struct {
    int16_t  battery_temp_dc[2];    /* 0.1 C units, two sensors                    (was battery_temp_data[2]) */
    int32_t  battery_current_ma;    /* mA, signed                                  (was battery_current_data) */
    uint16_t battery_voltage_mv;    /* mV, 25200 = 25.2 V                          (was battery_voltage_data) */
    int16_t  motor_temp_dc;         /* 0.1 C units                                 (was motor_temp_data)      */
    uint16_t speed_cm_s;            /* cm/s (divide by 100 for m/s; 100 mph = 4470) (was speed_data)          */
    uint16_t distance_mm;           /* mm                                          (was distance_data)        */
    uint16_t valid;                 /* NEW: bitmask of sensor_valid_t bits that hold a trustworthy reading */
    int64_t  timestamp_us;          /* NEW: time of the last update (esp_timer microseconds) */
} vcu_sensor_data_t;

/* ---------------------------------------------------------------------------------------------
 * 2. Radio (RC) input, filled in by main.c from the CRSF frames
 * --------------------------------------------------------------------------------------------- */
typedef struct {
    uint16_t ch_us[VCU_RC_CHANNELS]; /* all channels converted to microseconds (1000..2000) */
    int64_t  last_frame_us;          /* time the last valid RC frame arrived (0 = never) */
    uint16_t frame_rate_hz;          /* RC frames per second (about 500 at the 500 Hz packet rate) */
    uint8_t  link_quality_pct;       /* from the receiver's link statistics */
    uint8_t  rssi_neg_dbm;           /* signal strength, stored as dBm * -1 */
    bool     link_ok;                /* true while frames keep arriving (decided in main.c from RC_FAILSAFE_TIMEOUT_MS) */
} vcu_rc_input_t;

/* ---------------------------------------------------------------------------------------------
 * 3. Faults and warnings: one bit per condition so several can be active at once
 * --------------------------------------------------------------------------------------------- */
typedef enum {                        /* If you add or reorder these, update FAULT_NAMES in main.c too */
    FAULT_BATTERY_TEMP      = 1u << 0,
    FAULT_BATTERY_CURRENT   = 1u << 1,
    FAULT_BATTERY_OVERVOLT  = 1u << 2,
    FAULT_BATTERY_UNDERVOLT = 1u << 3,
    FAULT_MOTOR_TEMP        = 1u << 4,
    FAULT_DISTANCE          = 1u << 5,   /* obstacle closer than MIN_DISTANCE_MM */
    FAULT_SENSOR_INVALID    = 1u << 6,   /* a safety-critical sensor (battery volts/current, motor temp) is invalid */
} vcu_fault_t;
typedef uint16_t vcu_fault_flags_t;

typedef enum {                        /* If you add or reorder these, update WARNING_NAMES in main.c too */
    WARNING_BATTERY_TEMP      = 1u << 0,
    WARNING_BATTERY_CURRENT   = 1u << 1,
    WARNING_BATTERY_LOW_VOLTS = 1u << 2,
    WARNING_MOTOR_TEMP        = 1u << 3,
    WARNING_DISTANCE          = 1u << 4,
    WARNING_SENSOR_INVALID    = 1u << 5, /* a non-critical sensor (speed, distance) is invalid */
} vcu_warning_t;
typedef uint16_t vcu_warning_flags_t;

/* NOTE: losing the radio link is NOT a latched fault. It is a state (VCU_STATE_NO_LINK) that clears by itself
 * when the link returns. Sensor faults latch until power is cycled, as you described. */

/* ---------------------------------------------------------------------------------------------
 * 4. VCU state machine and overall status
 * --------------------------------------------------------------------------------------------- */
typedef enum {
    VCU_STATE_INIT = 0,        /* just booted; outputs held at neutral */
    VCU_STATE_NO_LINK,         /* no recent RC frames: ESC neutral, steering centered */
    VCU_STATE_DISARMED,        /* link OK, but arm switch off (or throttle not at neutral): no motor output */
    VCU_STATE_ARMED,           /* driver is in control */
    VCU_STATE_FAULT_BRAKING,   /* a fault occurred: the VCU is bringing the car to a stop */
    VCU_STATE_FAULT_LATCHED,   /* fault did not clear in time: motor power cut via the fault line; stays until power is cycled */
} vcu_state_t;

typedef struct {
    vcu_state_t         state;
    vcu_fault_flags_t   faults;          /* faults active right now */
    vcu_fault_flags_t   faults_latched;  /* every fault seen since power-up (only a power cycle clears these) */
    vcu_warning_flags_t warnings;        /* warnings active right now */
    int64_t             fault_start_us;  /* when the current fault began (for FAULT_BRAKE_TIMEOUT_MS) */
    uint16_t            esc_us_cmd;      /* last command sent to the ESC */
    uint16_t            servo_us_cmd;    /* last command sent to the steering servo */
    bool                fault_line_on;   /* level of the "VCU Faults" line to the Switch/Shutdown board */
} vcu_status_t;

/* ---------------------------------------------------------------------------------------------
 * 5. Motor fan controller memory
 * --------------------------------------------------------------------------------------------- */
typedef struct {
    int16_t  last_temp_dc;        /* previous motor temperature (the "last measured temperature" feedback) */
    uint16_t duty_permille;       /* current fan output, 0..1000 */
} fan_state_t;

/* ---------------------------------------------------------------------------------------------
 * 6. Speaker sounds
 * --------------------------------------------------------------------------------------------- */
/* CHECKED: yes. A "sound" is a short list of steps; each step is one tone (frequency) held for some time, and
 * a frequency of 0 means silence. The actual patterns are data that will be defined in vcu_control.c. */
typedef struct {
    uint16_t freq_hz;             /* 0 = a pause */
    uint16_t duration_ms;
} tone_step_t;

typedef struct {
    const tone_step_t *steps;
    uint8_t            count;
} sound_pattern_t;

typedef enum {                    /* the "modes" to be defined*/
    SOUND_STARTUP = 0,
    SOUND_LINK_ACQUIRED,
    SOUND_LINK_LOST,
    SOUND_ARMED,
    SOUND_DISARMED,
    SOUND_WARNING,
    SOUND_FAULT,
    SOUND_COUNT
} sound_id_t;

#ifdef __cplusplus
}
#endif
#endif /* VCU_TYPES_H */
