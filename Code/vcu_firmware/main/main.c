/*
 * main.c - Main VCU control loop
 *
 * WHAT THIS FILE DOES
 *   1. CRSF receive:   reads the ELRS receiver on UART, decodes the frames (crsf.c) and keeps the newest
 *                      stick values in a shared struct. This is the same code as crsf.c but applied
 *   2. The main loop:  every 10 ms, runs the same steps in the same order (read sensors, check faults and
 *                      warnings, update the state machine, drive the outputs, kick the watchdog). All the real
 *                      decisions live in vcu_control.c; this file only calls them in order.
 *   3. Serial display: print_status() shows every sensor value, warning and fault once a second.
 *   4. Telemetry:      sends battery voltage/current back to the radio twice a second.
 *
 * NOT BUILDABLE YET: this calls functions that will be written in vcu_control.c, tof_sensor.c and pwm_out.c.
 * Until those files exist the build will stop with "undefined reference" errors. That is expected.
 * Yes indeed you are correct thank you Claude for the aid
 */
#include <stdio.h>
#include <stdlib.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_timer.h"

#include "crsf.h"
#include "vcu_config.h"
#include "vcu_types.h"
#include "vcu_control.h"

#define CRSF_UART_NUM UART_NUM_1

/* Names for the flag bits, in the SAME ORDER as the bits in vcu_types.h. Keep both lists in sync. */
static const char *const FAULT_NAMES[] = {
    "BATT_TEMP", "BATT_CURRENT", "BATT_OVERVOLT", "BATT_UNDERVOLT", "MOTOR_TEMP", "DISTANCE", "SENSOR_INVALID"
};
static const char *const WARNING_NAMES[] = {
    "BATT_TEMP", "BATT_CURRENT", "BATT_LOW_VOLTS", "MOTOR_TEMP", "DISTANCE", "SENSOR_INVALID"
};

/* ======================= 1. CRSF RECEIVE ======================= */

/* The newest radio data. Two tasks touch it (the receive task writes, the main loop reads), so every access
 * is wrapped in a short "critical section" (the lock below) to stop one from reading half-written data. */
static vcu_rc_input_t s_rc;
static portMUX_TYPE s_rc_lock = portMUX_INITIALIZER_UNLOCKED;

/* Copy of the radio data for the main loop to use, plus the "is the link alive?" decision. */
static vcu_rc_input_t rc_snapshot(int64_t now_us)
{
    vcu_rc_input_t copy;
    portENTER_CRITICAL(&s_rc_lock);
    copy = s_rc;
    portEXIT_CRITICAL(&s_rc_lock);
    /* link_ok = a valid RC frame arrived recently. This timeout is the main failsafe. */
    copy.link_ok = (copy.last_frame_us != 0) &&
                   ((now_us - copy.last_frame_us) < (int64_t)RC_FAILSAFE_TIMEOUT_MS * 1000);
    return copy;
}

static void crsf_uart_init(void)
{
    const uart_config_t cfg = {
        .baud_rate = CRSF_BAUD,                 /* 420000 baud, 8N1: the ELRS default */
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(CRSF_UART_NUM, 1024 /*rx buffer*/, 256 /*tx buffer*/, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(CRSF_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(CRSF_UART_NUM, PIN_CRSF_TX, PIN_CRSF_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

/* Runs forever in its own task: UART bytes -> parser -> shared radio data. */
static void crsf_rx_task(void *arg)
{
    (void)arg;                                   /* unused: tasks must accept this parameter */
    crsf_parser_t parser;
    crsf_parser_init(&parser);
    uint8_t buf[128];
    uint32_t rc_in_window = 0;
    int64_t window_start = esp_timer_get_time();

    while (1) {
        int n = uart_read_bytes(CRSF_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(20));
        for (int i = 0; i < n; i++) {
            crsf_frame_t f;
            if (!crsf_parser_feed(&parser, buf[i], &f)) {
                continue;                        /* not a complete, CRC-valid frame yet */
            }
            if (f.type == CRSF_TYPE_RC_CHANNELS && f.payload_len >= CRSF_RC_PAYLOAD_LEN) {
                uint16_t raw[CRSF_NUM_CHANNELS];
                crsf_unpack_channels(f.payload, raw);
                int64_t now = esp_timer_get_time();
                portENTER_CRITICAL(&s_rc_lock);
                for (int k = 0; k < VCU_RC_CHANNELS; k++) {
                    s_rc.ch_us[k] = crsf_ch_to_us(raw[k]);
                }
                s_rc.last_frame_us = now;        /* the failsafe timer watches this timestamp */
                portEXIT_CRITICAL(&s_rc_lock);
                rc_in_window++;
            } else if (f.type == CRSF_TYPE_LINK_STATS) {
                crsf_link_stats_t ls;
                if (crsf_parse_link_stats(f.payload, f.payload_len, &ls)) {
                    portENTER_CRITICAL(&s_rc_lock);
                    s_rc.link_quality_pct = ls.uplink_lq;
                    s_rc.rssi_neg_dbm = ls.uplink_rssi_1;
                    portEXIT_CRITICAL(&s_rc_lock);
                }
            }
        }
        /* once a second: how many RC frames arrived = frames per second (should be near your packet rate) */
        int64_t now = esp_timer_get_time();
        if (now - window_start >= 1000000) {
            uint16_t hz = (uint16_t)((int64_t)rc_in_window * 1000000 / (now - window_start));
            portENTER_CRITICAL(&s_rc_lock);
            s_rc.frame_rate_hz = hz;
            portEXIT_CRITICAL(&s_rc_lock);
            rc_in_window = 0;
            window_start = now;
        }
    }
}

/* ======================= 2. TELEMETRY BACK TO THE RADIO ======================= */
static void send_telemetry(const vcu_sensor_data_t *s)
{
    uint16_t decivolts = (s->valid & SENSOR_VALID_BATT_VOLTAGE) ? (uint16_t)(s->battery_voltage_mv / 100) : 0;
    int32_t ma = (s->valid & SENSOR_VALID_BATT_CURRENT) ? s->battery_current_ma : 0;
    if (ma < 0) {
        ma = 0;                                  /* the radio's battery frame cannot show negative current */
    }
    uint16_t deciamps = (uint16_t)(ma / 100);

    /* TODO: rough percent from voltage only. A LiPo's voltage curve is not a straight line, so this is crude. */
    int32_t pct = 0;
    if (s->valid & SENSOR_VALID_BATT_VOLTAGE) {
        pct = ((int32_t)s->battery_voltage_mv - MIN_BATTERY_VOLTS_MV) * 100 / (BATTERY_FULL_MV - MIN_BATTERY_VOLTS_MV);
        if (pct < 0)   pct = 0;
        if (pct > 100) pct = 100;
    }
    uint32_t mah_used = 0;                       /* TODO: needs current integrated over time */

    uint8_t frame[CRSF_MAX_FRAME_LEN];
    size_t n = crsf_build_battery(frame, decivolts, deciamps, mah_used, (uint8_t)pct);
    uart_write_bytes(CRSF_UART_NUM, frame, n);
}

/* ======================= 3. SERIAL STATUS DISPLAY ======================= */
/* Prints a whole number with a decimal point from an integer, e.g. (312, 10, 1) prints "31.2".
 * value = the integer, divisor = 10 / 100 / 1000, decimals = how many digits after the point. */
static void print_scaled(int32_t value, int32_t divisor, int decimals)
{
    const char *sign = (value < 0) ? "-" : "";
    int32_t a = abs(value);
    printf("%s%" PRId32 ".%0*" PRId32, sign, a / divisor, decimals, a % divisor);
}

static void print_flags(uint16_t flags, const char *const names[], int count)
{
    if (flags == 0) {
        printf("none");
        return;
    }
    for (int i = 0; i < count; i++) {
        if (flags & (1u << i)) {
            printf("%s ", names[i]);
        }
    }
}

static const char *state_name(vcu_state_t s)
{
    switch (s) {
    case VCU_STATE_INIT:          return "INIT";
    case VCU_STATE_NO_LINK:       return "NO_LINK";
    case VCU_STATE_DISARMED:      return "DISARMED";
    case VCU_STATE_ARMED:         return "ARMED";
    case VCU_STATE_FAULT_BRAKING: return "FAULT_BRAKING";
    case VCU_STATE_FAULT_LATCHED: return "FAULT_LATCHED";
    default:                      return "?";
    }
}

//Should output all sensor values, and warnings with how close they are to fault condition, 
//and faults. If a fault occurs, the value of the fault condition should be clear
//and the car should be unable to move because VCU is making it brake (non-VCU fault),
//or the shutdown button or watchdog triggered (possible VCU communication loss).
//I think this would be final function in the loop and should probably display for the user between 1-2 seconds
//The data that would be displayed here perhaps can be broadcast over wifi or saved to a uSD for when 
//the car is live since this function is only for laptop testing. 
/* (MOVED here from vcu_control.h and renamed print_status; it is now a plain printing function that only READS
 * the data it is given. TODO: "how close warnings are to the fault level" is not shown yet; add it once the limit
 * logic exists. TODO: WiFi / microSD output can reuse the same data structs.) */
static void print_status(const vcu_rc_input_t *rc, const vcu_sensor_data_t *s,
                         const vcu_status_t *st, const fan_state_t *fan)
{
    printf("\n------------------------- VCU status -------------------------\n");
    printf("state: %s | link: %s (%u Hz, LQ %u%%, RSSI -%u dBm)\n", state_name(st->state),
           rc->link_ok ? "OK" : "LOST", (unsigned)rc->frame_rate_hz, (unsigned)rc->link_quality_pct,
           (unsigned)rc->rssi_neg_dbm);
    printf("sticks (us): steering %u | throttle %u | arm switch %u\n", (unsigned)rc->ch_us[CH_STEERING],
           (unsigned)rc->ch_us[CH_THROTTLE], (unsigned)rc->ch_us[CH_ARM]);

    printf("speed: ");
    if (s->valid & SENSOR_VALID_SPEED) { print_scaled(s->speed_cm_s, 100, 2); printf(" m/s"); } else { printf("n/a"); }
    printf(" | distance: ");
    if (s->valid & SENSOR_VALID_DISTANCE) { printf("%u mm", (unsigned)s->distance_mm); } else { printf("n/a"); }
    printf("\n");

    printf("battery: ");
    if (s->valid & SENSOR_VALID_BATT_VOLTAGE) { print_scaled(s->battery_voltage_mv, 1000, 3); printf(" V"); } else { printf("n/a V"); }
    printf(" | ");
    if (s->valid & SENSOR_VALID_BATT_CURRENT) { print_scaled(s->battery_current_ma, 1000, 2); printf(" A"); } else { printf("n/a A"); }
    printf(" | temps ");
    if (s->valid & SENSOR_VALID_BATT_TEMP) {
        print_scaled(s->battery_temp_dc[0], 10, 1); printf(" / "); print_scaled(s->battery_temp_dc[1], 10, 1); printf(" C");
    } else { printf("n/a"); }
    printf("\n");

    printf("motor temp: ");
    if (s->valid & SENSOR_VALID_MOTOR_TEMP) { print_scaled(s->motor_temp_dc, 10, 1); printf(" C"); } else { printf("n/a"); }
    printf(" | fan: ");
    print_scaled(fan->duty_permille, 10, 1);
    printf(" %%\n");

    printf("commands: ESC %u us | servo %u us | fault line %s\n", (unsigned)st->esc_us_cmd,
           (unsigned)st->servo_us_cmd, st->fault_line_on ? "ON (cut power)" : "off");
    printf("warnings: ");
    print_flags(st->warnings, WARNING_NAMES, sizeof(WARNING_NAMES) / sizeof(WARNING_NAMES[0]));
    printf("\nfaults:   ");
    print_flags(st->faults, FAULT_NAMES, sizeof(FAULT_NAMES) / sizeof(FAULT_NAMES[0]));
    printf(" | latched since power-up: ");
    print_flags(st->faults_latched, FAULT_NAMES, sizeof(FAULT_NAMES) / sizeof(FAULT_NAMES[0]));
    printf("\n");
}

/* ======================= 4. THE MAIN LOOP ======================= */
static void vcu_task(void *arg)
{
    (void)arg;
    vcu_sensor_data_t sensors = {0};
    vcu_status_t status = { .state = VCU_STATE_INIT };
    fan_state_t fan = {0};
    int64_t last_print_us = 0;
    int64_t last_telemetry_us = 0;
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        int64_t now_us = esp_timer_get_time();

        /* 1. latest radio data and "is the link alive?" */
        vcu_rc_input_t rc = rc_snapshot(now_us);

        /* 2. read every sensor into one struct */
        vcu_read_all_sensors(&sensors);

        /* 3. decide which faults and warnings are active (this only decides; it moves nothing) */
        status.faults = check_faults(&sensors);
        status.warnings = check_warnings(&sensors);

        /* 4. state machine: NO_LINK / DISARMED / ARMED / FAULT_BRAKING / FAULT_LATCHED */
        vcu_state_update(&status, &rc, now_us);

        /* 5. do what the state requires: ESC, steering, fault line, sounds */
        vcu_apply_outputs(&status, &rc);

        /* 6. motor fan follows the motor temperature */
        adjust_motor_fan(&fan, &sensors, status.esc_us_cmd);

        /* 7. "I am alive" pulse for the external watchdog. Only here, so a frozen loop stops it. */
        watchdog_kick();

        /* 8. slower jobs, on timers */
        if (now_us - last_print_us >= (int64_t)STATUS_PRINT_PERIOD_MS * 1000) {
            last_print_us = now_us;
            print_status(&rc, &sensors, &status, &fan);
        }
        if (now_us - last_telemetry_us >= (int64_t)TELEMETRY_PERIOD_MS * 1000) {
            last_telemetry_us = now_us;
            send_telemetry(&sensors);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(VCU_LOOP_PERIOD_MS));   /* fixed 100 Hz */
    }
}

/* ======================= 5. STARTUP ======================= */
void app_main(void)
{
    for (int i = 0; i < VCU_RC_CHANNELS; i++) {
        s_rc.ch_us[i] = RC_US_MID;               /* safe defaults before the first frame arrives */
    }
    vcu_init();                                  /* pins, ADC, PWM (ESC neutral), I2C/ToF, speaker, fault line */
    sound_play(SOUND_STARTUP);
    crsf_uart_init();

    xTaskCreate(crsf_rx_task, "crsf_rx", 4096, NULL, 10, NULL);   /* higher priority: never miss UART bytes */
    xTaskCreate(vcu_task, "vcu", 8192, NULL, 9, NULL);
}
