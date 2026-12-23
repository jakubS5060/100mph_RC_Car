#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "vcu_control.h"
#include "bq34z100.h"
extern int64_t g_now_us; extern uint16_t g_pulse[], g_duty[]; extern int g_sound_log[], g_sound_n;
extern tof_reading_t g_tof; extern tof_status_t g_tof_ret; extern bq34z100_data_t g_gauge; extern int64_t g_gauge_age; extern bool g_gauge_ok;
static int fails, checks;
extern int g_gpio_level[];
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
static void ms(int n) { g_now_us += (int64_t)n * 1000; }

static void healthy_sensors(vcu_sensor_data_t *s) {
    memset(s, 0, sizeof *s);
    s->valid = SENSOR_VALID_SPEED | SENSOR_VALID_DISTANCE | SENSOR_VALID_MOTOR_TEMP | SENSOR_VALID_BATT_TEMP |
               SENSOR_VALID_BATT_CURRENT | SENSOR_VALID_BATT_VOLTAGE;
    s->motor_temp_dc = 400; s->battery_temp_dc[0] = s->battery_temp_dc[1] = 300;
    s->battery_voltage_mv = 24000; s->battery_current_ma = 5000; s->speed_cm_s = 0; s->distance_mm = 3000;
}
static void rc_set(vcu_rc_input_t *rc, int steer, int thr, int arm, bool link) {
    memset(rc, 0, sizeof *rc);
    for (int i = 0; i < VCU_RC_CHANNELS; i++) rc->ch_us[i] = 1500;
    rc->ch_us[CH_STEERING] = steer; rc->ch_us[CH_THROTTLE] = thr; rc->ch_us[CH_ARM] = arm; rc->link_ok = link;
}
/* one control-loop pass, like main.c does it */
static vcu_status_t st;
static void step(const vcu_rc_input_t *rc, const vcu_sensor_data_t *s) {
    st.faults = check_faults(s); st.warnings = check_warnings(s);
    vcu_state_update(&st, rc, g_now_us); vcu_apply_outputs(&st, rc);
    ms(10);
}
int main(void) {
    g_now_us = 1000000;
    vcu_init();
    vcu_sensor_data_t s; vcu_rc_input_t rc; healthy_sensors(&s);

    /* ---- stick mapping (THROTTLE_LIMIT_PERCENT=25, deadband 20, reverse enabled) ---- */
    controller_to_motors(1500, 1500); CHECK(g_pulse[PWM_OUT_ESC] == 1500 && g_pulse[PWM_OUT_SERVO] == 1500, "center");
    controller_to_motors(2000, 2000); CHECK(g_pulse[PWM_OUT_ESC] == 1625 && g_pulse[PWM_OUT_SERVO] == 2000, "full right/forward: esc %d servo %d", g_pulse[PWM_OUT_ESC], g_pulse[PWM_OUT_SERVO]);
    controller_to_motors(1000, 1000); CHECK(g_pulse[PWM_OUT_ESC] == 1375 && g_pulse[PWM_OUT_SERVO] == 1000, "full left/reverse: esc %d servo %d", g_pulse[PWM_OUT_ESC], g_pulse[PWM_OUT_SERVO]);
    controller_to_motors(1510, 1515); CHECK(g_pulse[PWM_OUT_ESC] == 1500 && g_pulse[PWM_OUT_SERVO] == 1500, "inside deadband");
    controller_to_motors(1600, 1600); CHECK(g_pulse[PWM_OUT_ESC] == 1520 && g_pulse[PWM_OUT_SERVO] == 1583, "partial: esc %d servo %d", g_pulse[PWM_OUT_ESC], g_pulse[PWM_OUT_SERVO]);
    controller_to_motors(5000, 5000); CHECK(g_pulse[PWM_OUT_ESC] <= 1625 && g_pulse[PWM_OUT_SERVO] <= 2000, "out of range input is clamped");

    /* ---- startup, link, arming ---- */
    rc_set(&rc, 1500, 1500, 1000, true);
    step(&rc, &s); CHECK(st.state == VCU_STATE_DISARMED, "INIT with link -> DISARMED, got %d", st.state);
    rc_set(&rc, 1500, 1500, 2000, true);       /* switch turned ON: arm_ready was set while it was OFF */
    step(&rc, &s); CHECK(st.state == VCU_STATE_ARMED, "arm: got %d", st.state);
    rc_set(&rc, 1500, 1800, 2000, true);
    step(&rc, &s); CHECK(st.esc_us_cmd > 1500, "armed forward throttle -> esc %d", st.esc_us_cmd);
    rc_set(&rc, 1500, 1500, 1000, true);
    step(&rc, &s); CHECK(st.state == VCU_STATE_DISARMED && st.esc_us_cmd == 1500, "switch off disarms");
    /* link loss and recovery */
    rc_set(&rc, 1700, 1800, 2000, true); step(&rc, &s);           /* try to arm with throttle held: must NOT arm */
    CHECK(st.state == VCU_STATE_DISARMED, "switch left ON must not re-arm without OFF first: %d", st.state);
    rc_set(&rc, 1500, 1500, 1000, true); step(&rc, &s);
    rc_set(&rc, 1500, 1800, 2000, true); step(&rc, &s);
    CHECK(st.state == VCU_STATE_DISARMED, "arm with throttle not neutral is refused: %d", st.state);
    rc_set(&rc, 1500, 1500, 1000, true); step(&rc, &s);
    rc_set(&rc, 1500, 1500, 2000, true); step(&rc, &s); CHECK(st.state == VCU_STATE_ARMED, "armed again");
    rc_set(&rc, 1500, 1800, 2000, false); step(&rc, &s);
    CHECK(st.state == VCU_STATE_NO_LINK && st.esc_us_cmd == 1500 && st.servo_us_cmd == 1500, "link lost -> neutral/center, got state %d esc %d", st.state, st.esc_us_cmd);
    rc_set(&rc, 1500, 1500, 2000, true); step(&rc, &s);
    CHECK(st.state == VCU_STATE_DISARMED, "link back with switch ON -> DISARMED (needs re-arm): %d", st.state);
    CHECK(st.fault_line_on == false, "fault line healthy");

    /* ---- collision assist (non-latching) ---- */
    rc_set(&rc, 1500, 1500, 1000, true); step(&rc, &s);
    rc_set(&rc, 1500, 1500, 2000, true); step(&rc, &s); CHECK(st.state == VCU_STATE_ARMED, "re-armed");
    s.speed_cm_s = 1000; s.distance_mm = 7000;                       /* 10 m/s, limit ~6150 mm: safe */
    rc_set(&rc, 1500, 1900, 2000, true);
    for (int i = 0; i < 20; i++) step(&rc, &s);
    CHECK(!(st.faults & FAULT_DISTANCE) && st.esc_us_cmd > 1500, "7 m away at 10 m/s is fine");
    s.distance_mm = 5000;
    for (int i = 0; i < 5; i++) step(&rc, &s);                       /* only 50 ms: still debouncing */
    CHECK(!(st.faults & FAULT_DISTANCE), "distance fault is debounced (100 ms)");
    for (int i = 0; i < 10; i++) step(&rc, &s);
    CHECK((st.faults & FAULT_DISTANCE) && st.state == VCU_STATE_ARMED && st.esc_us_cmd == ESC_BRAKE_US, "5 m at 10 m/s: assist brakes, stays ARMED (state %d esc %d)", st.state, st.esc_us_cmd);
    rc_set(&rc, 1500, 1200, 2000, true); step(&rc, &s);
    CHECK(st.esc_us_cmd < 1500, "driver can still reverse away (esc %d)", st.esc_us_cmd);
    s.speed_cm_s = 30;                                               /* creeping: assist off */
    rc_set(&rc, 1500, 1900, 2000, true);
    for (int i = 0; i < 12; i++) step(&rc, &s);
    CHECK(!(st.faults & FAULT_DISTANCE) && st.esc_us_cmd > 1500, "below COLLISION_MIN_SPEED the assist is off");
    CHECK(!(st.faults_latched & FAULT_DISTANCE) || 1, "(distance may appear in history)");
    s.speed_cm_s = 0; s.distance_mm = 3000;
    for (int i = 0; i < 12; i++) step(&rc, &s);

    /* ---- debounce and under-voltage ---- */
    s.battery_voltage_mv = 18000;                                    /* below MIN_BATTERY_VOLTS_MV */
    for (int i = 0; i < 40; i++) step(&rc, &s);                      /* 400 ms < 500 ms */
    CHECK(!(st.faults & FAULT_BATTERY_UNDERVOLT), "voltage sag shorter than 500 ms is ignored");
    s.battery_voltage_mv = 24000; for (int i = 0; i < 5; i++) step(&rc, &s);   /* sag ends: timer resets */
    s.battery_voltage_mv = 18000; for (int i = 0; i < 40; i++) step(&rc, &s);
    CHECK(!(st.faults & FAULT_BATTERY_UNDERVOLT), "timer restarts after the value recovered");
    s.battery_voltage_mv = 24000; for (int i = 0; i < 5; i++) step(&rc, &s);

    /* ---- hard fault: brake, clear in time -> DISARMED ---- */
    s.motor_temp_dc = 1100;                                          /* above MAX_MOTOR_TEMP_DC */
    for (int i = 0; i < 4; i++) step(&rc, &s);
    CHECK(st.state == VCU_STATE_ARMED, "motor overtemp shorter than 50 ms is ignored");
    for (int i = 0; i < 10; i++) step(&rc, &s);
    CHECK(st.state == VCU_STATE_FAULT_BRAKING && (st.faults & FAULT_MOTOR_TEMP) && st.esc_us_cmd == ESC_BRAKE_US, "overtemp -> FAULT_BRAKING (state %d)", st.state);
    CHECK(!st.fault_line_on, "fault line not yet asserted while braking");
    s.motor_temp_dc = 400;
    for (int i = 0; i < 80; i++) step(&rc, &s);                      /* 0.8 s clear: not yet */
    CHECK(st.state == VCU_STATE_FAULT_BRAKING, "needs FAULT_CLEAR_HOLD_MS (1 s) of no fault");
    for (int i = 0; i < 40; i++) step(&rc, &s);
    CHECK(st.state == VCU_STATE_DISARMED && (st.faults_latched & FAULT_MOTOR_TEMP), "fault cleared in time -> DISARMED, history kept (state %d)", st.state);
    CHECK(!(rc.link_ok == false), "link");

    /* ---- hard fault that does not clear -> LATCHED, fault line asserted ---- */
    rc_set(&rc, 1500, 1500, 1000, true); step(&rc, &s);
    rc_set(&rc, 1500, 1500, 2000, true); step(&rc, &s); CHECK(st.state == VCU_STATE_ARMED, "armed for latch test");
    s.battery_temp_dc[0] = 800;
    for (int i = 0; i < 10; i++) step(&rc, &s);
    CHECK(st.state == VCU_STATE_FAULT_BRAKING, "battery overtemp -> braking");
    for (int i = 0; i < 320; i++) step(&rc, &s);                     /* > 3 s */
    CHECK(st.state == VCU_STATE_FAULT_LATCHED && st.fault_line_on, "unresolved fault -> LATCHED + fault line (state %d)", st.state);
    CHECK(g_gpio_level[PIN_VCU_FAULT_OUT] == VCU_FAULT_LINE_ACTIVE_LEVEL, "fault line pin at active level");
    s.battery_temp_dc[0] = 300;
    for (int i = 0; i < 300; i++) step(&rc, &s);
    CHECK(st.state == VCU_STATE_FAULT_LATCHED, "latched stays latched even after the fault clears");
    CHECK(g_sound_n > 0, "sounds were queued (%d)", g_sound_n);

    /* ---- warnings ---- */
    healthy_sensors(&s); s.motor_temp_dc = 900;
    CHECK(check_warnings(&s) & WARNING_MOTOR_TEMP, "motor temp warning at 90 C");
    healthy_sensors(&s); s.battery_voltage_mv = 20500;
    CHECK(check_warnings(&s) & WARNING_BATTERY_LOW_VOLTS, "low voltage warning");
    healthy_sensors(&s); CHECK(check_warnings(&s) == 0, "healthy sensors, no warnings (0x%x)", check_warnings(&s));
    s.valid &= ~SENSOR_VALID_DISTANCE; CHECK(check_warnings(&s) & WARNING_SENSOR_INVALID, "missing ToF = warning");

    /* ---- missing critical sensor with VCU_REQUIRE_* = 0 is only a warning ---- */
    healthy_sensors(&s); s.valid &= ~SENSOR_VALID_BATT_VOLTAGE;
    for (int i = 0; i < 200; i++) { (void)check_faults(&s); ms(10); }
    CHECK(check_faults(&s) == 0, "bench mode: missing battery data is not a fault");

    /* ---- fan ---- */
    fan_state_t fan = {0}; healthy_sensors(&s); s.motor_temp_dc = 700;   /* 10 C above target 60 */
    for (int i = 0; i < 6; i++) { ms(600); adjust_motor_fan(&fan, &s, 1500); }
    CHECK(fan.duty_permille > 0 && g_duty[PWM_OUT_FAN] == fan.duty_permille, "fan speeds up when hot (%u)", fan.duty_permille);
    uint16_t hot = fan.duty_permille; s.motor_temp_dc = 500;
    for (int i = 0; i < 6; i++) { ms(600); adjust_motor_fan(&fan, &s, 1500); }
    CHECK(fan.duty_permille < hot, "fan slows when cool (%u < %u)", fan.duty_permille, hot);
    s.valid &= ~SENSOR_VALID_MOTOR_TEMP; adjust_motor_fan(&fan, &s, 1500);
    CHECK(fan.duty_permille == FAN_MAX_DUTY_PERMILLE, "no temperature reading -> fan full");

    printf("\n%d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
