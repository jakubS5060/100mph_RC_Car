# vcu_firmware - structure (headers + main.c done; the .c function files come next)

| File | Status | Purpose |
|---|---|---|
| main/crsf.c, crsf.h | done, tested | CRSF protocol (unchanged from crsf_rx_test) |
| main/vcu_config.h | done (values are placeholders) | every pin, limit, timing, channel number |
| main/vcu_types.h | done | structs and enums shared by all files |
| main/vcu_control.h | done | the VCU's own function list |
| main/tof_sensor.h | done | ToF distance sensor interface |
| main/pwm_out.h | done | ESC, servo, fan, buzzer outputs |
| main/main.c | done | startup, CRSF receive task, main loop, serial status display, telemetry |
| main/vcu_control.c | TODO | implements vcu_control.h |
| main/tof_sensor.c | TODO | implements tof_sensor.h |
| main/pwm_out.c | TODO | implements pwm_out.h |

The project will not link until the three TODO files exist. Add each to main/CMakeLists.txt as you create it.
