#!/bin/sh
# Compiles the REAL vcu_control.c on your PC with stand-in ESP-IDF headers (stubs/) and runs scripted scenarios:
# stick mapping, arming rules, link loss, collision assist, fault debounce, FAULT_BRAKING -> LATCHED, fan, warnings.
# Needs only gcc. Run it from this folder after any change to vcu_control.c or the thresholds in vcu_config.h.
set -e
cd "$(dirname "$0")"
gcc -Wall -Wextra -g -I stubs -I ../vcu_firmware/main -o vcu_logic_test test.c stubs.c ../vcu_firmware/main/vcu_control.c -lm
./vcu_logic_test
