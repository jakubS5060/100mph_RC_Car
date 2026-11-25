#!/usr/bin/env python3
"""
baud_scan.py - find which serial speed makes the receiver's output decode as valid CRSF.

WHY: if crsf_reader_v2.py shows "RC 0 Hz" with a rising crc_err count, bytes ARE arriving but they do not
decode as CRSF. The usual reasons are a baud-rate mismatch (receiver setting, or an adapter that cannot
produce the exact speed) or a different serial protocol. This script listens at several baud rates for a
second or two each and counts how many CRC-valid CRSF frames it sees at each one.

USAGE (radio ON and bound to the receiver, wiring as in crsf_reader_v2.py):
    .venv\\Scripts\\python.exe baud_scan.py --port COM7
    .venv\\Scripts\\python.exe baud_scan.py --port COM7 --seconds 3 --bauds 420000,400000,115200

Keep this file in the same folder as crsf_reader_v2.py (it imports the Parser from there).
"""
import argparse
import time

import serial                                    # pip install pyserial
from crsf_reader_v2 import Parser, TYPE_RC_CHANNELS, TYPE_LINK_STATS

# 420000 is the ELRS default; 416666 is the nominal CRSF spec value; 400000 is used by some firmware;
# 115200 is a common "custom" baud for Arduino-style hosts; the rest are common adapter speeds.
DEFAULT_BAUDS = [420000, 416666, 400000, 460800, 500000, 921600, 115200, 230400, 250000, 1000000, 2000000]


def scan_one(ser, baud, seconds):
    """Listen at one baud rate. Return (bytes, valid_frames, rc_frames, linkstat_frames, crc_errors)."""
    ser.baudrate = baud                  # pyserial can change the speed of an already-open port
    ser.reset_input_buffer()             # throw away bytes received at the previous speed
    parser = Parser()                    # Parse frames like normal from main crsf preader script
    n_bytes = valid = rc = linkstats = 0  
    end = time.time() + seconds          #Time finished parsing
    while time.time() < end:             
        data = ser.read(256)  #8 bits per
        n_bytes += len(data)  #how many bytes counted
        for _sync, ftype, _payload in parser.feed(data):
            valid += 1                   # a frame that passed the CRC check = real CRSF
            if ftype == TYPE_RC_CHANNELS: #see how many of each type of frame gets passed normally
                rc += 1
            elif ftype == TYPE_LINK_STATS:
                linkstats += 1
    return n_bytes, valid, rc, linkstats, parser.crc_errors


def run_scan(ser, bauds, seconds):
    print(f"{'baud':>9} | {'bytes':>7} | {'valid':>6} | {'RC':>5} | {'linkstat':>8} | {'crc_err':>7}")
    results = []
    for baud in bauds:
        try:
            row = scan_one(ser, baud, seconds)   #See if a certain rate returns data
        except (serial.SerialException, ValueError, OSError) as exc:
            print(f"{baud:>9} | adapter/driver rejected this speed ({exc})")
            continue
        results.append((baud, row))
        print(f"{baud:>9} | {row[0]:>7} | {row[1]:>6} | {row[2]:>5} | {row[3]:>8} | {row[4]:>7}")
    return results


def summarize(results):
    best_baud, best_row = max(results, key=lambda r: r[1][1], default=(None, (0, 0, 0, 0, 0))) #See what best rate is
    if best_baud is not None and best_row[1] >= 10:
        print(f"\nValid CRSF found at {best_baud} baud ({best_row[1]} frames). "
              f"Run: crsf_reader_v2.py --port <PORT> --baud {best_baud}")
    elif all(r[1][0] == 0 for r in results):  #Something is happening, but need to fix something
        print("\nNo bytes at all: check wiring (receiver TX -> adapter RX), ground, receiver power, adapter drivers.")
    else: #Cooked in this scenario
        print("\nBytes arrive but nothing decodes as CRSF at any speed tried. Next suspects: the receiver's serial "
              "protocol is not plain CRSF (SBUS / inverted), the adapter cannot generate the speed accurately, "
              "or the signal is not the receiver's UART output. Check the receiver web UI settings, try a "
              "different adapter (or the ESP32 itself), or look at the line with the logic analyzer.")


def main():
    ap = argparse.ArgumentParser(description="Find the baud rate at which the receiver output decodes as CRSF")
    ap.add_argument("--port", required=True, help="serial port, e.g. COM7")
    ap.add_argument("--seconds", type=float, default=1.5, help="listening time per baud rate")
    ap.add_argument("--bauds", help="comma-separated list to try instead of the default list")
    args = ap.parse_args()
    bauds = [int(b) for b in args.bauds.split(",")] if args.bauds else DEFAULT_BAUDS
    ser = serial.Serial(args.port, bauds[0], timeout=0.02)
    try:
        summarize(run_scan(ser, bauds, args.seconds))
    finally:
        ser.close()


if __name__ == "__main__":
    main()
