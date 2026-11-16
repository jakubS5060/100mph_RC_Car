#!/usr/bin/env python3
"""
crsf_reader.py - read and decode CRSF frames from an ExpressLRS receiver.

PURPOSE
    Step 2 of bring-up: prove the receiver is bound to your radio and see exactly
    what bytes it outputs, BEFORE any microcontroller code exists. The laptop plays
    the role the car MCU will play later.

WIRING (3.3 V USB-UART adapter, NOT 5 V logic)
    receiver TX pad -> adapter RXD     (receiver sends CRSF frames to the laptop)
    receiver RX pad -> adapter TXD     (only needed for --send-battery)
    receiver GND    -> adapter GND     (required)
    receiver 5 V    -> adapter 5 V     (or any clean 5 V supply)

USAGE
    pip install pyserial
    python crsf_reader.py --port COM5                 # Windows
    python crsf_reader.py --port /dev/ttyUSB0         # Linux
    python crsf_reader.py --port COM5 --send-battery  # also send fake battery telemetry
    python crsf_reader.py --port COM5 --hexdump       # raw bytes (for comparing with the analyzer)
    python crsf_reader.py --selftest                  # no hardware needed

CRSF FRAME LAYOUT
    [sync][len][type][payload ...][crc8]
    sync : 0xC8 on a receiver's output (0xEE / 0xEA appear on handset<->module links)
    len  : number of bytes AFTER this byte = len(payload) + 2 (type and crc count)
    crc8 : polynomial 0xD5, computed over type + payload
"""
import argparse
import struct
import sys
import time

CRSF_BAUD = 420000                      # ELRS receivers default to 420000 baud, 8N1
SYNC_BYTES = (0xC8, 0xEE, 0xEA)         # valid first bytes of a frame
TYPE_BATTERY = 0x08                     # battery sensor telemetry (car -> receiver -> radio)
TYPE_LINK_STATS = 0x14                  # RSSI / link quality, sent by the receiver itself
TYPE_RC_CHANNELS = 0x16                 # the stick/switch values (what the car MCU acts on)
MAX_LEN = 62                            # a whole frame is at most 64 bytes
CH_MID = 992                            # channel value that corresponds to 1500 us


def crc8(data: bytes) -> int:
    """CRC-8 with polynomial 0xD5 (bitwise version; fast enough for this use)."""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def unpack_channels(payload: bytes):
    """22 payload bytes -> 16 channel values (11 bits each, least-significant bit first).
    Raw values run 172..1811 with 992 at center."""
    bits, nbits, channels = 0, 0, []    #bits are bits to add, nbits are 
    for byte in payload:
        bits |= byte << nbits           # append 8 new bits above the bits we still hold
        nbits += 8
        while nbits >= 11 and len(channels) < 16:
            channels.append(bits & 0x7FF)   # take the lowest 11 bits as one channel
            bits >>= 11
            nbits -= 11
    return channels


def pack_channels(channels) -> bytes:
    """Inverse of unpack_channels. Your CONTROLLER MCU will need this to talk to the TX module."""
    bits, nbits, out = 0, 0, bytearray()
    for ch in channels:
        bits |= (ch & 0x7FF) << nbits
        nbits += 11
        while nbits >= 8:
            out.append(bits & 0xFF)
            bits >>= 8
            nbits -= 8
    return bytes(out)


def ch_to_us(value: int) -> int:
    """Raw channel value -> servo-style pulse width in microseconds (172->~988, 992->1500, 1811->~2012)."""
    return 1500 + int((value - CH_MID) * 5 / 8)   # int() truncates toward zero, same as the C code


def decode_link_stats(payload: bytes):
    """Link statistics frame (10 bytes). RSSI values are sent as dBm * -1."""
    (ul_rssi1, ul_rssi2, ul_lq, ul_snr, ant, rf_mode,
     tx_power, dl_rssi, dl_lq, dl_snr) = struct.unpack("<BBBbBBBBBb", payload[:10])
    return {"rssi_dbm": -ul_rssi1, "lq": ul_lq, "snr": ul_snr,
            "rf_mode": rf_mode, "tx_power_idx": tx_power,
            "dl_rssi_dbm": -dl_rssi, "dl_lq": dl_lq}


def build_frame(sync: int, ftype: int, payload: bytes) -> bytes:
    """Wrap a payload into a complete CRSF frame (adds sync, length and CRC)."""
    body = bytes([ftype]) + payload
    return bytes([sync, len(payload) + 2]) + body + bytes([crc8(body)])


def build_battery(volts: float, amps: float, mah: int, percent: int) -> bytes:
    """Battery telemetry frame. Voltage/current are sent in units of 0.1 V / 0.1 A,
    big-endian; capacity is a 24-bit mAh count; then remaining percent."""
    payload = struct.pack(">HH", int(volts * 10), int(amps * 10))
    payload += (mah & 0xFFFFFF).to_bytes(3, "big") + bytes([percent])
    return build_frame(0xC8, TYPE_BATTERY, payload)   # car/FC -> receiver uses sync 0xC8


class Parser:
    """Pulls complete, CRC-valid frames out of a raw byte stream.
    It re-synchronises on garbage, so it also works if you start mid-frame."""

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.skipped_bytes = 0

    def feed(self, data: bytes):
        self.buf += data
        while True:
            # 1) hunt for a sync byte; anything before it is garbage
            start = next((i for i, b in enumerate(self.buf) if b in SYNC_BYTES), None)
            if start is None:
                self.skipped_bytes += len(self.buf)
                self.buf.clear()
                return
            if start:
                self.skipped_bytes += start
                del self.buf[:start]
            # 2) need the length byte, and it must be plausible
            if len(self.buf) < 2:
                return
            length = self.buf[1]
            if length < 2 or length > MAX_LEN:
                del self.buf[0]
                self.skipped_bytes += 1
                continue
            # 3) wait for the whole frame, then check the CRC
            total = length + 2
            if len(self.buf) < total:
                return
            frame = bytes(self.buf[:total])
            if crc8(frame[2:total - 1]) == frame[total - 1]:
                del self.buf[:total]
                yield frame[0], frame[2], frame[3:total - 1]    # sync, type, payload
            else:
                self.crc_errors += 1
                del self.buf[0]         # this "sync" was a false alarm; rescan from the next byte


def selftest():
    """Checks the parser/packer with synthetic frames. No hardware needed."""
    chans = [CH_MID] * 16
    chans[2], chans[4] = 172, 1811
    assert unpack_channels(pack_channels(chans)) == chans, "pack/unpack mismatch"
    frame = build_frame(0xC8, TYPE_RC_CHANNELS, pack_channels(chans))
    assert len(frame) == 26, "RC frame should be 26 bytes"
    parser = Parser()
    # garbage + half a frame first, then the rest plus a second whole frame
    assert not list(parser.feed(b"\x00\x55" + frame[:10]))
    got = list(parser.feed(frame[10:] + frame))
    assert len(got) == 2 and unpack_channels(got[0][2]) == chans
    # a corrupted CRC must be rejected
    bad = bytearray(frame)
    bad[-1] ^= 0xFF
    assert not list(Parser().feed(bytes(bad)))
    print("RC frame :", frame.hex(" "))
    print("battery  :", build_battery(7.4, 1.2, 500, 80).hex(" "))
    print("selftest OK")


def run_live(args):
    import serial                       # pip install pyserial
    ser = serial.Serial(args.port, args.baud, timeout=0.02)
    ser.reset_input_buffer()
    parser = Parser()
    channels, stats = [CH_MID] * 16, {}
    rc_count, window_start, rc_hz = 0, time.time(), 0.0
    last_print = last_tx = 0.0
    while True:
        data = ser.read(256)
        if args.hexdump:
            if data:
                print(data.hex(" "))
            continue
        for sync, ftype, payload in parser.feed(data):
            if ftype == TYPE_RC_CHANNELS and len(payload) >= 22:
                channels = unpack_channels(payload[:22])
                rc_count += 1
            elif ftype == TYPE_LINK_STATS and len(payload) >= 10:
                stats = decode_link_stats(payload)
        now = time.time()
        if now - window_start >= 1.0:           # RC frame rate should match your ELRS packet rate
            rc_hz, rc_count, window_start = rc_count / (now - window_start), 0, now
        if args.send_battery and now - last_tx >= 0.5:
            ser.write(build_battery(7.4, 1.2, 500, 80))   # fake values: proves the return path works
            last_tx = now
        if now - last_print >= 0.2:
            chs = " ".join(f"{ch_to_us(c):4d}" for c in channels[:8])
            line = (f"RC {rc_hz:5.0f} Hz | crc_err {parser.crc_errors} | CH1-8 us: {chs} | "
                    f"LQ {stats.get('lq', '-')}% RSSI {stats.get('rssi_dbm', '-')} dBm")
            sys.stdout.write("\r" + line.ljust(120))
            sys.stdout.flush()
            last_print = now


def main():
    ap = argparse.ArgumentParser(description="Decode CRSF frames from an ELRS receiver")
    ap.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=CRSF_BAUD)
    ap.add_argument("--send-battery", action="store_true", help="send fake battery telemetry to the receiver")
    ap.add_argument("--hexdump", action="store_true", help="print raw bytes instead of decoding")
    ap.add_argument("--selftest", action="store_true", help="run built-in tests (no hardware)")
    args = ap.parse_args()
    if args.selftest:
        selftest()
    elif args.port:
        run_live(args)
    else:
        ap.error("give --port (or --selftest)")


if __name__ == "__main__":
    main()
