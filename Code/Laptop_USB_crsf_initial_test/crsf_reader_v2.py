#!/usr/bin/env python3
"""
crsf_reader.py - read and decode CRSF frames from an ExpressLRS receiver.

PURPOSE
    Test transmitter CRSF output on laptop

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
# >> NOTE: comments that start with "# >>" were added by Claude.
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
# >> These constants come from the CRSF protocol definition (the numbers are simply what the protocol's
# >> designers chose). "8N1" = 8 data bits, no parity, 1 stop bit: the standard way UART bytes are framed.


def crc8(data: bytes) -> int:
    """CRC-8 with polynomial 0xD5 (bitwise version; fast enough for this use)."""
    # >>   0xFF = 1111 1111  (eight 1s)   -> a "mask": "& 0xFF" keeps only the lowest 8 bits
    # >>   0x80 = 1000 0000  (only bit 7) -> "crc & 0x80" is non-zero only if the top bit of crc is 1
    # >>   0xD5 = 1101 0101               -> the CRC "polynomial": a fixed constant that the CRSF protocol
    # >>                                     specifies (it is the standard CRC-8/DVB-S2 value)
    crc = 0
    for byte in data:
        crc ^= byte     # >> XOR the next data byte into the running value
        for _ in range(8):  #byte is 8 bits
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF 
            #left bitshift crc then XOR with 0xD5, XOR with 0x80 only if the current crc and 0x80 are 1, otherwise only left bitshift crc,n AND with 0xFF
            # >> Python integers never overflow, so after "<< 1" the number can be 9 bits long, and
            # >> "& 0xFF" chops it back to 8 bits
            # >> This is binary long division. Each pass shifts the value one bit left; if the
            # >> bit that fell off the top was 1, XOR with 0xD5 (the "subtract the divisor" step). After all bits of
            # >> all bytes, what is left in crc is the remainder, i.e. the checksum.
            # >> EXAMPLE, top bit is 1:  crc = 1000 0001 (0x81) -> shift: 1 0000 0010 -> XOR 0xD5: 1 1101 0111
            # >>   -> & 0xFF: 1101 0111 (0xD7).    Top bit is 0: crc = 0100 0001 -> shift: 1000 0010, nothing else.
    return crc


def unpack_channels(payload: bytes):
    """22 payload bytes -> 16 channel values (11 bits each, least-significant bit first).
    Raw values run 172..1811 with 992 at center."""
    bits, nbits, channels = 0, 0, []    #bits are bits to add as a buffer, nbits are counting # of bits per buffer, channel is each set of added bits 
    # >> The packed data is one long stream of bits: 16 x 11 = 176 bits = 22 bytes exactly.
    for byte in payload:                #22 bytes in payload to go through
        bits |= byte << nbits           # append 8 new bits above the bits we still hold 
        #(left bitshift by n bits, |= makes each bit corresponding to the byte's bit 1 if the byte's bit is 1, just copying pretty much)
        nbits += 8  #Adds 8 bits to counter
        while nbits >= 11 and len(channels) < 16: #Will do this once 11 bits have been sent through, for a total of 16 channels
            channels.append(bits & 0x7FF)   # Take the lowest 11 bits as one channel
            # >> 0x7FF = 111 1111 1111 = eleven 1s = 2047.
            # >> It is a mask, "x & 0x7FF" keeps only the lowest 11 bits of x and zeroes the rest.
            # >> There are no separators in the data: the code just counts bits. 
            bits >>= 11 #Right bitshifts back over to start counting from bit 0 again
            nbits -= 11 #Moves bit counter to allign with bits again for next 11
            # >> TRACE: byte0 -> nbits=8 (<11, wait). byte1 -> 16: cut channel 0, 5 bits left. byte2 -> 13:
            # >> cut channel 1, 2 left. byte3 -> 10 (wait). byte4 -> 18: cut channel 2, 7 left. And so on.
    return channels


def pack_channels(channels) -> bytes:
    """Inverse of unpack_channels. VCU will need this to talk to TX module."""
    # >> Does the reverse of unpack_channels: 16 numbers of 11 bits in, 22 bytes out.
    bits, nbits, out = 0, 0, bytearray()
    # >> bits = holding buffer, nbits = how many valid bits it holds, out = the finished bytes
    for ch in channels:
        bits |= (ch & 0x7FF) << nbits
        # >> "ch & 0x7FF" keeps only 11 bits, so a too-large value can never spill into its neighbour channel.
        # >> "<< nbits" moves it above the bits already waiting; "|=" drops it in.
        nbits += 11
        while nbits >= 8:
            out.append(bits & 0xFF)     # >> take the lowest 8 bits as one finished byte
            bits >>= 8                  # >> remove them from the buffer
            nbits -= 8                  # >> the buffer now holds 8 fewer bits
    return bytes(out)


def ch_to_us(value: int) -> int:
    """Raw channel value -> servo-style pulse width in microseconds (172->~988, 992->1500, 1811->~2012)."""
    # >> The CRSF convention maps the nominal range 172..1811 onto 988..2012 us.
    # >> 992 is the middle of 172..1811 ((172+1811)/2 = 991.5), and it is defined to equal 1500 us.
    # >> Slope = (2012-988)/(1811-172) = 0.625 = 5/8, so  us = 1500 + (value - 992) * 5/8
    # >> (the same thing as 0.625 * value + 880, which is how some firmware writes it).
    return 1500 + int((value - CH_MID) * 5 / 8)   # >> int() chops off the decimals



def decode_link_stats(payload: bytes):
    """Link statistics frame (10 bytes). RSSI values are sent as dBm * -1.""" 
    # >> struct.unpack turns raw bytes into numbers. The format string "<BBBbBBBBBb" has one letter per byte:
    # >> "B" = unsigned byte (0..255), "b" = signed byte (-128..127, used for SNR which can be negative),
    # >> "<" = byte order (irrelevant for single bytes). payload[:10] = just the first 10 bytes.
    (ul_rssi1, ul_rssi2, ul_lq, ul_snr, ant, rf_mode,
     tx_power, dl_rssi, dl_lq, dl_snr) = struct.unpack("<BBBbBBBBBb", payload[:10])
    # >> ul = uplink (radio -> receiver), dl = downlink (receiver -> radio), lq = link quality in %.
    # >> RSSI is sent as a positive number (e.g. 45) meaning -45 dBm, so we negate it below.
    return {"rssi_dbm": -ul_rssi1, "lq": ul_lq, "snr": ul_snr,
            "rf_mode": rf_mode, "tx_power_idx": tx_power,
            "dl_rssi_dbm": -dl_rssi, "dl_lq": dl_lq}


def build_frame(sync: int, ftype: int, payload: bytes) -> bytes:
    """Wrap a payload into a complete CRSF frame (adds sync, length and CRC)."""
    body = bytes([ftype]) + payload
    # >> body = the type byte followed by the payload, the bytes the CRC is calculated over
    return bytes([sync, len(payload) + 2]) + body + bytes([crc8(body)])
    # >> result: [sync][length][type][payload...][crc]. The length counts type + payload + crc, hence "+ 2".


def build_battery(volts: float, amps: float, mah: int, percent: int) -> bytes:
    """Battery telemetry frame. Voltage/current are sent in units of 0.1 V / 0.1 A,
    big-endian; capacity is a 24-bit mAh count; then remaining percent."""
    payload = struct.pack(">HH", int(volts * 10), int(amps * 10))
    # >> ">HH" = two unsigned 16-bit numbers, "big-endian" (high byte first). 7.4 V * 10 = 74 = 0x004A.
    payload += (mah & 0xFFFFFF).to_bytes(3, "big") + bytes([percent])
    # >> mah & 0xFFFFFF keeps the lowest 24 bits (six hex F's = 24 ones); .to_bytes(3, "big") writes them
    # >> as 3 bytes. Then one more byte for the remaining percent.
    return build_frame(0xC8, TYPE_BATTERY, payload)   


class Parser:
    """Pulls complete, CRC-valid frames out of a raw byte stream.
    It re-synchronises on garbage, so it also works if you start mid-frame."""
    # >> UART is just a stream of bytes with no frame boundaries. Reads can return half a frame,
    # >> two and a half frames, or junk. The parser keeps unfinished bytes in self.buf between calls.

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.skipped_bytes = 0
        # >> buf = bytes received but not yet processed. crc_errors / skipped_bytes are just statistics.

    def feed(self, data: bytes):
        # >> "yield" below makes this function a GENERATOR: instead of returning one result it hands back
        # >> frames one at a time to the "for ... in parser.feed(data)" loop that calls it, then continues
        # >> where it left off. That is why the self-test wraps calls in list(...) to collect them all.
        self.buf += data
        while True:
            start = next((i for i, b in enumerate(self.buf) if b in SYNC_BYTES), None) #Searches for 0xC8, 0xEE, or 0xEA
            # the index i of the first byte b that is a sync byte, or None if there is none
            if start is None:
                self.skipped_bytes += len(self.buf)  #How many bytes were skipped 
                self.buf.clear()                     #Reset buf
                return
            if start:
                self.skipped_bytes += start          #Add sync byte to byte skipped counter
                del self.buf[:start]                 #Delete all in buf before that point
            if len(self.buf) < 2:  #Sync and length must be 2 bytes
                return
            length = self.buf[1]   #Length from length byte
            if length < 2 or length > MAX_LEN:  #If length is outside acceptable length (less than 2 or more than 62 bytes)
                del self.buf[0]   #Get rid of first buf val
                self.skipped_bytes += 1  
                continue
            total = length + 2   #Length of whole frame, add 2 for unincluded sync and length byte
            if len(self.buf) < total:  #Checks again to see if buf has all expected bytes, next feed() call adds more bytes to it.
                return
            frame = bytes(self.buf[:total]) 
            if crc8(frame[2:total - 1]) == frame[total - 1]:    #Does crc8 check from 2 to end of frame - 1 to see if the calculated val matches crc8 transmitted crc8 val
                del self.buf[:total]                            #Resets buf frame that was just used but not bytes after it
                yield frame[0], frame[2], frame[3:total - 1]    # sync, type, payload
            else:
                self.crc_errors += 1    #Add one to total crc errors
                del self.buf[0]         #Wrong sync byte, check again for next one


def selftest():
    """Checks the parser/packer with synthetic frames. No hardware needed."""
    chans = [CH_MID] * 16   
    # >> Makes a list of 16 copies of 992: all 16 channels at center, like sticks released.
    chans[2], chans[4] = 172, 1811 #changes 3rd and 5th index to 172 and 1811 (max and min channel vals)
    # >> They are set to the minimum and maximum so the test data is not all identical (identical data could
    # >> hide bit-shifting mistakes).
    assert unpack_channels(pack_channels(chans)) == chans, "pack/unpack mismatch"  #checks if doing pack then unpack changes anything
    frame = build_frame(0xC8, TYPE_RC_CHANNELS, pack_channels(chans))  #Makes frame with sync byte, type which is 16 channels, and the channels
    # >> The type is 0x16 ("RC channels"); the payload is the 22 packed bytes.
    assert len(frame) == 26, "RC frame should be 26 bytes"  #1 sync + 1 length + 1 type + 22 payload + 1 CRC = 26.
    parser = Parser()
    # garbage + half a frame first, then the rest plus a second whole frame
    # >> This imitates a real serial port, where bytes arrive in arbitrary chunks. First chunk: two junk bytes
    # >> (0x00, 0x55) + the first 10 bytes of the frame. Second chunk: the remaining 16 bytes of that frame +
    # >> a complete second frame. frame[:10] = first 10 bytes, frame[10:] = everything from byte 10 on.
    assert not list(parser.feed(b"\x00\x55" + frame[:10]))  
    # >> Expected: no complete frame yet, so list(...) is empty (not [] is True). The parser skips the junk and holds
    # >> the partial frame.
    got = list(parser.feed(frame[10:] + frame))  
    # >> The second chunk completes frame 1 and delivers frame 2, so we expect exactly 2 frames.
    assert len(got) == 2 and unpack_channels(got[0][2]) == chans
    # >> got[0] is (sync, type, payload); [2] is the payload. Its decoded channels must equal what we put in.
    # a corrupted CRC must be rejected
    bad = bytearray(frame)
    bad[-1] ^= 0xFF
    # >> bad[-1] is the LAST byte (the CRC). "^= 0xFF" XORs it with 1111 1111, flipping all 8 bits, so the
    # >> CRC is now definitely wrong. A fresh Parser must reject the frame.
    assert not list(Parser().feed(bytes(bad)))
    print("RC frame :", frame.hex(" "))
    print("battery  :", build_battery(7.4, 1.2, 500, 80).hex(" "))
    print("selftest OK")
    # >> From here to the end: if no assert failed, it prints the two example frames as hex (handy for comparing
    # >> with a logic analyzer) and "selftest OK". A failed assert prints "AssertionError" instead.


def run_live(args):
    import serial                       # pip install pyserial
    ser = serial.Serial(args.port, args.baud, timeout=0.02)  #actual program to run for CRSF
    # >> This opens the serial port. timeout=0.02 means ser.read() waits at most 20 ms for data before giving up.
    ser.reset_input_buffer()
    # >> throw away anything already waiting, so we start from fresh data
    parser = Parser()
    channels, stats = [CH_MID] * 16, {}
    # >> start with all channels centered and no link statistics yet ({} = empty dictionary)
    rc_count, window_start, rc_hz = 0, time.time(), 0.0
    # >> rc_count = RC frames seen in the current 1-second window, window_start = when the window began,
    # >> rc_hz = the last measured frames-per-second
    last_print = last_tx = 0.0
    # >> times of the last screen update and the last telemetry send (0.0 = "long ago", so the first one happens at once)
    while True:
        data = ser.read(256) 
        # >> read() returns whatever has arrived, up to 256 bytes, or less if the 20 ms timeout ends first. 256 is an
        # >> arbitrary "comfortable chunk": ELRS sends only about 6 to 13 thousand bytes per second, so reading 256 at a
        # >> time easily keeps up. A different number would work too.
        if args.hexdump:
            if data:
                print(data.hex(" "))
            continue
            # >> in --hexdump mode: print the raw bytes as hex and skip all decoding ("continue" = back to the top)
        for sync, ftype, payload in parser.feed(data):
            # >> the generator hands over one complete, CRC-valid frame at a time; each is a (sync, type, payload) trio
            if ftype == TYPE_RC_CHANNELS and len(payload) >= 22:  #if is data frame is at least 22
                channels = unpack_channels(payload[:22])
                rc_count += 1
            elif ftype == TYPE_LINK_STATS and len(payload) >= 10:  #if is link stats frame is at least 10
                stats = decode_link_stats(payload)
        now = time.time()  
        # now - last >= X means X seconds passed since this happened.
        # >> 1.0 s: count how many RC frames arrived in the last second, which IS the frame rate in Hz.
        # >> 0.5 s: send battery telemetry twice a second. The radio link has very little telemetry bandwidth.
        # >> 0.2 s: redraw the status line 5 times a second, so it is readable and does not flood the screen.
        if now - window_start >= 1.0:           # RC frame rate should match your ELRS packet rate
            rc_hz, rc_count, window_start = rc_count / (now - window_start), 0, now
            # >> frames counted / seconds elapsed = Hz; then restart the counter and the window
        if args.send_battery and now - last_tx >= 0.5:
            ser.write(build_battery(7.4, 1.2, 500, 80))   # fake values: proves the return path works
            last_tx = now
        if now - last_print >= 0.2:
            chs = " ".join(f"{ch_to_us(c):4d}" for c in channels[:8])
            # >> builds one text string of the first 8 channels in microseconds, each padded to width 4
            line = (f"RC {rc_hz:5.0f} Hz | crc_err {parser.crc_errors} | CH1-8 us: {chs} | "
                    f"LQ {stats.get('lq', '-')}% RSSI {stats.get('rssi_dbm', '-')} dBm")
            sys.stdout.write("\r" + line.ljust(120))
            # >> "\r" moves the cursor back to the start of the line so each update overwrites the previous one;
            # >> .ljust(120) pads with spaces so leftovers of a longer old line are erased
            sys.stdout.flush()
            last_print = now


def main():
    ap = argparse.ArgumentParser(description="Decode CRSF frames from an ELRS receiver")
    # >> argparse reads the options you type after the script name (--port COM5 etc.) and adds --help for free.
    ap.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=CRSF_BAUD)
    ap.add_argument("--send-battery", action="store_true", help="send fake battery telemetry to the receiver")
    ap.add_argument("--hexdump", action="store_true", help="print raw bytes instead of decoding")
    ap.add_argument("--selftest", action="store_true", help="run built-in tests (no hardware)")
    # >> "store_true" options are on/off switches: they are False unless you type them
    args = ap.parse_args()
    if args.selftest:  #This program either self tests CRSF reading, or reads CRSF frames
        selftest()
    elif args.port:
        run_live(args)
    else:
        ap.error("give --port (or --selftest)")


if __name__ == "__main__":
    main()
