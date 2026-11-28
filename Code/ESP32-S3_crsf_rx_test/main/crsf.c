/* crsf.c - implementation of the helpers declared in crsf.h. See that file for the big picture. */
#include <string.h>
#include "crsf.h"

/* CRC-8, polynomial 0xD5, start value 0. Bitwise version: small and plenty fast for 26-byte frames. */
uint8_t crsf_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static bool is_sync(uint8_t b)
{
    return b == CRSF_SYNC_FC || b == CRSF_SYNC_RADIO || b == CRSF_SYNC_TX_MODULE;
}

void crsf_parser_init(crsf_parser_t *p)
{
    memset(p, 0, sizeof(*p));
    p->state = CRSF_ST_SYNC;
}

/*
 * Byte-at-a-time state machine:
 *   SYNC: throw bytes away until one looks like a frame start (0xC8 / 0xEA / 0xEE)
 *   LEN : the next byte is the length; reject impossible values and go back to hunting
 *   BODY: collect len more bytes (type + payload + crc), then verify the CRC
 * A bad CRC just returns to SYNC, so a corrupted byte costs at most one frame.
 * (Simple on purpose. If you ever see many CRC errors on a short wire, check baud rate and wiring first.)
 */
bool crsf_parser_feed(crsf_parser_t *p, uint8_t byte, crsf_frame_t *out)
{
    switch (p->state) {
    case CRSF_ST_SYNC:
        if (is_sync(byte)) {
            p->buf[0] = byte;
            p->state = CRSF_ST_LEN;
        }
        break;

    case CRSF_ST_LEN:
        if (byte < 2 || byte > CRSF_MAX_FRAME_LEN - 2) {
            /* impossible length: this was not a real frame start. The byte itself might be a sync, though. */
            p->state = CRSF_ST_SYNC;
            if (is_sync(byte)) {
                p->buf[0] = byte;
                p->state = CRSF_ST_LEN;
            }
        } else {
            p->len = byte;
            p->buf[1] = byte;
            p->idx = 2;
            p->state = CRSF_ST_BODY;
        }
        break;

    case CRSF_ST_BODY:
        p->buf[p->idx++] = byte;
        if (p->idx >= (uint8_t)(p->len + 2)) {            /* whole frame received */
            p->state = CRSF_ST_SYNC;
            /* CRC covers type + payload = bytes [2 .. len]; it is stored at buf[len + 1]. */
            if (crsf_crc8(&p->buf[2], p->len - 1) == p->buf[p->len + 1]) {
                out->sync = p->buf[0];
                out->type = p->buf[2];
                out->payload = &p->buf[3];
                out->payload_len = (uint8_t)(p->len - 2);
                p->good_frames++;
                return true;
            }
            p->crc_errors++;
        }
        break;
    }
    return false;
}

/* 22 bytes -> 16 values of 11 bits, least-significant bit first. A small bit accumulator does the work. */
void crsf_unpack_channels(const uint8_t *payload, uint16_t ch[CRSF_NUM_CHANNELS])
{
    uint32_t bits = 0;
    uint8_t nbits = 0;
    int idx = 0;
    for (int i = 0; i < CRSF_RC_PAYLOAD_LEN && idx < CRSF_NUM_CHANNELS; i++) {
        bits |= (uint32_t)payload[i] << nbits;     /* append 8 new bits above what we still hold */
        nbits += 8;
        while (nbits >= 11 && idx < CRSF_NUM_CHANNELS) {
            ch[idx++] = bits & 0x7FF;              /* lowest 11 bits = next channel */
            bits >>= 11;
            nbits -= 11;
        }
    }
}

/* Inverse of the above. The CONTROLLER MCU uses this to send stick values to the TX module. */
void crsf_pack_channels(const uint16_t ch[CRSF_NUM_CHANNELS], uint8_t payload[CRSF_RC_PAYLOAD_LEN])
{
    uint32_t bits = 0;
    uint8_t nbits = 0;
    int out = 0;
    memset(payload, 0, CRSF_RC_PAYLOAD_LEN);
    for (int i = 0; i < CRSF_NUM_CHANNELS; i++) {
        bits |= (uint32_t)(ch[i] & 0x7FF) << nbits;
        nbits += 11;
        while (nbits >= 8) {
            payload[out++] = bits & 0xFF;
            bits >>= 8;
            nbits -= 8;
        }
    }
}

/* 172 -> ~988 us, 992 -> 1500 us, 1811 -> ~2012 us (the usual RC pulse-width scale). */
uint16_t crsf_ch_to_us(uint16_t raw)
{
    return (uint16_t)(1500 + ((int)raw - CRSF_CH_MID) * 5 / 8);
}

bool crsf_parse_link_stats(const uint8_t *p, uint8_t len, crsf_link_stats_t *out)
{
    if (len < 10) {
        return false;
    }
    out->uplink_rssi_1 = p[0];
    out->uplink_rssi_2 = p[1];
    out->uplink_lq = p[2];
    out->uplink_snr = (int8_t)p[3];
    out->active_antenna = p[4];
    out->rf_mode = p[5];
    out->uplink_tx_power = p[6];
    out->downlink_rssi = p[7];
    out->downlink_lq = p[8];
    out->downlink_snr = (int8_t)p[9];
    return true;
}

/* Wrap a payload into a full frame: sync, len, type, payload, crc. Returns total frame size. */
size_t crsf_build_frame(uint8_t *out, uint8_t sync, uint8_t type, const uint8_t *payload, uint8_t payload_len)
{
    out[0] = sync;
    out[1] = (uint8_t)(payload_len + 2);
    out[2] = type;
    memcpy(&out[3], payload, payload_len);
    out[3 + payload_len] = crsf_crc8(&out[2], (size_t)payload_len + 1);
    return (size_t)payload_len + 4;
}

size_t crsf_build_rc_frame(uint8_t *out, uint8_t sync, const uint16_t ch[CRSF_NUM_CHANNELS])
{
    uint8_t payload[CRSF_RC_PAYLOAD_LEN];
    crsf_pack_channels(ch, payload);
    return crsf_build_frame(out, sync, CRSF_TYPE_RC_CHANNELS, payload, CRSF_RC_PAYLOAD_LEN);
}

/*
 * Battery telemetry (type 0x08), 8-byte payload, all big-endian:
 *   voltage  uint16 in units of 0.1 V  (7.4 V -> 74)
 *   current  uint16 in units of 0.1 A
 *   capacity uint24 in mAh used
 *   percent  uint8  remaining charge
 * The car MCU sends this to the receiver's RX pin; ELRS forwards it over the radio link to the handset.
 */
size_t crsf_build_battery(uint8_t *out, uint16_t decivolts, uint16_t deciamps, uint32_t mah, uint8_t percent)
{
    uint8_t p[8];
    p[0] = (uint8_t)(decivolts >> 8);
    p[1] = (uint8_t)(decivolts & 0xFF);
    p[2] = (uint8_t)(deciamps >> 8);
    p[3] = (uint8_t)(deciamps & 0xFF);
    p[4] = (uint8_t)((mah >> 16) & 0xFF);
    p[5] = (uint8_t)((mah >> 8) & 0xFF);
    p[6] = (uint8_t)(mah & 0xFF);
    p[7] = percent;
    return crsf_build_frame(out, CRSF_SYNC_FC, CRSF_TYPE_BATTERY, p, sizeof(p));
}
