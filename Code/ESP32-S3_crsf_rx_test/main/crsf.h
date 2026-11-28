/*
 * crsf.h - minimal CRSF (Crossfire / ExpressLRS) protocol helpers.
 *
 * This file has NO ESP-IDF dependencies on purpose, so the same code can run on an
 * ESP32, an STM32, or on your PC for testing. It does four jobs:
 *   1. CRC-8 checking
 *   2. a byte-by-byte frame parser (hunts for frames in the UART stream)
 *   3. packing / unpacking the 16 x 11-bit RC channels
 *   4. building frames to send (battery telemetry for the car; RC frames for the controller)
 *
 * Frame layout:  [sync][len][type][payload ...][crc8]
 *   len  = payload bytes + 2 (the type byte and the crc byte are counted)
 *   crc8 = polynomial 0xD5 over type + payload
 */
#ifndef CRSF_H
#define CRSF_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CRSF_BAUD            420000   /* ELRS receiver default; 8 data bits, no parity, 1 stop bit */

/* First byte of every frame. A receiver outputs 0xC8 ("flight controller" address). */
#define CRSF_SYNC_FC         0xC8
#define CRSF_SYNC_RADIO      0xEA
#define CRSF_SYNC_TX_MODULE  0xEE     /* use this when the CONTROLLER MCU talks to the TX module */

/* Frame types this project understands. */
#define CRSF_TYPE_BATTERY     0x08    /* battery voltage/current/capacity telemetry */
#define CRSF_TYPE_LINK_STATS  0x14    /* RSSI, link quality, SNR (sent by the receiver) */
#define CRSF_TYPE_RC_CHANNELS 0x16    /* the 16 stick/switch channels */

#define CRSF_MAX_FRAME_LEN    64      /* whole frame, including sync and length bytes */
#define CRSF_NUM_CHANNELS     16
#define CRSF_RC_PAYLOAD_LEN   22      /* 16 channels x 11 bits = 176 bits = 22 bytes */

/* Raw channel value range: 172 (~988 us) .. 992 (1500 us) .. 1811 (~2012 us) */
#define CRSF_CH_MIN 172
#define CRSF_CH_MID 992
#define CRSF_CH_MAX 1811

/* One decoded frame. 'payload' points INTO the parser's buffer: use it before feeding more bytes. */
typedef struct {
    uint8_t sync;
    uint8_t type;
    const uint8_t *payload;
    uint8_t payload_len;
} crsf_frame_t;

typedef enum { CRSF_ST_SYNC = 0, CRSF_ST_LEN, CRSF_ST_BODY } crsf_state_t;

/* Parser state: just a small state machine plus the frame being assembled. */
typedef struct {
    crsf_state_t state;
    uint8_t len;                       /* value of the length byte of the current frame */
    uint8_t idx;                       /* bytes stored in buf so far */
    uint8_t buf[CRSF_MAX_FRAME_LEN];
    uint32_t good_frames;              /* diagnostics: frames that passed the CRC */
    uint32_t crc_errors;               /* diagnostics: frames that failed it */
} crsf_parser_t;

/* Decoded link statistics (type 0x14). RSSI fields are "dBm * -1" as on the wire. */
typedef struct {
    uint8_t uplink_rssi_1;
    uint8_t uplink_rssi_2;
    uint8_t uplink_lq;                 /* link quality, 0..100 % */
    int8_t  uplink_snr;
    uint8_t active_antenna;
    uint8_t rf_mode;
    uint8_t uplink_tx_power;
    uint8_t downlink_rssi;
    uint8_t downlink_lq;
    int8_t  downlink_snr;
} crsf_link_stats_t;

uint8_t crsf_crc8(const uint8_t *data, size_t len);

void crsf_parser_init(crsf_parser_t *p);
/* Feed ONE received byte. Returns true when a complete, CRC-valid frame is ready in *out. */
bool crsf_parser_feed(crsf_parser_t *p, uint8_t byte, crsf_frame_t *out);

void     crsf_unpack_channels(const uint8_t *payload, uint16_t ch[CRSF_NUM_CHANNELS]);
void     crsf_pack_channels(const uint16_t ch[CRSF_NUM_CHANNELS], uint8_t payload[CRSF_RC_PAYLOAD_LEN]);
uint16_t crsf_ch_to_us(uint16_t raw);  /* raw channel value -> servo pulse width in microseconds */
bool     crsf_parse_link_stats(const uint8_t *payload, uint8_t len, crsf_link_stats_t *out);

/* Frame builders: each returns the total number of bytes written to 'out'. */
size_t crsf_build_frame(uint8_t *out, uint8_t sync, uint8_t type, const uint8_t *payload, uint8_t payload_len);
size_t crsf_build_rc_frame(uint8_t *out, uint8_t sync, const uint16_t ch[CRSF_NUM_CHANNELS]);
size_t crsf_build_battery(uint8_t *out, uint16_t decivolts, uint16_t deciamps, uint32_t mah, uint8_t percent);

#ifdef __cplusplus
}
#endif
#endif /* CRSF_H */
