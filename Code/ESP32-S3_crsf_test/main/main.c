/*
 * main.c - minimal CRSF receive test for an ESP32-S3 (ESP-IDF 5.x).
 *
 * PURPOSE
 *   The ESP32 version of crsf_reader_v2.py: read the ELRS receiver on a UART, decode the frames with the
 *   same parser (crsf.c) and print the results to the serial monitor.
 *
 */
#include <stdio.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"

#include "crsf.h"

/* ---------------- configuration: change if you wire differently ---------------- */
#define CRSF_UART_NUM   UART_NUM_1
#define PIN_CRSF_RX     GPIO_NUM_4
#define PIN_CRSF_TX     GPIO_NUM_5
#define PRINT_PERIOD_US 500000      /* print a status line every 0.5 s */

void app_main(void)
{
    /* 1) Set up the UART: 420000 baud, 8 data bits, no parity, 1 stop bit (8N1), the ELRS default. */
    const uart_config_t cfg = {
        .baud_rate = CRSF_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(CRSF_UART_NUM, 1024 /*rx buffer*/, 1024 /*0 if no tx buffer*/, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(CRSF_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(CRSF_UART_NUM, PIN_CRSF_TX, PIN_CRSF_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    /* 2) State we keep between loop passes. */
    crsf_parser_t parser;
    crsf_parser_init(&parser);
    uint16_t ch_us[CRSF_NUM_CHANNELS];
    for (int i = 0; i < CRSF_NUM_CHANNELS; i++) {
        ch_us[i] = 1500;                      /* starting value only; real values replace it */
    }
    int have_stats = 0;
    unsigned lq = 0, rssi_neg = 0;            /* link quality %, signal strength as dBm * -1 */
    uint32_t rc_in_window = 0, bytes_in_window = 0, rc_hz = 0, bytes_per_s = 0;
    int64_t window_start = esp_timer_get_time();
    int64_t last_telemetry = window_start;
    int64_t last_print = window_start;
    uint8_t buf[128];

    while (1) {
        /* 3) Wait up to 20 ms for bytes, then push each one through the parser. */
        int n = uart_read_bytes(CRSF_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(20));
        if (n > 0) {
            bytes_in_window += (uint32_t)n;
        }
        for (int i = 0; i < n; i++) {
            crsf_frame_t f;
            if (!crsf_parser_feed(&parser, buf[i], &f)) {
                continue;                     /* not a complete, CRC-valid frame yet */
            }
            if (f.type == CRSF_TYPE_RC_CHANNELS && f.payload_len >= CRSF_RC_PAYLOAD_LEN) {
                uint16_t raw[CRSF_NUM_CHANNELS];
                crsf_unpack_channels(f.payload, raw);
                for (int k = 0; k < CRSF_NUM_CHANNELS; k++) {
                    ch_us[k] = crsf_ch_to_us(raw[k]);
                }
                rc_in_window++;
            } else if (f.type == CRSF_TYPE_LINK_STATS) {
                crsf_link_stats_t ls;
                if (crsf_parse_link_stats(f.payload, f.payload_len, &ls)) {
                    lq = ls.uplink_lq;
                    rssi_neg = ls.uplink_rssi_1;
                    have_stats = 1;
                }
            }
        }

        /* 4) Once a second: turn the counters into "frames per second" and "bytes per second". */
        int64_t now = esp_timer_get_time();
        if (now - window_start >= 1000000) {
            int64_t elapsed = now - window_start;
            rc_hz = (uint32_t)((int64_t)rc_in_window * 1000000 / elapsed);
            bytes_per_s = (uint32_t)((int64_t)bytes_in_window * 1000000 / elapsed);
            rc_in_window = 0;
            bytes_in_window = 0;
            window_start = now;
        }

        /* 5) Twice a second: print one status line (open it with ESP-IDF: Monitor Device). */
        if (now - last_print >= PRINT_PERIOD_US) {
            last_print = now;
            printf("RC %3" PRIu32 " Hz | %5" PRIu32 " B/s | good %" PRIu32 " crc_err %" PRIu32
                   " | CH1-8 us: %4u %4u %4u %4u %4u %4u %4u %4u",
                   rc_hz, bytes_per_s, parser.good_frames, parser.crc_errors,
                   ch_us[0], ch_us[1], ch_us[2], ch_us[3], ch_us[4], ch_us[5], ch_us[6], ch_us[7]);
            if (have_stats) {
                printf(" | LQ %u%% RSSI -%udBm\n", lq, rssi_neg);
            } else {
                printf(" | LQ - RSSI -\n");
            }
            /* Plain-language hints for the two most common failures: */
            if (bytes_per_s == 0) {
                printf("  -> no bytes at all: check wiring (receiver TX -> GPIO4), ground, receiver power\n");
            } else if (parser.good_frames == 0) {
                printf("  -> bytes arrive but none decode as CRSF (baud rate / protocol / signal problem)\n");
            }
        }
        /* 6) Telemetry out, once a second*/
        if (now - last_telemetry >= 1000000) {
            uint8_t frame[16];
            size_t frame_len =
                crsf_build_battery(frame, 2, 2, 12, 67);  //random test vals

            uart_write_bytes(CRSF_UART_NUM, frame, frame_len);
            last_telemetry = now;
        }
    }
}
