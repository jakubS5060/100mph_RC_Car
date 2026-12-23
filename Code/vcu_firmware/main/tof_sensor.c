/*
 * tof_sensor.c - driver for the ST VL53L1X / VL53L1CX time-of-flight distance sensor (see tof_sensor.h).
 *
 * This is a C port, for the ESP-IDF I2C master driver, of the register sequence in Pololu's open-source
 * "vl53l1x-arduino" library, which in turn follows ST's reference API:
 *     Copyright (c) 2017 STMicroelectronics, (c) 2018-2022 Pololu Corporation, BSD 3-Clause license
 *     (the full license text is reproduced at the end of this file and must stay with it).
 * Settings: LONG distance mode (up to ~4 m in the dark, much less in bright sunlight), timing budget and measurement
 * period from vcu_config.h. Measurements run continuously inside the sensor; tof_read() only collects the newest one,
 * so it never waits and is safe to call from the 100 Hz control loop.
 *
 * NOT TESTED ON HARDWARE YET.
 */
#include "tof_sensor.h"

#include <string.h>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "vcu_config.h"

static const char *TAG = "tof";

#define TOF_I2C_TIMEOUT_MS   50
#define TOF_STALE_US         ((int64_t)TOF_MAX_AGE_MS * 1000)

/* ---- register addresses (taken from Pololu's header) ---- */
#define VL53_SOFT_RESET                                       0x0000
#define VL53_IDENTIFICATION__MODEL_ID                         0x010F
#define VL53_FIRMWARE__SYSTEM_STATUS                          0x00E5
#define VL53_PAD_I2C_HV__EXTSUP_CONFIG                        0x002E
#define VL53_OSC_MEASURED__FAST_OSC__FREQUENCY                0x0006
#define VL53_RESULT__OSC_CALIBRATE_VAL                        0x00DE
#define VL53_DSS_CONFIG__TARGET_TOTAL_RATE_MCPS               0x0024
#define VL53_GPIO__TIO_HV_STATUS                              0x0031
#define VL53_SIGMA_ESTIMATOR__EFFECTIVE_PULSE_WIDTH_NS        0x0036
#define VL53_SIGMA_ESTIMATOR__EFFECTIVE_AMBIENT_WIDTH_NS      0x0037
#define VL53_ALGO__CROSSTALK_COMPENSATION_VALID_HEIGHT_MM     0x0039
#define VL53_ALGO__RANGE_IGNORE_VALID_HEIGHT_MM               0x003E
#define VL53_ALGO__RANGE_MIN_CLIP                             0x003F
#define VL53_ALGO__CONSISTENCY_CHECK__TOLERANCE               0x0040
#define VL53_SYSTEM__THRESH_RATE_HIGH                         0x0050
#define VL53_SYSTEM__THRESH_RATE_LOW                          0x0052
#define VL53_DSS_CONFIG__APERTURE_ATTENUATION                 0x0057
#define VL53_RANGE_CONFIG__SIGMA_THRESH                       0x0064
#define VL53_RANGE_CONFIG__MIN_COUNT_RATE_RTN_LIMIT_MCPS      0x0066
#define VL53_SYSTEM__GROUPED_PARAMETER_HOLD_0                 0x0071
#define VL53_SYSTEM__GROUPED_PARAMETER_HOLD_1                 0x007C
#define VL53_SD_CONFIG__QUANTIFIER                            0x007E
#define VL53_SYSTEM__GROUPED_PARAMETER_HOLD                   0x0082
#define VL53_SYSTEM__SEED_CONFIG                              0x0077
#define VL53_SYSTEM__SEQUENCE_CONFIG                          0x0081
#define VL53_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT        0x0054
#define VL53_DSS_CONFIG__ROI_MODE_CONTROL                     0x004F
#define VL53_RANGE_CONFIG__VCSEL_PERIOD_A                     0x0060
#define VL53_RANGE_CONFIG__VCSEL_PERIOD_B                     0x0063
#define VL53_RANGE_CONFIG__VALID_PHASE_HIGH                   0x0069
#define VL53_SD_CONFIG__WOI_SD0                               0x0078
#define VL53_SD_CONFIG__WOI_SD1                               0x0079
#define VL53_SD_CONFIG__INITIAL_PHASE_SD0                     0x007A
#define VL53_SD_CONFIG__INITIAL_PHASE_SD1                     0x007B
#define VL53_PHASECAL_CONFIG__TIMEOUT_MACROP                  0x004B
#define VL53_MM_CONFIG__TIMEOUT_MACROP_A                      0x005A
#define VL53_RANGE_CONFIG__TIMEOUT_MACROP_A                   0x005E
#define VL53_MM_CONFIG__TIMEOUT_MACROP_B                      0x005C
#define VL53_RANGE_CONFIG__TIMEOUT_MACROP_B                   0x0061
#define VL53_ALGO__PART_TO_PART_RANGE_OFFSET_MM               0x001E
#define VL53_MM_CONFIG__OUTER_OFFSET_MM                       0x0022
#define VL53_SYSTEM__INTERMEASUREMENT_PERIOD                  0x006C
#define VL53_SYSTEM__INTERRUPT_CLEAR                          0x0086
#define VL53_SYSTEM__MODE_START                               0x0087
#define VL53_VHV_CONFIG__INIT                                 0x000B
#define VL53_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND            0x0008
#define VL53_PHASECAL_CONFIG__OVERRIDE                        0x004D
#define VL53_CAL_CONFIG__VCSEL_START                          0x0047
#define VL53_PHASECAL_RESULT__VCSEL_START                     0x00D8
#define VL53_RESULT__RANGE_STATUS                             0x0089

#define TOF_TIMING_GUARD     4528        /* from the ST API: overhead per measurement, in us */
#define TOF_TARGET_RATE      0x0A00      /* DSS target rate */

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static bool          s_ready;
static tof_status_t  s_init_status = TOF_ERR_NO_DEVICE;
static tof_reading_t s_last;
static uint16_t s_fast_osc;
static uint16_t s_osc_cal;
static bool     s_calibrated;
static uint8_t  s_saved_vhv_init;
static uint8_t  s_saved_vhv_timeout;
static int      s_bus_errors;

/* ---------------- low-level register access (16-bit register addresses, big-endian) ---------------- */
static esp_err_t reg_write(uint16_t reg, const uint8_t *data, size_t n)
{
    uint8_t buf[2 + 4];
    if (n > 4) return ESP_ERR_INVALID_ARG;
    buf[0] = (uint8_t)(reg >> 8);
    buf[1] = (uint8_t)reg;
    memcpy(&buf[2], data, n);
    return i2c_master_transmit(s_dev, buf, 2 + n, TOF_I2C_TIMEOUT_MS);
}
static esp_err_t wr8(uint16_t reg, uint8_t v)  { return reg_write(reg, &v, 1); }
static esp_err_t wr16(uint16_t reg, uint16_t v)
{
    uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v };
    return reg_write(reg, b, 2);
}
static esp_err_t wr32(uint16_t reg, uint32_t v)
{
    uint8_t b[4] = { (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v };
    return reg_write(reg, b, 4);
}
static esp_err_t reg_read(uint16_t reg, uint8_t *out, size_t n)
{
    uint8_t a[2] = { (uint8_t)(reg >> 8), (uint8_t)reg };
    return i2c_master_transmit_receive(s_dev, a, 2, out, n, TOF_I2C_TIMEOUT_MS);
}
static esp_err_t rd8(uint16_t reg, uint8_t *v)  { return reg_read(reg, v, 1); }
static esp_err_t rd16(uint16_t reg, uint16_t *v)
{
    uint8_t b[2];
    esp_err_t e = reg_read(reg, b, 2);
    if (e == ESP_OK) *v = (uint16_t)((b[0] << 8) | b[1]);
    return e;
}

/* ---------------- timing helpers (from the ST API / Pololu) ---------------- */
static uint16_t encode_timeout(uint32_t timeout_mclks)
{
    uint32_t ls_byte = 0;
    uint16_t ms_byte = 0;
    if (timeout_mclks > 0) {
        ls_byte = timeout_mclks - 1;
        while ((ls_byte & 0xFFFFFF00) > 0) {
            ls_byte >>= 1;
            ms_byte++;
        }
        return (uint16_t)((ms_byte << 8) | (ls_byte & 0xFF));
    }
    return 0;
}
static uint32_t us_to_mclks(uint32_t us, uint32_t macro_period_us)
{
    return (uint32_t)((((uint32_t)us << 12) + (macro_period_us >> 1)) / macro_period_us);
}
static uint32_t calc_macro_period(uint8_t vcsel_period)
{
    uint32_t pll_period_us = ((uint32_t)0x01 << 30) / s_fast_osc;
    uint8_t vcsel_period_pclks = (uint8_t)((vcsel_period + 1) << 1);
    uint32_t macro_period_us = (uint32_t)2304 * pll_period_us;
    macro_period_us >>= 6;
    macro_period_us *= vcsel_period_pclks;
    macro_period_us >>= 6;
    return macro_period_us;
}

/* ---------------- configuration ---------------- */
/* LONG distance mode (vcsel periods 0x0F / 0x0D, valid phase high 0xB8, initial phase 14). The timing budget has to be
 * (re)applied after this: tof_init() does that right afterwards. */
static esp_err_t set_distance_mode_long(void)
{
    esp_err_t e = ESP_OK;
    e |= wr8(VL53_RANGE_CONFIG__VCSEL_PERIOD_A, 0x0F);
    e |= wr8(VL53_RANGE_CONFIG__VCSEL_PERIOD_B, 0x0D);
    e |= wr8(VL53_RANGE_CONFIG__VALID_PHASE_HIGH, 0xB8);
    e |= wr8(VL53_SD_CONFIG__WOI_SD0, 0x0F);
    e |= wr8(VL53_SD_CONFIG__WOI_SD1, 0x0D);
    e |= wr8(VL53_SD_CONFIG__INITIAL_PHASE_SD0, 14);
    e |= wr8(VL53_SD_CONFIG__INITIAL_PHASE_SD1, 14);
    return e;
}

static esp_err_t set_timing_budget_us(uint32_t budget_us)
{
    if (budget_us <= TOF_TIMING_GUARD) return ESP_ERR_INVALID_ARG;
    uint32_t range_time_us = (budget_us - TOF_TIMING_GUARD) / 2;
    uint8_t pa;
    if (rd8(VL53_RANGE_CONFIG__VCSEL_PERIOD_A, &pa) != ESP_OK) return ESP_FAIL;
    uint32_t macro_a = calc_macro_period(pa);

    uint32_t phasecal_us = 1000;                      /* PHASECAL timeout 1 ms */
    uint32_t phasecal_mclks = us_to_mclks(phasecal_us, macro_a);
    if (phasecal_mclks > 0xFF) phasecal_mclks = 0xFF;
    esp_err_t e = wr8(VL53_PHASECAL_CONFIG__TIMEOUT_MACROP, (uint8_t)phasecal_mclks);
    e |= wr16(VL53_MM_CONFIG__TIMEOUT_MACROP_A, encode_timeout(us_to_mclks(1, macro_a)));  /* MM timeout 1 us */
    e |= wr16(VL53_RANGE_CONFIG__TIMEOUT_MACROP_A, encode_timeout(us_to_mclks(range_time_us, macro_a)));

    uint8_t pb;
    if (rd8(VL53_RANGE_CONFIG__VCSEL_PERIOD_B, &pb) != ESP_OK) return ESP_FAIL;
    uint32_t macro_b = calc_macro_period(pb);
    e |= wr16(VL53_MM_CONFIG__TIMEOUT_MACROP_B, encode_timeout(us_to_mclks(1, macro_b)));
    e |= wr16(VL53_RANGE_CONFIG__TIMEOUT_MACROP_B, encode_timeout(us_to_mclks(range_time_us, macro_b)));
    return e;
}

static esp_err_t start_continuous(uint32_t period_ms)
{
    esp_err_t e = wr32(VL53_SYSTEM__INTERMEASUREMENT_PERIOD, period_ms * (uint32_t)s_osc_cal);
    e |= wr8(VL53_SYSTEM__INTERRUPT_CLEAR, 0x01);
    e |= wr8(VL53_SYSTEM__MODE_START, 0x40);          /* timed ranging */
    return e;
}

static esp_err_t setup_manual_calibration(void)
{
    esp_err_t e = rd8(VL53_VHV_CONFIG__INIT, &s_saved_vhv_init);
    e |= rd8(VL53_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND, &s_saved_vhv_timeout);
    e |= wr8(VL53_VHV_CONFIG__INIT, s_saved_vhv_init & 0x7F);
    e |= wr8(VL53_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND, (uint8_t)((s_saved_vhv_timeout & 0x03) + (3 << 2)));
    e |= wr8(VL53_PHASECAL_CONFIG__OVERRIDE, 0x01);
    uint8_t v;
    e |= rd8(VL53_PHASECAL_RESULT__VCSEL_START, &v);
    e |= wr8(VL53_CAL_CONFIG__VCSEL_START, v);
    return e;
}

typedef struct {
    uint8_t  range_status;
    uint8_t  stream_count;
    uint16_t spads;
    uint16_t ambient;
    uint16_t range_raw;
    uint16_t peak;
} tof_raw_t;

static esp_err_t read_results(tof_raw_t *r)
{
    uint8_t b[17];
    esp_err_t e = reg_read(VL53_RESULT__RANGE_STATUS, b, sizeof(b));
    if (e != ESP_OK) return e;
    r->range_status = b[0];
    r->stream_count = b[2];
    r->spads   = (uint16_t)((b[3] << 8) | b[4]);
    r->ambient = (uint16_t)((b[7] << 8) | b[8]);
    r->range_raw = (uint16_t)((b[13] << 8) | b[14]);
    r->peak    = (uint16_t)((b[15] << 8) | b[16]);
    return ESP_OK;
}

static esp_err_t update_dss(const tof_raw_t *r)
{
    uint16_t spad_count = r->spads;
    if (spad_count != 0) {
        uint32_t total_rate = (uint32_t)r->peak + r->ambient;
        if (total_rate > 0xFFFF) total_rate = 0xFFFF;
        total_rate <<= 16;
        total_rate /= spad_count;
        if (total_rate != 0) {
            uint32_t required = ((uint32_t)TOF_TARGET_RATE << 16) / total_rate;
            if (required > 0xFFFF) required = 0xFFFF;
            return wr16(VL53_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, (uint16_t)required);
        }
    }
    return wr16(VL53_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, 0x8000);
}

/* ---------------- public interface ---------------- */
tof_status_t tof_init(const tof_config_t *cfg)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = cfg->sda_gpio,
        .scl_io_num = cfg->scl_gpio,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,         /* weak; the breakout board normally has its own pull-ups */
    };
    if (i2c_new_master_bus(&bus_cfg, &s_bus) != ESP_OK) {
        ESP_LOGE(TAG, "could not create the I2C bus");
        return s_init_status = TOF_ERR_BUS;
    }
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = cfg->address_7bit,
        .scl_speed_hz = cfg->clock_hz,
    };
    if (i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev) != ESP_OK) {
        return s_init_status = TOF_ERR_BUS;
    }

    uint16_t model = 0;
    if (rd16(VL53_IDENTIFICATION__MODEL_ID, &model) != ESP_OK || model != 0xEACC) {
        ESP_LOGW(TAG, "no VL53L1X found (model id 0x%04X). Distance readings will be marked invalid", model);
        return s_init_status = TOF_ERR_NO_DEVICE;
    }

    /* soft reset, then wait for the firmware to boot */
    wr8(VL53_SOFT_RESET, 0x00);
    esp_rom_delay_us(100);
    wr8(VL53_SOFT_RESET, 0x01);
    vTaskDelay(pdMS_TO_TICKS(2));
    int64_t t0 = esp_timer_get_time();
    for (;;) {
        uint8_t st;
        if (rd8(VL53_FIRMWARE__SYSTEM_STATUS, &st) == ESP_OK && (st & 0x01)) break;
        if (esp_timer_get_time() - t0 > 200000) {
            ESP_LOGW(TAG, "sensor did not finish booting");
            return s_init_status = TOF_ERR_TIMEOUT;
        }
        vTaskDelay(1);
    }

    esp_err_t e = ESP_OK;
    uint8_t v8;
    e |= rd8(VL53_PAD_I2C_HV__EXTSUP_CONFIG, &v8);
    e |= wr8(VL53_PAD_I2C_HV__EXTSUP_CONFIG, v8 | 0x01);      /* I2C pulled up to the sensor's own supply (module default) */
    e |= rd16(VL53_OSC_MEASURED__FAST_OSC__FREQUENCY, &s_fast_osc);
    e |= rd16(VL53_RESULT__OSC_CALIBRATE_VAL, &s_osc_cal);

    /* static configuration, "standard ranging" preset (from ST's API as ported by Pololu) */
    e |= wr16(VL53_DSS_CONFIG__TARGET_TOTAL_RATE_MCPS, TOF_TARGET_RATE);
    e |= wr8(VL53_GPIO__TIO_HV_STATUS, 0x02);
    e |= wr8(VL53_SIGMA_ESTIMATOR__EFFECTIVE_PULSE_WIDTH_NS, 8);
    e |= wr8(VL53_SIGMA_ESTIMATOR__EFFECTIVE_AMBIENT_WIDTH_NS, 16);
    e |= wr8(VL53_ALGO__CROSSTALK_COMPENSATION_VALID_HEIGHT_MM, 0x01);
    e |= wr8(VL53_ALGO__RANGE_IGNORE_VALID_HEIGHT_MM, 0xFF);
    e |= wr8(VL53_ALGO__RANGE_MIN_CLIP, 0);
    e |= wr8(VL53_ALGO__CONSISTENCY_CHECK__TOLERANCE, 2);
    e |= wr16(VL53_SYSTEM__THRESH_RATE_HIGH, 0x0000);
    e |= wr16(VL53_SYSTEM__THRESH_RATE_LOW, 0x0000);
    e |= wr8(VL53_DSS_CONFIG__APERTURE_ATTENUATION, 0x38);
    e |= wr16(VL53_RANGE_CONFIG__SIGMA_THRESH, 360);
    e |= wr16(VL53_RANGE_CONFIG__MIN_COUNT_RATE_RTN_LIMIT_MCPS, 192);
    e |= wr8(VL53_SYSTEM__GROUPED_PARAMETER_HOLD_0, 0x01);
    e |= wr8(VL53_SYSTEM__GROUPED_PARAMETER_HOLD_1, 0x01);
    e |= wr8(VL53_SD_CONFIG__QUANTIFIER, 2);
    e |= wr8(VL53_SYSTEM__GROUPED_PARAMETER_HOLD, 0x00);
    e |= wr8(VL53_SYSTEM__SEED_CONFIG, 1);
    e |= wr8(VL53_SYSTEM__SEQUENCE_CONFIG, 0x8B);
    e |= wr16(VL53_DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, 200 << 8);
    e |= wr8(VL53_DSS_CONFIG__ROI_MODE_CONTROL, 2);

    e |= set_distance_mode_long();
    e |= set_timing_budget_us(TOF_TIMING_BUDGET_US);

    uint16_t outer;
    e |= rd16(VL53_MM_CONFIG__OUTER_OFFSET_MM, &outer);
    e |= wr16(VL53_ALGO__PART_TO_PART_RANGE_OFFSET_MM, (uint16_t)(outer * 4));

    e |= start_continuous(TOF_PERIOD_MS);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "I2C errors while configuring the sensor");
        return s_init_status = TOF_ERR_BUS;
    }
    s_calibrated = false;
    s_last.distance_mm = 0xFFFF;
    s_last.status = TOF_ERR_TIMEOUT;                  /* until the first measurement arrives */
    s_last.timestamp_us = esp_timer_get_time();
    s_ready = true;
    ESP_LOGI(TAG, "VL53L1X ready: long mode, %d ms period", TOF_PERIOD_MS);
    return s_init_status = TOF_OK;
}

tof_status_t tof_read(tof_reading_t *out)
{
    if (!s_ready) {
        out->distance_mm = 0xFFFF;
        out->status = s_init_status;
        out->timestamp_us = 0;
        return out->status;
    }
    int64_t now = esp_timer_get_time();
    uint8_t hv;
    if (rd8(VL53_GPIO__TIO_HV_STATUS, &hv) != ESP_OK) {
        if (++s_bus_errors >= 5) {
            s_last.status = TOF_ERR_BUS;
            s_last.distance_mm = 0xFFFF;
        }
    } else {
        s_bus_errors = 0;
        if ((hv & 0x01) == 0) {                      /* a new measurement is ready */
            tof_raw_t r;
            if (read_results(&r) == ESP_OK) {
                if (!s_calibrated) {
                    setup_manual_calibration();
                    s_calibrated = true;
                }
                update_dss(&r);
                wr8(VL53_SYSTEM__INTERRUPT_CLEAR, 0x01);

                uint16_t range_mm = (uint16_t)(((uint32_t)r.range_raw * 2011 + 0x0400) / 0x0800);
                switch (r.range_status) {
                case 9: case 8:                      /* range complete / valid but clipped at minimum */
                    s_last.status = TOF_OK;
                    s_last.distance_mm = range_mm;
                    s_last.timestamp_us = now;
                    break;
                case 1: case 2: case 3: case 17:     /* hardware failures */
                    s_last.status = TOF_ERR_BUS;
                    s_last.distance_mm = 0xFFFF;
                    s_last.timestamp_us = now;
                    break;
                case 18:                             /* synchronization interrupt: ignore */
                    break;
                default:                             /* no target / signal too weak / out of bounds ... */
                    s_last.status = TOF_ERR_OUT_OF_RANGE;
                    s_last.distance_mm = 0xFFFF;
                    s_last.timestamp_us = now;
                    break;
                }
            }
        }
    }
    if (now - s_last.timestamp_us > TOF_STALE_US && s_last.status != TOF_ERR_BUS) {
        s_last.status = TOF_ERR_TIMEOUT;
        s_last.distance_mm = 0xFFFF;
    }
    *out = s_last;
    return out->status;
}

/*
 * License of the code this file is derived from (Pololu vl53l1x-arduino LICENSE.txt, reproduced in full):
 *
 * Most of the functionality of this library is based on the VL53L1X API provided
 * provided by ST (STSW-IMG007), and some of the explanatory comments are quoted
 * or paraphrased from the API source code, API user manual (UM2356), and VL53L1X
 * datasheet. Therefore, the license terms for the API source code (BSD 3-clause
 * "New" or "Revised" License) also apply to this derivative work, as specified
 * below.
 *
 * For more information, see
 *
 * https://www.pololu.com/
 * https://forum.pololu.com/
 *
 * --------------------------------------------------------------------------------
 *
 * Copyright (c) 2017, STMicroelectronics
 * Copyright (c) 2018-2022, Pololu Corporation
 * All Rights Reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 * list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors
 * may be used to endorse or promote products derived from this software
 * without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
