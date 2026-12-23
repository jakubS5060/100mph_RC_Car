/*
 * bq34z100.c - polling driver for the TI BQ34Z100-G1 fuel gauge (see bq34z100.h).
 *
 * The gauge's "standard commands" are 16-bit little-endian registers at fixed command codes:
 *   0x02 StateOfCharge (1 byte, %)       0x08 Voltage (mV)         0x0A AverageCurrent (mA, signed)
 *   0x0C Temperature (0.1 K)             0x0E Flags                0x10 Current (mA, signed)
 * The gauge supports incremental reads, so 0x08..0x11 is fetched in one 10-byte transaction.
 * I2C address 0x55. The gauge may hold the clock low (clock stretching) for a few ms, so the timeouts are generous.
 */
#include "bq34z100.h"

#include <string.h>

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "vcu_config.h"

static const char *TAG = "bq34z100";

#define BQ_CMD_SOC        0x02
#define BQ_CMD_BLOCK      0x08            /* Voltage .. Current: 10 bytes */
#define BQ_BLOCK_LEN      10
#define BQ_I2C_TIMEOUT_MS 60

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static bool s_ready;

static bq34z100_data_t s_data;
static int64_t s_data_us;                 /* time of the last good read, 0 = never */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static esp_err_t read_cmd(uint8_t cmd, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &cmd, 1, buf, len, BQ_I2C_TIMEOUT_MS);
}

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static bool poll_once(bq34z100_data_t *out)
{
    uint8_t soc;
    uint8_t blk[BQ_BLOCK_LEN];
    if (read_cmd(BQ_CMD_SOC, &soc, 1) != ESP_OK) {
        return false;
    }
    if (read_cmd(BQ_CMD_BLOCK, blk, sizeof(blk)) != ESP_OK) {
        return false;
    }
    uint16_t volt_mv = le16(&blk[0]);
    /* blk[2..3] = AverageCurrent: not used, we use the instantaneous Current() below */
    uint16_t temp_dk = le16(&blk[4]);                  /* 0.1 kelvin */
    uint16_t flags   = le16(&blk[6]);
    int16_t  cur_raw = (int16_t)le16(&blk[8]);

    if (volt_mv == 0) {
        return false;                                  /* a gauge that is not measuring yet */
    }
    out->voltage_mv = volt_mv;
    out->current_ma = (int32_t)BMS_CURRENT_SIGN * (int32_t)cur_raw * (int32_t)BMS_CURRENT_SCALE;
    out->temp_valid = (temp_dk > 2000 && temp_dk < 4000);          /* about -73 C .. +127 C */
    out->temp_dc = out->temp_valid ? (int16_t)((int)temp_dk - 2731) : 0;
    out->soc_pct = soc;
    out->flags = flags;
    return true;
}

static void bq_task(void *arg)
{
    (void)arg;
    int fails = 0;
    while (1) {
        bq34z100_data_t d;
        if (poll_once(&d)) {
            int64_t now = esp_timer_get_time();
            portENTER_CRITICAL(&s_lock);
            s_data = d;
            s_data_us = now;
            portEXIT_CRITICAL(&s_lock);
            fails = 0;
        } else {
            fails++;
            if (fails == 5) {
                ESP_LOGW(TAG, "gauge not answering (%d failed reads in a row)", fails);
            }
            if (fails % 20 == 0) {
                i2c_master_bus_reset(s_bus);           /* un-stick the bus if a device is holding it */
            }
        }
        vTaskDelay(pdMS_TO_TICKS(BMS_POLL_PERIOD_MS));
    }
}

bool bq34z100_init(int sda_gpio, int scl_gpio)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_1,                         /* the second controller; the ToF sensor uses I2C_NUM_0 */
        .sda_io_num = sda_gpio,
        .scl_io_num = scl_gpio,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,          /* weak; add real 4.7 k pull-ups on the board */
    };
    if (i2c_new_master_bus(&bus_cfg, &s_bus) != ESP_OK) {
        ESP_LOGE(TAG, "could not create the I2C bus");
        return false;
    }
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BMS_I2C_ADDRESS,
        .scl_speed_hz = BMS_I2C_SPEED_HZ,
    };
    if (i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev) != ESP_OK) {
        ESP_LOGE(TAG, "could not add the gauge to the I2C bus");
        return false;
    }
    bool found = (i2c_master_probe(s_bus, BMS_I2C_ADDRESS, 100) == ESP_OK);
    if (found) {
        ESP_LOGI(TAG, "gauge found at 0x%02X", BMS_I2C_ADDRESS);
    } else {
        ESP_LOGW(TAG, "no answer at I2C address 0x%02X (check wiring, pull-ups, gauge power). Polling anyway", BMS_I2C_ADDRESS);
    }
    s_ready = true;
    xTaskCreate(bq_task, "bq34z100", 3072, NULL, 5, NULL);   /* keeps trying, so plugging the gauge in later still works */
    return found;
}

bool bq34z100_get(bq34z100_data_t *out, int64_t *age_us)
{
    int64_t t;
    portENTER_CRITICAL(&s_lock);
    *out = s_data;
    t = s_data_us;
    portEXIT_CRITICAL(&s_lock);
    if (t == 0) {
        if (age_us) *age_us = INT64_MAX;
        return false;
    }
    if (age_us) *age_us = esp_timer_get_time() - t;
    return true;
}
