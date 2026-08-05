/*
 * Mai Pico Touch Keys
 * WHowe <github.com/whowechina>
 * 
 */

#include "touch.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <stdbool.h>

#include "bsp/board.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"
#include "pico/time.h"

#include "board_defs.h"

#include "config.h"
#include "mpr121.h"

const int8_t *unmap_sense_to_raw(const int8_t* memsense);

#define HEALTH_CHECK_INTERVAL_MS 500
#define BUS_FAILURE_THRESHOLD 2
#define BASELINE_MAX_ATTEMPTS 20
#define RECOVERY_RETRY_BACKOFF_MS 100

typedef enum {
    BUS_REC_IDLE = 0,
    BUS_REC_DEINIT,
    BUS_REC_UNSTICK,
    BUS_REC_REINIT_HW,
    BUS_REC_INIT_SENSOR_0,
    BUS_REC_INIT_SENSOR_1,
    BUS_REC_INIT_SENSOR_2,
    BUS_REC_WAIT_BASELINE,
    BUS_REC_APPLY_CONFIG,
    BUS_REC_VERIFY,
    BUS_REC_RETRY
} bus_recovery_state_t;

static uint16_t touch[3];
static unsigned touch_counts[36];
static bool sensor_ok[3];
static uint8_t touch_map[] = TOUCH_MAP;

static bus_recovery_state_t bus_rec_state = BUS_REC_IDLE;
static absolute_time_t bus_rec_next_step;
static unsigned consecutive_bus_failures;
static int baseline_attempts;
static bool nfc_reinit_pending;

static touch_i2c_stats_t touch_stats;

static absolute_time_t next_health_check;
static int health_sensor;

static uint64_t touch_reading;

static int sensor_electrode_count(int m)
{
    return (m != 2) ? 12 : 10;
}

static void i2c_hw_init(void)
{
    i2c_init(I2C_PORT, I2C_FREQ);
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);
}

static void clear_touch_output(void)
{
    touch[0] = 0;
    touch[1] = 0;
    touch[2] = 0;
    sensor_ok[0] = false;
    sensor_ok[1] = false;
    sensor_ok[2] = false;
}

static bool i2c_unstick_bus(void)
{
    i2c_deinit(I2C_PORT);

    gpio_set_function(I2C_SCL, GPIO_FUNC_SIO);
    gpio_set_function(I2C_SDA, GPIO_FUNC_SIO);

    gpio_pull_up(I2C_SCL);
    gpio_pull_up(I2C_SDA);

    gpio_set_dir(I2C_SCL, GPIO_IN);
    gpio_set_dir(I2C_SDA, GPIO_IN);
    sleep_us(10);

    for (int i = 0; i < 9 && !gpio_get(I2C_SDA); i++) {
        gpio_set_dir(I2C_SCL, GPIO_OUT);
        gpio_put(I2C_SCL, 0);
        sleep_us(10);

        gpio_set_dir(I2C_SCL, GPIO_IN);
        sleep_us(10);
    }

    gpio_set_dir(I2C_SDA, GPIO_OUT);
    gpio_put(I2C_SDA, 0);
    sleep_us(10);

    gpio_set_dir(I2C_SCL, GPIO_IN);
    sleep_us(10);

    gpio_set_dir(I2C_SDA, GPIO_IN);
    sleep_us(10);

    return gpio_get(I2C_SDA) && gpio_get(I2C_SCL);
}

static bool touch_update_config_sensor(int m)
{
    uint8_t addr = MPR121_BASE_ADDR + m;
    bool ok = true;

    ok = mpr121_debounce(addr,
                         mai_cfg->sense.debounce_touch,
                         mai_cfg->sense.debounce_release) && ok;
    ok = mpr121_sense(addr,
                      mai_cfg->sense.global,
                      (int8_t*)unmap_sense_to_raw((const int8_t*)mai_cfg->sense.zones) + m * 12,
                      sensor_electrode_count(m)) && ok;
    ok = mpr121_filter(addr,
                       mai_cfg->sense.filter >> 6,
                       (mai_cfg->sense.filter >> 4) & 0x03,
                       mai_cfg->sense.filter & 0x07) && ok;

    sensor_ok[m] = ok;
    return ok;
}

static bool all_baselines_ready(void)
{
    for (int m = 0; m < 3; m++) {
        if (!mpr121_baseline_ready(MPR121_BASE_ADDR + m, sensor_electrode_count(m))) {
            return false;
        }
    }
    return true;
}

static void touch_recovery_begin(void)
{
    touch_stats.bus_recoveries++;
    clear_touch_output();
    baseline_attempts = 0;
    bus_rec_state = BUS_REC_DEINIT;
}

static bool touch_recovery_init_sensor(int m)
{
    uint8_t addr = MPR121_BASE_ADDR + m;

    if (!mpr121_init(addr)) {
        touch_stats.init_failures[m]++;
        sensor_ok[m] = false;
        return false;
    }

    sensor_ok[m] = true;
    return true;
}

static void touch_recovery_step(void)
{
    switch (bus_rec_state) {
        case BUS_REC_IDLE:
            break;

        case BUS_REC_DEINIT:
            i2c_deinit(I2C_PORT);
            bus_rec_state = BUS_REC_UNSTICK;
            break;

        case BUS_REC_UNSTICK:
            if (!i2c_unstick_bus()) {
                touch_stats.bus_recovery_failures++;
                bus_rec_state = BUS_REC_RETRY;
                bus_rec_next_step = make_timeout_time_ms(RECOVERY_RETRY_BACKOFF_MS);
                break;
            }
            bus_rec_state = BUS_REC_REINIT_HW;
            break;

        case BUS_REC_REINIT_HW:
            i2c_hw_init();
            bus_rec_state = BUS_REC_INIT_SENSOR_0;
            break;

        case BUS_REC_INIT_SENSOR_0:
            touch_recovery_init_sensor(0);
            bus_rec_state = BUS_REC_INIT_SENSOR_1;
            break;

        case BUS_REC_INIT_SENSOR_1:
            touch_recovery_init_sensor(1);
            bus_rec_state = BUS_REC_INIT_SENSOR_2;
            break;

        case BUS_REC_INIT_SENSOR_2:
            touch_recovery_init_sensor(2);
            baseline_attempts = 0;
            bus_rec_state = BUS_REC_WAIT_BASELINE;
            bus_rec_next_step = make_timeout_time_ms(10);
            break;

        case BUS_REC_WAIT_BASELINE:
            if (absolute_time_diff_us(get_absolute_time(), bus_rec_next_step) > 0) {
                return;
            }

            if (all_baselines_ready()) {
                bus_rec_state = BUS_REC_APPLY_CONFIG;
            } else if (++baseline_attempts >= BASELINE_MAX_ATTEMPTS) {
                bus_rec_state = BUS_REC_APPLY_CONFIG;
            } else {
                bus_rec_next_step = make_timeout_time_ms(10);
            }
            break;

        case BUS_REC_APPLY_CONFIG:
            for (int m = 0; m < 3; m++) {
                touch_update_config_sensor(m);
            }
            bus_rec_state = BUS_REC_VERIFY;
            break;

        case BUS_REC_VERIFY: {
            bool all_ok = true;
            for (int m = 0; m < 3; m++) {
                uint8_t addr = MPR121_BASE_ADDR + m;
                if (!mpr121_verify(addr)) {
                    touch_stats.verify_failures[m]++;
                    sensor_ok[m] = false;
                    all_ok = false;
                } else {
                    sensor_ok[m] = true;
                }
            }

            if (all_ok) {
                touch_stats.bus_recovery_successes++;
                consecutive_bus_failures = 0;
                nfc_reinit_pending = true;
                bus_rec_state = BUS_REC_IDLE;
            } else {
                touch_stats.bus_recovery_failures++;
                bus_rec_state = BUS_REC_RETRY;
                bus_rec_next_step = make_timeout_time_ms(RECOVERY_RETRY_BACKOFF_MS);
            }
            break;
        }

        case BUS_REC_RETRY:
            if (absolute_time_diff_us(get_absolute_time(), bus_rec_next_step) > 0) {
                return;
            }
            baseline_attempts = 0;
            clear_touch_output();
            bus_rec_state = BUS_REC_DEINIT;
            break;
    }
}

static bool health_check_due(void)
{
    return absolute_time_diff_us(get_absolute_time(), next_health_check) <= 0;
}

static void perform_one_health_check_step(void)
{
    uint8_t oor = 0;
    uint8_t addr = MPR121_BASE_ADDR + health_sensor;

    if (!mpr121_read_reg(addr, 0x02, &oor)) {
        touch_stats.read_failures[health_sensor]++;
    }

    health_sensor = (health_sensor + 1) % 3;
    next_health_check = make_timeout_time_ms(HEALTH_CHECK_INTERVAL_MS);
    (void)oor;
}

static void remap_reading(void)
{
    uint64_t map = 0;
    for (int m = 0; m < 3; m++) {
        for (int i = 0; i < 12; i++) {
            if (touch[m] & (1 << i)) {
                map |= 1ULL << touch_map[m * 12 + i];
            }
        }
    }
    touch_reading = map;
}

static void touch_stat(void)
{
    static uint64_t last_reading;

    uint64_t just_touched = touch_reading & ~last_reading;
    last_reading = touch_reading;

    for (int i = 0; i < 34; i++) {
        if (just_touched & (1ULL << i)) {
            touch_counts[i]++;
        }
    }
}

void touch_sensor_init()
{
    for (int m = 0; m < 3; m++) {
        if (!mpr121_init(MPR121_BASE_ADDR + m)) {
            touch_stats.init_failures[m]++;
            sensor_ok[m] = false;
        } else {
            sensor_ok[m] = true;
        }
    }
    touch_update_config();
}

void touch_init()
{
    memset(&touch_stats, 0, sizeof(touch_stats));
    bus_rec_state = BUS_REC_IDLE;
    consecutive_bus_failures = 0;
    nfc_reinit_pending = false;
    next_health_check = make_timeout_time_ms(HEALTH_CHECK_INTERVAL_MS);
    health_sensor = 0;

    i2c_hw_init();
    touch_sensor_init();
    memcpy(touch_map, mai_cfg->alt.touch, sizeof(touch_map));
}

const char *touch_key_name(unsigned key)
{
    static char name[3] = { 0 };
    if (key < 18) {
        name[0] = "ABC"[key / 8];
        name[1] = '1' + key % 8;
    } else if (key < 34) {
        name[0] = "DE"[(key - 18) / 8];
        name[1] = '1' + (key - 18) % 8;
    } else {
        return "XX";
    }
    return name;
}

int touch_key_by_name(const char *name)
{
    if (strlen(name) != 2) {
        return -1;
    }
    if (strcasecmp(name, "XX") == 0) {
        return 255;
    }

    int zone = toupper(name[0]) - 'A';
    int id = name[1] - '1';
    if ((zone < 0) || (zone > 4) || (id < 0) || (id > 7)) {
        return -1;
    }
    if ((zone == 2) && (id > 1)) {
        return -1;
    }
    const int offsets[] = { 0, 8, 16, 18, 26 };
    return offsets[zone] + id;
}

int touch_key_channel(unsigned key)
{
    for (int i = 0; i < 36; i++) {
        if (touch_map[i] == key) {
            return i;
        }
    }
    return -1;
}

unsigned touch_key_from_channel(unsigned channel)
{
    if (channel < 36) {
        return touch_map[channel];
    }
    return 0xff;
}

void touch_set_map(unsigned sensor, unsigned key)
{
    if (sensor < 36) {
        touch_map[sensor] = key;
        memcpy(mai_cfg->alt.touch, touch_map, sizeof(mai_cfg->alt.touch));
        config_changed();
    }
}

static bool poll_touched(uint8_t addr, uint16_t *value, int sensor_idx)
{
    if (mpr121_touched_ok(addr, value)) {
        return true;
    }

    sleep_us(50);
    if (mpr121_touched_ok(addr, value)) {
        touch_stats.retry_successes++;
        return true;
    }

    touch_stats.read_failures[sensor_idx]++;
    return false;
}

void touch_update()
{
    if (bus_rec_state != BUS_REC_IDLE) {
        touch_recovery_step();
        clear_touch_output();
        remap_reading();
        touch_stat();
        return;
    }

    uint16_t next_touch[3] = {0};

    for (int m = 0; m < 3; m++) {
        uint8_t addr = MPR121_BASE_ADDR + m;
        uint16_t current_touch = 0;

        if (!poll_touched(addr, &current_touch, m)) {
            touch_stats.poll_failures++;
            consecutive_bus_failures++;
            clear_touch_output();

            if (consecutive_bus_failures >= BUS_FAILURE_THRESHOLD) {
                touch_recovery_begin();
            }

            remap_reading();
            touch_stat();
            return;
        }

        next_touch[m] = current_touch & 0x0fff;
        sensor_ok[m] = true;
    }

    consecutive_bus_failures = 0;
    memcpy(touch, next_touch, sizeof(touch));

    if (health_check_due()) {
        perform_one_health_check_step();
    }

    remap_reading();
    touch_stat();
}

bool touch_sensor_ok(unsigned i)
{
    if (i < 3) {
        return sensor_ok[i];
    }
    return false;
}

const touch_i2c_stats_t *touch_i2c_stats(void)
{
    return &touch_stats;
}

bool touch_consume_nfc_reinit_request(void)
{
    if (!nfc_reinit_pending) {
        return false;
    }
    nfc_reinit_pending = false;
    return true;
}

const uint16_t *touch_raw()
{
    static uint16_t readout[36] = {0};
    uint16_t buf[36] = {0};

    for (int i = 0; i < 3; i++) {
        mpr121_raw(MPR121_BASE_ADDR + i, buf + i * 12, 12);
    }
    memcpy(readout, buf, sizeof(readout));

    return readout;
}

const uint16_t *map_raw_to_zones(const uint16_t* raw)
{
    static uint16_t zones[36];

    for (int i = 0; i < 34; i++) {
        zones[touch_map[i]] = raw[i];
    }

    return zones;
}

const int8_t *unmap_sense_to_raw(const int8_t* memsense)
{
    static int8_t outsense[36];
    for (int i = 0; i < 34; i++) {
        outsense[i] = memsense[touch_map[i]];
    }
    return outsense;
}

bool touch_touched(unsigned key)
{
    if (key >= 34) {
        return 0;
    }
    return touch_reading & (1ULL << key);
}

uint64_t touch_touchmap()
{
    return touch_reading;
}

unsigned touch_count(unsigned key)
{
    if (key >= 34) {
        return 0;
    }
    return touch_counts[key];
}

void touch_reset_stat()
{
    memset(touch_counts, 0, sizeof(touch_counts));
}

void touch_update_config()
{
    for (int m = 0; m < 3; m++) {
        touch_update_config_sensor(m);
    }
}
