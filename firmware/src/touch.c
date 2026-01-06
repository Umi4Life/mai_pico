/*
 * Mai Pico Touch Keys
 * WHowe <github.com/whowechina>
 * 
 */

#include "touch.h"

#include <stdint.h>
#include <stdlib.h>
#include <ctype.h>
#include <stdbool.h>

#include "bsp/board.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"

#include "board_defs.h"

#include "config.h"
#include "mpr121.h"
const int8_t *unmap_sense_to_raw(const int8_t* memsense);

static uint16_t touch[3];
static unsigned touch_counts[36];
static bool sensor_ok[3];
static bool need_reconfig[3];
static int all_fail_count = 0;
typedef enum {
    REC_IDLE = 0,
    REC_UNSTICK,
    REC_REINIT,
    REC_POLL_BASELINE,
    REC_RETRY_READ,
    REC_APPLY_CONFIG
} rec_state_t;

static rec_state_t rec_state[3];
static int rec_attempts[3];

static uint8_t touch_map[] = TOUCH_MAP;

static void i2c_hw_init(void)
{
    i2c_init(I2C_PORT, I2C_FREQ);
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);
}

void touch_sensor_init()
{
    for (int m = 0; m < 3; m++) {
        mpr121_init(MPR121_BASE_ADDR + m);
    }
    touch_update_config();
}

void touch_init()
{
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
        return -1; // C1 and C2 only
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

static uint64_t touch_reading;

static void remap_reading()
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

static void touch_stat()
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

/*
 * Try to unstuck the I2C bus by deinit, toggling SCL as GPIO up to 9 times,
 * then generate a STOP sequence. This helps slaves release SDA.
 */
static void deinit_i2c_and_unstick_bus(void)
{
    i2c_deinit(I2C_PORT);

    // Switch pins to SIO (GPIO) to bit-bang
    gpio_set_function(I2C_SCL, GPIO_FUNC_SIO);
    gpio_set_function(I2C_SDA, GPIO_FUNC_SIO);

    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);

    gpio_set_dir(I2C_SCL, GPIO_OUT);
    gpio_set_dir(I2C_SDA, GPIO_IN);

    for (int i = 0; i < 9; i++) {
        gpio_put(I2C_SCL, 0);
        sleep_ms(1);
        gpio_put(I2C_SCL, 1);
        sleep_ms(1);
    }

    // Generate STOP: SDA low, SCL high, SDA high
    gpio_set_dir(I2C_SDA, GPIO_OUT);
    gpio_put(I2C_SDA, 0);
    sleep_ms(1);
    gpio_put(I2C_SCL, 1);
    sleep_ms(1);
    gpio_put(I2C_SDA, 1);
    sleep_ms(1);
}

static void touch_update_config_sensor(int m)
{
    mpr121_debounce(MPR121_BASE_ADDR + m,
                    mai_cfg->sense.debounce_touch,
                    mai_cfg->sense.debounce_release);
    mpr121_sense(MPR121_BASE_ADDR + m,
                 mai_cfg->sense.global,
                 (int8_t*)unmap_sense_to_raw((const int8_t*)mai_cfg->sense.zones) + m * 12,
                 m != 2 ? 12 : 10);
    mpr121_filter(MPR121_BASE_ADDR + m,
                  mai_cfg->sense.filter >> 6,
                  (mai_cfg->sense.filter >> 4) & 0x03,
                  mai_cfg->sense.filter & 0x07);
}

static bool probe_all_zero(int m, int num)
{
    uint16_t rawprobe[12] = {0};
    if (!mpr121_raw(MPR121_BASE_ADDR + m, rawprobe, num)) return true;
    for (int i = 0; i < num; i++) {
        if (rawprobe[i] != 0) return false;
    }
    return true;
}

static void start_recovery(int m)
{
    rec_state[m] = REC_UNSTICK;
    rec_attempts[m] = 0;
    sensor_ok[m] = false;
    touch[m] = 0;
}

static void recovery_unstick_step(int m)
{
    deinit_i2c_and_unstick_bus();
    rec_state[m] = REC_REINIT;
}

static void recovery_reinit_step(int m)
{
    i2c_hw_init();
    mpr121_init(MPR121_BASE_ADDR + m);
    rec_state[m] = REC_POLL_BASELINE;
    rec_attempts[m] = 0;
}

static void recovery_poll_baseline_step(int m, int num)
{
    if (mpr121_baseline_ready(MPR121_BASE_ADDR + m, num)) {
        rec_state[m] = REC_RETRY_READ;
    } else {
        rec_attempts[m]++;
        if (rec_attempts[m] >= 10) rec_state[m] = REC_RETRY_READ;
    }
}

static bool recovery_retry_read_step(int m, uint16_t *out_t)
{
    uint16_t tr = 0;
    bool ok2 = mpr121_touched_ok(MPR121_BASE_ADDR + m, &tr);
    if (ok2) {
        *out_t = tr;
        need_reconfig[m] = true;
        rec_state[m] = REC_APPLY_CONFIG;
        sensor_ok[m] = true;
        touch[m] = (tr & 0x0fff);
        return true;
    } else {
        rec_state[m] = REC_IDLE;
        sensor_ok[m] = false;
        touch[m] = 0;
        return false;
    }
}

static void recovery_apply_config_step(int m)
{
    touch_update_config_sensor(m);
    rec_state[m] = REC_IDLE;
    need_reconfig[m] = false;
    sensor_ok[m] = true;
}

static void full_bus_recovery(void)
{
    // Deinit + unstick
    deinit_i2c_and_unstick_bus();

    // Re-init bus and all sensors
    i2c_hw_init();
    for (int m = 0; m < 3; m++) {
        mpr121_init(MPR121_BASE_ADDR + m);
    }

    // Give sensors time to autocalibrate: poll baseline readiness a few times
    for (int attempt = 0; attempt < 20; attempt++) {
        bool any_ready = false;
        for (int m = 0; m < 3; m++) {
            int num = (m != 2) ? 12 : 10;
            if (mpr121_baseline_ready(MPR121_BASE_ADDR + m, num)) {
                any_ready = true;
                break;
            }
        }
        if (any_ready) break;
        sleep_ms(10);
    }

    // Apply per-sensor config only to sensors that return non-all-zero raw data
    for (int m = 0; m < 3; m++) {
        int num = (m != 2) ? 12 : 10;
        uint16_t rawprobe[12] = {0};
        if (mpr121_raw(MPR121_BASE_ADDR + m, rawprobe, num)) {
            bool all_zero = true;
            for (int i = 0; i < num; i++) {
                if (rawprobe[i] != 0) { all_zero = false; break; }
            }
            if (!all_zero) {
                touch_update_config_sensor(m);
                sensor_ok[m] = true;
                rec_state[m] = REC_IDLE;
                rec_attempts[m] = 0;
            }
        }
    }
}

void touch_update()
{
    for (int m = 0; m < 3; m++) {
        need_reconfig[m] = false;

        uint16_t t = 0;
        bool ok = mpr121_touched_ok(MPR121_BASE_ADDR + m, &t);
        int num = (m != 2) ? 12 : 10;

        if (ok && !probe_all_zero(m, num)) {
            rec_state[m] = REC_IDLE;
            rec_attempts[m] = 0;
            sensor_ok[m] = true;
            touch[m] = (t & 0x0fff);
            continue;
        }

        /* problem detected -> advance state machine one step */
        switch (rec_state[m]) {
            case REC_IDLE:
                start_recovery(m);
                break;
            case REC_UNSTICK:
                recovery_unstick_step(m);
                break;
            case REC_REINIT:
                recovery_reinit_step(m);
                break;
            case REC_POLL_BASELINE:
                recovery_poll_baseline_step(m, num);
                break;
            case REC_RETRY_READ:
                recovery_retry_read_step(m, &t);
                break;
            case REC_APPLY_CONFIG:
                recovery_apply_config_step(m);
                break;
            }
    }

    // global failure detector/recovery
    bool any_ok = false;
    for (int m = 0; m < 3; m++) if (sensor_ok[m]) { any_ok = true; break; }

    if (!any_ok) {
        all_fail_count++;
        if (all_fail_count >= 3) {
            full_bus_recovery();
            all_fail_count = 0;
        }
    } else {
        all_fail_count = 0;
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

const uint16_t *touch_raw()
{
    static uint16_t readout[36] = {0};
    // Do not use readout as buffer directly, update readout with buffer when operation finishes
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
    for(int i = 0; i < 34; i++) {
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
