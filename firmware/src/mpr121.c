/*
 * MPR121 Captive Touch Sensor
 * WHowe <github.com/whowechina>
 *
 */

#include <stdint.h>

#include "hardware/i2c.h"
#include "pico/stdlib.h"

#include "board_defs.h"
#include "mpr121.h"

#define IO_TIMEOUT_US 3000

#define TOUCH_THRESHOLD_BASE 22
#define RELEASE_THRESHOLD_BASE 15

#define MPR121_TOUCH_STATUS_REG 0x00
#define MPR121_OUT_OF_RANGE_STATUS_0_REG 0x02
#define MPR121_ELECTRODE_FILTERED_DATA_REG 0x04
#define MPR121_BASELINE_VALUE_REG 0x1E
#define MPR121_DEBOUNCE_REG 0x5B
#define MPR121_AFE_CONFIG_REG 0x5C
#define MPR121_FILTER_CONFIG_REG 0x5D
#define MPR121_ELECTRODE_CONFIG_REG 0x5E
#define MPR121_AUTOCONFIG_CONTROL_0_REG 0x7B
#define MPR121_SOFT_RESET_REG 0x80

static bool write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
    uint8_t buf[] = {reg, val};

    int rc = i2c_write_blocking_until(
        I2C_PORT,
        addr,
        buf,
        sizeof(buf),
        false,
        make_timeout_time_us(IO_TIMEOUT_US)
    );

    return rc == (int)sizeof(buf);
}

static bool read_reg(uint8_t addr, uint8_t reg, uint8_t *value)
{
    int rc = i2c_write_blocking_until(
        I2C_PORT,
        addr,
        &reg,
        1,
        true,
        make_timeout_time_us(IO_TIMEOUT_US)
    );

    if (rc != 1) {
        return false;
    }

    rc = i2c_read_blocking_until(
        I2C_PORT,
        addr,
        value,
        1,
        false,
        make_timeout_time_us(IO_TIMEOUT_US)
    );

    return rc == 1;
}

bool mpr121_read_reg(uint8_t addr, uint8_t reg, uint8_t *value)
{
    return read_reg(addr, reg, value);
}

static bool mpr121_read_many(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n)
{
    int rc = i2c_write_blocking_until(
        I2C_PORT,
        addr,
        &reg,
        1,
        true,
        make_timeout_time_us(IO_TIMEOUT_US)
    );

    if (rc != 1) {
        return false;
    }

    rc = i2c_read_blocking_until(
        I2C_PORT,
        addr,
        buf,
        n,
        false,
        make_timeout_time_us(IO_TIMEOUT_US * n)
    );

    return rc == (int)n;
}

static bool mpr121_read_many16(uint8_t addr, uint8_t reg, uint16_t *buf, size_t n)
{
    uint8_t vals[n * 2];
    if (!mpr121_read_many(addr, reg, vals, n * 2)) {
        return false;
    }

    for (size_t i = 0; i < n; i++) {
        buf[i] = (uint16_t)((vals[i * 2 + 1] << 8) | vals[i * 2]);
    }
    return true;
}

bool mpr121_init(uint8_t i2c_addr)
{
    if (!write_reg(i2c_addr, MPR121_SOFT_RESET_REG, 0x63)) {
        return false;
    }

    if (!write_reg(i2c_addr, 0x2B, 1)) return false;
    if (!write_reg(i2c_addr, 0x2C, 1)) return false;
    if (!write_reg(i2c_addr, 0x2D, 1)) return false;
    if (!write_reg(i2c_addr, 0x2E, 1)) return false;
    if (!write_reg(i2c_addr, 0x2F, 1)) return false;
    if (!write_reg(i2c_addr, 0x30, 1)) return false;
    if (!write_reg(i2c_addr, 0x31, 6)) return false;
    if (!write_reg(i2c_addr, 0x32, 12)) return false;
    if (!write_reg(i2c_addr, 0x33, 1)) return false;
    if (!write_reg(i2c_addr, 0x34, 8)) return false;
    if (!write_reg(i2c_addr, 0x35, 30)) return false;

    for (int i = 0; i < 12; i++) {
        if (!write_reg(i2c_addr, 0x41 + i * 2, TOUCH_THRESHOLD_BASE)) return false;
        if (!write_reg(i2c_addr, 0x42 + i * 2, RELEASE_THRESHOLD_BASE)) return false;
    }

    if (!write_reg(i2c_addr, MPR121_DEBOUNCE_REG, 0x00)) return false;
    if (!write_reg(i2c_addr, MPR121_AFE_CONFIG_REG, 0b00010000)) return false;
    if (!write_reg(i2c_addr, MPR121_FILTER_CONFIG_REG, MPR121_INIT_FILTER_CONFIG)) {
        return false;
    }
    if (!write_reg(i2c_addr, MPR121_ELECTRODE_CONFIG_REG, 0x80)) return false;
    if (!write_reg(i2c_addr, MPR121_AUTOCONFIG_CONTROL_0_REG, 0b00001011)) {
        return false;
    }

    const uint8_t usl = 255;
    if (!write_reg(i2c_addr, 0x7D, usl)) return false;
    if (!write_reg(i2c_addr, 0x7E, (uint8_t)(usl * 0.65f))) return false;
    if (!write_reg(i2c_addr, 0x7F, (uint8_t)(usl * 0.9f))) return false;
    if (!write_reg(i2c_addr, MPR121_ELECTRODE_CONFIG_REG, MPR121_INIT_ELECTRODE_CONFIG)) {
        return false;
    }

    return true;
}

bool mpr121_verify(uint8_t addr)
{
    uint8_t electrode_cfg = 0;

    if (!read_reg(addr, MPR121_ELECTRODE_CONFIG_REG, &electrode_cfg)) {
        return false;
    }

    if ((electrode_cfg & 0x80) == 0) {
        return false;
    }

    uint16_t touched = 0;
    return mpr121_touched_ok(addr, &touched);
}

uint16_t mpr121_touched(uint8_t addr)
{
    uint16_t touched = 0;
    if (!mpr121_touched_ok(addr, &touched)) {
        return 0;
    }
    return touched;
}

bool mpr121_touched_ok(uint8_t addr, uint16_t *touched)
{
    return mpr121_read_many16(addr, MPR121_TOUCH_STATUS_REG, touched, 1);
}

bool mpr121_touched_retry(uint8_t addr, uint16_t *touched)
{
    if (mpr121_touched_ok(addr, touched)) {
        return true;
    }

    sleep_us(50);
    return mpr121_touched_ok(addr, touched);
}

static bool mpr121_read_baseline(uint8_t addr, uint8_t *buf, size_t n)
{
    return mpr121_read_many(addr, MPR121_BASELINE_VALUE_REG, buf, n);
}

bool mpr121_baseline_ready(uint8_t addr, int num)
{
    uint8_t b[12];
    if (num > 12) {
        num = 12;
    }
    if (!mpr121_read_baseline(addr, b, num)) {
        return false;
    }

    int zeros = 0;
    int ffs = 0;
    for (int i = 0; i < num; i++) {
        if (b[i] == 0x00) {
            zeros++;
        }
        if (b[i] == 0xFF) {
            ffs++;
        }
    }

    if (zeros == num || ffs == num) {
        return false;
    }
    return true;
}

bool mpr121_raw(uint8_t addr, uint16_t *raw, int num)
{
    return mpr121_read_many16(addr, MPR121_ELECTRODE_FILTERED_DATA_REG, raw, num);
}

static bool mpr121_stop(uint8_t addr, uint8_t *ecr)
{
    if (!read_reg(addr, MPR121_ELECTRODE_CONFIG_REG, ecr)) {
        return false;
    }
    return write_reg(addr, MPR121_ELECTRODE_CONFIG_REG, *ecr & 0xC0);
}

static bool mpr121_resume(uint8_t addr, uint8_t ecr)
{
    return write_reg(addr, MPR121_ELECTRODE_CONFIG_REG, ecr);
}

bool mpr121_filter(uint8_t addr, uint8_t ffi, uint8_t sfi, uint8_t esi)
{
    uint8_t ecr = 0;
    if (!mpr121_stop(addr, &ecr)) {
        return false;
    }

    uint8_t afe = 0;
    if (!read_reg(addr, MPR121_AFE_CONFIG_REG, &afe)) {
        return false;
    }
    if (!write_reg(addr, MPR121_AFE_CONFIG_REG, (afe & 0x3f) | (ffi << 6))) {
        return false;
    }

    uint8_t acc = 0;
    if (!read_reg(addr, MPR121_AUTOCONFIG_CONTROL_0_REG, &acc)) {
        return false;
    }
    if (!write_reg(addr, MPR121_AUTOCONFIG_CONTROL_0_REG, (acc & 0x3f) | (ffi << 6))) {
        return false;
    }

    uint8_t fcr = 0;
    if (!read_reg(addr, MPR121_FILTER_CONFIG_REG, &fcr)) {
        return false;
    }
    if (!write_reg(addr, MPR121_FILTER_CONFIG_REG,
                   (fcr & 0xe0) | ((sfi & 3) << 3) | (esi & 7))) {
        return false;
    }

    return mpr121_resume(addr, ecr);
}

bool mpr121_sense(uint8_t addr, int8_t sense, int8_t *sense_keys, int num)
{
    uint8_t ecr = 0;
    if (!mpr121_stop(addr, &ecr)) {
        return false;
    }

    for (int i = 0; i < num; i++) {
        int8_t delta = sense + sense_keys[i];
        if (!write_reg(addr, 0x41 + i * 2, (uint8_t)(TOUCH_THRESHOLD_BASE - delta))) {
            return false;
        }
        if (!write_reg(addr, 0x42 + i * 2, (uint8_t)(RELEASE_THRESHOLD_BASE - delta / 2))) {
            return false;
        }
    }

    return mpr121_resume(addr, ecr);
}

bool mpr121_debounce(uint8_t addr, uint8_t touch, uint8_t release)
{
    uint8_t ecr = 0;
    if (!mpr121_stop(addr, &ecr)) {
        return false;
    }

    if (!write_reg(addr, MPR121_DEBOUNCE_REG, (release & 0x07) << 4 | (touch & 0x07))) {
        return false;
    }

    return mpr121_resume(addr, ecr);
}
