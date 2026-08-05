/*
 * MPR121 Captive Touch Sensor
 * WHowe <github.com/whowechina>
 * 
 */

#ifndef MPR121_H
#define MPR121_H

#include <stdbool.h>
#include <stdint.h>

#define MPR121_BASE_ADDR 0x5A

#define MPR121_INIT_FILTER_CONFIG 0x28
#define MPR121_INIT_ELECTRODE_CONFIG 0x8C

bool mpr121_init(uint8_t addr);
bool mpr121_verify(uint8_t addr);
bool mpr121_read_reg(uint8_t addr, uint8_t reg, uint8_t *value);

uint16_t mpr121_touched(uint8_t addr);
bool mpr121_touched_ok(uint8_t addr, uint16_t *touched);
bool mpr121_touched_retry(uint8_t addr, uint16_t *touched);
bool mpr121_baseline_ready(uint8_t addr, int num);
bool mpr121_raw(uint8_t addr, uint16_t *raw, int num);
bool mpr121_filter(uint8_t addr, uint8_t ffi, uint8_t sfi, uint8_t esi);
bool mpr121_sense(uint8_t addr, int8_t sense, int8_t *sense_keys, int num);
bool mpr121_debounce(uint8_t addr, uint8_t touch, uint8_t release);

#endif
