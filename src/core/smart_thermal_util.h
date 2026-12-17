/**
 * @file smart_thermal_util.h
 * @brief Internal helpers (CRC, rounding, small math). Not part of the public API.
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#ifndef SMART_THERMAL_UTIL_H
#define SMART_THERMAL_UTIL_H

#include "smart_thermal_types.h"

/** CRC-16/CCITT-FALSE, init 0xFFFF. */
uint16_t smart_thermal_crc16(uint16_t crc, const uint8_t* data, size_t len);
uint16_t smart_thermal_crc16_u8(uint16_t crc, uint8_t v);
uint16_t smart_thermal_crc16_u16(uint16_t crc, uint16_t v);   /* little endian */
uint16_t smart_thermal_crc16_f32(uint16_t crc, float v);      /* IEEE-754 bits, little endian */

/** Field-wise CRC of a program (padding independent). */
uint16_t smart_thermal_program_crc(const SMART_THERMAL_Program* p);

/** °C -> tenths of °C, rounded half away from zero. */
int16_t smart_thermal_to_dc(float temp_c);

/** tenths of °C -> °C. */
float smart_thermal_from_dc(int16_t temp_dc);

float smart_thermal_clampf(float v, float lo, float hi);

/** true when v is a finite number. */
bool smart_thermal_is_valid(float v);

#endif /* SMART_THERMAL_UTIL_H */
