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

/**
 * Format v with a fixed number of decimals (0..5) into buf; "nan" when not finite.
 * printf("%f") is not available on AVR. @return written length.
 */
size_t smart_thermal_fmt_float(char* buf, size_t size, float v, uint8_t decimals);

/**
 * Parse "[+-]digits[.digits]" ('.' or ',') or "nan" (any case). Advances *pp.
 * @return false on syntax error (*pp unchanged).
 */
bool smart_thermal_parse_float(const char** pp, float* out);

/* Portable little-endian byte writer / reader (bounds checked). */
typedef struct {
    uint8_t* buf;
    size_t   size;
    size_t   pos;
    bool     ok;
} smart_thermal_bw;

typedef struct {
    const uint8_t* buf;
    size_t         size;
    size_t         pos;
    bool           ok;
} smart_thermal_br;

void smart_thermal_bw_u8(smart_thermal_bw* w, uint8_t v);
void smart_thermal_bw_u16(smart_thermal_bw* w, uint16_t v);
void smart_thermal_bw_f32(smart_thermal_bw* w, float v);
uint8_t smart_thermal_br_u8(smart_thermal_br* r);
uint16_t smart_thermal_br_u16(smart_thermal_br* r);
float smart_thermal_br_f32(smart_thermal_br* r);

#endif /* SMART_THERMAL_UTIL_H */
