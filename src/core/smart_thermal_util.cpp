/**
 * @file smart_thermal_util.cpp
 * @brief Free helpers: CRC, rounding, defaults, time and inputs builders.
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#include "smart_thermal_util.h"

#include <string.h>

uint16_t smart_thermal_crc16(uint16_t crc, const uint8_t* data, size_t len) {
    for (size_t i = 0; i < len; i++) {
        crc = static_cast<uint16_t>(crc ^ (static_cast<uint16_t>(data[i]) << 8));
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x8000U) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021U);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

uint16_t smart_thermal_crc16_u8(uint16_t crc, uint8_t v) {
    return smart_thermal_crc16(crc, &v, 1);
}

uint16_t smart_thermal_crc16_u16(uint16_t crc, uint16_t v) {
    uint8_t b[2];
    b[0] = static_cast<uint8_t>(v & 0xFFU);
    b[1] = static_cast<uint8_t>(v >> 8);
    return smart_thermal_crc16(crc, b, 2);
}

uint16_t smart_thermal_crc16_f32(uint16_t crc, float v) {
    uint32_t bits = 0;
    memcpy(&bits, &v, sizeof(bits));
    uint8_t b[4];
    b[0] = static_cast<uint8_t>(bits & 0xFFUL);
    b[1] = static_cast<uint8_t>((bits >> 8) & 0xFFUL);
    b[2] = static_cast<uint8_t>((bits >> 16) & 0xFFUL);
    b[3] = static_cast<uint8_t>((bits >> 24) & 0xFFUL);
    return smart_thermal_crc16(crc, b, 4);
}

uint16_t smart_thermal_program_crc(const SMART_THERMAL_Program* p) {
    uint16_t crc = 0xFFFFU;
    crc = smart_thermal_crc16_u16(crc, p->magic);
    crc = smart_thermal_crc16_u16(crc, p->version);
    crc = smart_thermal_crc16_u8(crc, p->level_count);
    uint8_t n = p->level_count;
    if (n > SMART_THERMAL_MAX_LEVELS) n = SMART_THERMAL_MAX_LEVELS;
    for (uint8_t i = 0; i < n; i++) {
        crc = smart_thermal_crc16(crc, reinterpret_cast<const uint8_t*>(p->levels[i].name),
                                  SMART_THERMAL_NAME_LEN);
        crc = smart_thermal_crc16_u16(crc, static_cast<uint16_t>(p->levels[i].temp_dc));
    }
    for (uint8_t d = 0; d < 7; d++) {
        uint8_t c = p->days[d].count;
        crc = smart_thermal_crc16_u8(crc, c);
        if (c > SMART_THERMAL_MAX_POINTS) c = SMART_THERMAL_MAX_POINTS;
        for (uint8_t i = 0; i < c; i++) {
            crc = smart_thermal_crc16_u16(crc, p->days[d].pts[i].minute);
            crc = smart_thermal_crc16_u8(crc, p->days[d].pts[i].level);
        }
    }
    return crc;
}

int16_t smart_thermal_to_dc(float temp_c) {
    float v = temp_c * 10.0f;
    v = (v >= 0.0f) ? (v + 0.5f) : (v - 0.5f);
    return static_cast<int16_t>(v);
}

float smart_thermal_from_dc(int16_t temp_dc) {
    return static_cast<float>(temp_dc) / 10.0f;
}

float smart_thermal_clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

bool smart_thermal_is_valid(float v) {
    return !isnan(v) && !isinf(v);
}

/* ------------------------------------------------------------------------- */

SMART_THERMAL_Time smart_thermal_make_time(uint32_t mono_s, uint8_t wday_sunday0,
                                           uint8_t hour, uint8_t minute) {
    SMART_THERMAL_Time t;
    t.mono_s = mono_s;
    t.flags = SMART_THERMAL_TIME_MONO_OK;
    if (wday_sunday0 <= 6U && hour <= 23U && minute <= 59U) {
        // 0 = Sunday -> 6, 1 = Monday -> 0 ...
        t.dow = static_cast<uint8_t>((wday_sunday0 + 6U) % 7U);
        t.minute_of_day = static_cast<uint16_t>(static_cast<uint16_t>(hour) * 60U + minute);
        t.flags = static_cast<uint8_t>(t.flags | SMART_THERMAL_TIME_LOCAL_OK);
    } else {
        t.dow = 0;
        t.minute_of_day = 0;
    }
    return t;
}

SMART_THERMAL_Inputs smart_thermal_make_inputs(const SMART_THERMAL_Time& time,
                                               float t_room, float t_ext) {
    SMART_THERMAL_Inputs in;
    in.time = time;
    in.t_room = t_room;
    in.t_ext = t_ext;
    in.heat_actual = SMART_THERMAL_HEAT_UNKNOWN;
    in.t_flow = NAN;
    in.heat_power_w = NAN;
    return in;
}

void smart_thermal_default_config(SMART_THERMAL_Config* c) {
    if (c == NULL) return;
    memset(c, 0, sizeof(*c));
    c->arrival_margin_c = 0.5f;
    c->max_preheat_min = 240U;
    c->hyst_low_c = 0.1f;
    c->hyst_high_c = 0.1f;
    c->min_on_s = 0U;
    c->min_off_s = 0U;
    c->antifreeze_c = 5.0f;
    c->end_coast_enable = 1U;
    c->end_margin_c = 0.5f;
    c->short_guard_min = 0U;
    c->short_tol_c = 1.0f;
    c->window_enable = 1U;
    c->window_slope_c_h = 3.0f;
    c->window_drop_c = 0.25f;
    c->window_timeout_min = 30U;
    c->anomaly_hold_min_min = 60U;
    c->anomaly_hold_max_min = 120U;
    c->workday_mask = SMART_THERMAL_WEEKDAYS;
    c->ext_stale_min = 30U;
    c->room_fault_min = 3U;
    c->fault_mode = SMART_THERMAL_FAULT_OFF;
    c->fault_on_min = 10U;
    c->fault_period_min = 60U;
    c->fallback_setpoint_c = 18.0f;
    c->basic_preheat_min = 60U;
    c->t_flow_c = 0.0f;
    c->gain_profile_weight = 0.5f;
    c->learning_enable = 1U;
    c->conf_min = 30U;
    c->force_max_c = 0.0f;
    c->heat_power_on_w = 100.0f;
    c->init_house_tau_h = 25.0f;
    c->init_power_c_h = 2.0f;
    c->init_tau_rad_min = 25.0f;
    c->init_delay_min = 5.0f;
}

void smart_thermal_program_init(SMART_THERMAL_Program* p) {
    if (p == NULL) return;
    memset(p, 0, sizeof(*p));
    p->magic = SMART_THERMAL_PROGRAM_MAGIC;
    p->version = SMART_THERMAL_PROGRAM_VERSION;
}

void smart_thermal_program_seal(SMART_THERMAL_Program* p) {
    if (p == NULL) return;
    p->magic = SMART_THERMAL_PROGRAM_MAGIC;
    p->version = SMART_THERMAL_PROGRAM_VERSION;
    p->crc = smart_thermal_program_crc(p);
}
