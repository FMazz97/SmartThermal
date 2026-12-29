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
    b[0] = static_cast<uint8_t>(bits & static_cast<uint32_t>(0xFF));
    b[1] = static_cast<uint8_t>((bits >> 8) & static_cast<uint32_t>(0xFF));
    b[2] = static_cast<uint8_t>((bits >> 16) & static_cast<uint32_t>(0xFF));
    b[3] = static_cast<uint8_t>((bits >> 24) & static_cast<uint32_t>(0xFF));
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
        crc = smart_thermal_crc16_u8(crc, p->levels[i].flags);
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

size_t smart_thermal_fmt_float(char* buf, size_t size, float v, uint8_t decimals) {
    if (buf == NULL || size == 0U) return 0;
    char tmp[20];
    uint8_t n = 0;
    if (!smart_thermal_is_valid(v) || fabsf(v) > 1.0e5f) {
        tmp[n++] = 'n';
        tmp[n++] = 'a';
        tmp[n++] = 'n';
    } else {
        if (decimals > 5U) decimals = 5U;
        uint32_t scale = static_cast<uint32_t>(1);
        for (uint8_t i = 0; i < decimals; i++) scale *= static_cast<uint32_t>(10);
        bool neg = v < 0.0f;
        float a = neg ? -v : v;
        uint32_t x = static_cast<uint32_t>(a * static_cast<float>(scale) + 0.5f);
        uint32_t ip = x / scale;
        uint32_t fp = x % scale;
        char rev[20];
        uint8_t r = 0;
        for (uint8_t i = 0; i < decimals; i++) {
            rev[r++] = static_cast<char>('0' + (fp % static_cast<uint32_t>(10)));
            fp /= static_cast<uint32_t>(10);
        }
        if (decimals > 0U) rev[r++] = '.';
        do {
            rev[r++] = static_cast<char>('0' + (ip % static_cast<uint32_t>(10)));
            ip /= static_cast<uint32_t>(10);
        } while (ip > 0U && r < 18U);
        if (neg && x > 0U) rev[r++] = '-';
        while (r > 0U) tmp[n++] = rev[--r];
    }
    size_t len = (n < size - 1U) ? n : size - 1U;
    memcpy(buf, tmp, len);
    buf[len] = '\0';
    return len;
}

static char st_lower(char c) {
    return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
}

bool smart_thermal_parse_float(const char** pp, float* out) {
    const char* p = *pp;
    if (st_lower(p[0]) == 'n' && st_lower(p[1]) == 'a' && st_lower(p[2]) == 'n') {
        *out = NAN;
        *pp = p + 3;
        return true;
    }
    bool neg = false;
    if (*p == '-' || *p == '+') {
        neg = (*p == '-');
        p++;
    }
    if (*p < '0' || *p > '9') return false;
    uint32_t mant = 0;
    int8_t exp10 = 0;
    uint8_t digits = 0;
    while (*p >= '0' && *p <= '9') {
        if (digits < 9U) {
            mant = mant * static_cast<uint32_t>(10) + static_cast<uint32_t>(*p - '0');
            if (mant != 0U) digits++;
        } else {
            exp10++;
        }
        p++;
    }
    if (*p == '.' || *p == ',') {
        p++;
        if (*p < '0' || *p > '9') return false;
        while (*p >= '0' && *p <= '9') {
            if (digits < 9U) {
                mant = mant * static_cast<uint32_t>(10) + static_cast<uint32_t>(*p - '0');
                if (mant != 0U) digits++;
                exp10--;
            }
            p++;
        }
    }
    float v = static_cast<float>(mant);
    while (exp10 > 0) {
        v *= 10.0f;
        exp10--;
    }
    while (exp10 < 0) {
        v /= 10.0f;
        exp10++;
    }
    *out = neg ? -v : v;
    *pp = p;
    return true;
}

void smart_thermal_bw_u8(smart_thermal_bw* w, uint8_t v) {
    if (!w->ok || w->pos + 1U > w->size) {
        w->ok = false;
        return;
    }
    w->buf[w->pos++] = v;
}

void smart_thermal_bw_u16(smart_thermal_bw* w, uint16_t v) {
    smart_thermal_bw_u8(w, static_cast<uint8_t>(v & 0xFFU));
    smart_thermal_bw_u8(w, static_cast<uint8_t>(v >> 8));
}

void smart_thermal_bw_f32(smart_thermal_bw* w, float v) {
    uint32_t bits = 0;
    memcpy(&bits, &v, sizeof(bits));
    smart_thermal_bw_u16(w, static_cast<uint16_t>(bits & static_cast<uint32_t>(0xFFFF)));
    smart_thermal_bw_u16(w, static_cast<uint16_t>(bits >> 16));
}

uint8_t smart_thermal_br_u8(smart_thermal_br* r) {
    if (!r->ok || r->pos + 1U > r->size) {
        r->ok = false;
        return 0;
    }
    return r->buf[r->pos++];
}

uint16_t smart_thermal_br_u16(smart_thermal_br* r) {
    uint16_t lo = smart_thermal_br_u8(r);
    uint16_t hi = smart_thermal_br_u8(r);
    return static_cast<uint16_t>(lo | static_cast<uint16_t>(hi << 8));
}

float smart_thermal_br_f32(smart_thermal_br* r) {
    uint32_t lo = smart_thermal_br_u16(r);
    uint32_t hi = smart_thermal_br_u16(r);
    uint32_t bits = lo | (hi << 16);
    float v = 0.0f;
    memcpy(&v, &bits, sizeof(v));
    return v;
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
    in.t_return = NAN;
    in.heat_blocked = SMART_THERMAL_HEAT_UNKNOWN;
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
    c->return_hold_min = 60U;
    c->heat_power_on_w = 100.0f;
    c->night_start_min = 22U * 60U;
    c->night_end_min = 5U * 60U;
    c->pulse_dt_c = 15.0f;
    c->pulse_timeout_min = 30U;
    c->init_pulse_hcut = 0.33f;   /* ~15 min pulse with the initial delay and tau */
    c->init_house_tau_h = 25.0f;
    c->init_power_c_h = 2.0f;
    c->init_tau_rad_min = 25.0f;
    c->init_delay_min = 5.0f;
    c->preheat_end_mode = SMART_THERMAL_PREHEAT_END_CONTINUOUS;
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
