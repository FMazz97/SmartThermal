/**
 * @file smart_thermal_text.cpp
 * @brief Text format of the weekly program (parse_line / print_program).
 *
 *   L <name> <temp>                    create or modify a level, e.g. "L Comfort 21.0"
 *   L <name> <temp> nopre              ... never preheated (design §18.6)
 *   D <days> hh:mm=<level> ...         replace the listed days, e.g.
 *                                      "D Mon-Fri 06:00=Comfort 08:30=Eco 22:30=Night"
 *   D <days> -                         clear the listed days
 *   # comment                          ignored, like empty lines
 *
 * <days>: Mon Tue Wed Thu Fri Sat Sun (case insensitive) or 1..7 (1 = Monday), ranges
 * "Mon-Fri", lists "Sat,Sun", or "All". <level>: name, index, or OFF.
 * Exclude this file from the build with -D SMART_THERMAL_NO_TEXT.
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#include "smart_thermal_schedule.h"
#include "smart_thermal_util.h"

#ifndef SMART_THERMAL_NO_TEXT

#include <string.h>

static const char ST_DAY_NAMES[7][4] = {"Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"};

static char st_up(char c) {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 'a' + 'A') : c;
}

static bool st_is_space(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

static bool st_is_digit(char c) {
    return c >= '0' && c <= '9';
}

static const char* st_skip_spaces(const char* p) {
    while (st_is_space(*p)) p++;
    return p;
}

/** Day token: "Mon".."Sun" or "1".."7". @return 0..6, or -1. Advances *pp on success. */
static int8_t st_parse_day(const char** pp) {
    const char* p = *pp;
    if (st_is_digit(p[0]) && !st_is_digit(p[1])) {
        if (p[0] >= '1' && p[0] <= '7') {
            *pp = p + 1;
            return static_cast<int8_t>(p[0] - '1');
        }
        return -1;
    }
    for (uint8_t d = 0; d < 7U; d++) {
        if (st_up(p[0]) == st_up(ST_DAY_NAMES[d][0]) && st_up(p[1]) == st_up(ST_DAY_NAMES[d][1]) &&
            st_up(p[2]) == st_up(ST_DAY_NAMES[d][2])) {
            *pp = p + 3;
            return static_cast<int8_t>(d);
        }
    }
    return -1;
}

/** Days list: item(,item)* where item = day | day-day | All. @return mask, 0 on error. */
static uint8_t st_parse_days(const char** pp) {
    const char* p = *pp;
    uint8_t mask = 0;
    while (true) {
        if (st_up(p[0]) == 'A' && st_up(p[1]) == 'L' && st_up(p[2]) == 'L') {
            mask = SMART_THERMAL_ALL_DAYS;
            p += 3;
        } else {
            int8_t a = st_parse_day(&p);
            if (a < 0) {
                *pp = p;
                return 0;
            }
            int8_t b = a;
            if (*p == '-') {
                p++;
                b = st_parse_day(&p);
                if (b < 0) {
                    *pp = p;
                    return 0;
                }
            }
            // forward range, wrapping (Sat-Mon = Sat, Sun, Mon)
            uint8_t d = static_cast<uint8_t>(a);
            while (true) {
                mask = static_cast<uint8_t>(mask | SMART_THERMAL_DAY_BIT(d));
                if (d == static_cast<uint8_t>(b)) break;
                d = static_cast<uint8_t>((d + 1U) % 7U);
            }
        }
        if (*p == ',') {
            p++;
            continue;
        }
        break;
    }
    *pp = p;
    return mask;
}

/** Temperature with up to 2 decimals ('.' or ','). @return false on syntax error. */
static bool st_parse_temp(const char** pp, float* out) {
    const char* p = *pp;
    bool neg = false;
    if (*p == '-' || *p == '+') {
        neg = (*p == '-');
        p++;
    }
    if (!st_is_digit(*p)) return false;
    int32_t hundredths = 0;
    uint8_t int_digits = 0;
    while (st_is_digit(*p)) {
        if (++int_digits > 3U) return false;
        hundredths = hundredths * 10 + static_cast<int32_t>(*p - '0');
        p++;
    }
    hundredths *= 100;
    if (*p == '.' || *p == ',') {
        p++;
        if (!st_is_digit(*p)) return false;
        hundredths += static_cast<int32_t>(*p - '0') * 10;
        p++;
        if (st_is_digit(*p)) {
            hundredths += static_cast<int32_t>(*p - '0');
            p++;
        }
        if (st_is_digit(*p)) return false;
    }
    float v = static_cast<float>(hundredths) / 100.0f;
    *out = neg ? -v : v;
    *pp = p;
    return true;
}

/** Copy a token (until space or end) into buf. @return token length, 0 if too long. */
static uint8_t st_copy_token(const char* p, char* buf, uint8_t size, char stop) {
    uint8_t n = 0;
    while (p[n] != '\0' && !st_is_space(p[n]) && p[n] != stop) {
        if (n + 1U >= size) return 0;
        buf[n] = p[n];
        n++;
    }
    buf[n] = '\0';
    return n;
}

SMART_THERMAL_Err smart_thermal_schedule::parse_line(const char* line, uint8_t* err_pos) {
    if (err_pos != NULL) *err_pos = 0;
    if (line == NULL) return SMART_THERMAL_ERR_ARG;
    const char* p = st_skip_spaces(line);
#define ST_FAIL(code, at)                                                       \
    do {                                                                        \
        if (err_pos != NULL) *err_pos = static_cast<uint8_t>((at) - line);      \
        return (code);                                                          \
    } while (0)

    if (*p == '\0' || *p == '#') return SMART_THERMAL_OK;
    const char* cmd_at = p;
    char cmd = st_up(*p);
    p++;
    if (!st_is_space(*p)) ST_FAIL(SMART_THERMAL_ERR_SYNTAX, p);
    p = st_skip_spaces(p);

    if (cmd == 'L') {
        char name[SMART_THERMAL_NAME_LEN];
        const char* name_at = p;
        uint8_t n = st_copy_token(p, name, sizeof(name), '\0');
        if (n == 0U) ST_FAIL(SMART_THERMAL_ERR_LEVEL, name_at);
        p = st_skip_spaces(p + n);
        const char* temp_at = p;
        float t = 0.0f;
        if (!st_parse_temp(&p, &t)) ST_FAIL(SMART_THERMAL_ERR_SYNTAX, temp_at);
        p = st_skip_spaces(p);
        uint8_t flags = 0;
        if (st_up(p[0]) == 'N' && st_up(p[1]) == 'O' && st_up(p[2]) == 'P' && st_up(p[3]) == 'R' &&
            st_up(p[4]) == 'E' && (p[5] == '\0' || p[5] == ' ' || p[5] == '\t' || p[5] == '#')) {
            flags = SMART_THERMAL_LEVEL_NOPRE;  // never preheated (design §18.6)
            p = st_skip_spaces(p + 5);
        }
        if (*p != '\0' && *p != '#') ST_FAIL(SMART_THERMAL_ERR_SYNTAX, p);
        if (t < SMART_THERMAL_TEMP_MIN_C || t > SMART_THERMAL_TEMP_MAX_C) {
            ST_FAIL(SMART_THERMAL_ERR_TEMP_RANGE, temp_at);
        }
        int8_t idx = find_level(name);
        if (idx >= 0) {
            if (!set_level(static_cast<uint8_t>(idx), NULL, t)) {
                ST_FAIL(SMART_THERMAL_ERR_TEMP_RANGE, temp_at);
            }
            set_level_flags(static_cast<uint8_t>(idx), flags);
            return SMART_THERMAL_OK;
        }
        if (_level_count >= SMART_THERMAL_MAX_LEVELS) ST_FAIL(SMART_THERMAL_ERR_COUNT, name_at);
        idx = add_level(name, t);
        if (idx < 0) ST_FAIL(SMART_THERMAL_ERR_LEVEL, name_at);
        set_level_flags(static_cast<uint8_t>(idx), flags);
        return SMART_THERMAL_OK;
    }

    if (cmd == 'D') {
        const char* days_at = p;
        uint8_t mask = st_parse_days(&p);
        if (mask == 0U || (*p != '\0' && !st_is_space(*p))) {
            ST_FAIL(SMART_THERMAL_ERR_SYNTAX, p);
        }
        p = st_skip_spaces(p);

        SMART_THERMAL_Day day;
        memset(&day, 0, sizeof(day));
        if (*p == '-' && (p[1] == '\0' || st_is_space(p[1]))) {
            p = st_skip_spaces(p + 1);
            if (*p != '\0' && *p != '#') ST_FAIL(SMART_THERMAL_ERR_SYNTAX, p);
        } else {
            if (*p == '\0' || *p == '#') ST_FAIL(SMART_THERMAL_ERR_SYNTAX, p);
            while (*p != '\0' && *p != '#') {
                const char* item_at = p;
                if (day.count >= SMART_THERMAL_MAX_POINTS) ST_FAIL(SMART_THERMAL_ERR_COUNT, item_at);
                // hh:mm
                uint16_t hh = 0;
                uint8_t nd = 0;
                while (st_is_digit(*p) && nd < 2U) {
                    hh = static_cast<uint16_t>(hh * 10U + static_cast<uint16_t>(*p - '0'));
                    p++;
                    nd++;
                }
                if (nd == 0U || *p != ':') ST_FAIL(SMART_THERMAL_ERR_SYNTAX, p);
                p++;
                if (!st_is_digit(p[0]) || !st_is_digit(p[1])) ST_FAIL(SMART_THERMAL_ERR_SYNTAX, p);
                uint16_t mm = static_cast<uint16_t>((p[0] - '0') * 10 + (p[1] - '0'));
                p += 2;
                if (hh > 23U || mm > 59U) ST_FAIL(SMART_THERMAL_ERR_SYNTAX, item_at);
                if (*p != '=') ST_FAIL(SMART_THERMAL_ERR_SYNTAX, p);
                p++;
                // level
                const char* lvl_at = p;
                char tok[SMART_THERMAL_NAME_LEN];
                uint8_t n = st_copy_token(p, tok, sizeof(tok), '\0');
                if (n == 0U) ST_FAIL(SMART_THERMAL_ERR_LEVEL, lvl_at);
                uint8_t level = 0;
                if (st_up(tok[0]) == 'O' && st_up(tok[1]) == 'F' && st_up(tok[2]) == 'F' &&
                    tok[3] == '\0') {
                    level = SMART_THERMAL_LEVEL_OFF;
                } else if (st_is_digit(tok[0])) {
                    uint16_t v = 0;
                    for (uint8_t i = 0; i < n; i++) {
                        if (!st_is_digit(tok[i])) ST_FAIL(SMART_THERMAL_ERR_LEVEL, lvl_at);
                        v = static_cast<uint16_t>(v * 10U + static_cast<uint16_t>(tok[i] - '0'));
                    }
                    if (v >= _level_count) ST_FAIL(SMART_THERMAL_ERR_LEVEL, lvl_at);
                    level = static_cast<uint8_t>(v);
                } else {
                    int8_t idx = find_level(tok);
                    if (idx < 0) ST_FAIL(SMART_THERMAL_ERR_LEVEL, lvl_at);
                    level = static_cast<uint8_t>(idx);
                }
                p += n;
                // duplicated minute check here gives a precise column
                uint16_t minute = static_cast<uint16_t>(hh * 60U + mm);
                for (uint8_t i = 0; i < day.count; i++) {
                    if (day.pts[i].minute == minute) ST_FAIL(SMART_THERMAL_ERR_ORDER, item_at);
                }
                day.pts[day.count].minute = minute;
                day.pts[day.count].level = level;
                day.count++;
                p = st_skip_spaces(p);
            }
        }
        if (!validate_day(&day, _level_count)) ST_FAIL(SMART_THERMAL_ERR_ORDER, days_at);
        for (uint8_t d = 0; d < 7U; d++) {
            if ((mask & SMART_THERMAL_DAY_BIT(d)) != 0U) _days[d] = day;
        }
        return SMART_THERMAL_OK;
    }

    ST_FAIL(SMART_THERMAL_ERR_SYNTAX, cmd_at);
#undef ST_FAIL
}

/* ------------------------------------------------------------------------- */

/** Append a string to buf (bounded). */
static void st_append(char* buf, size_t size, size_t* len, const char* s) {
    while (*s != '\0' && *len + 1U < size) {
        buf[(*len)++] = *s++;
    }
    buf[*len] = '\0';
}

/** Append tenths of °C as "21.5" / "-3.0" (no printf float: not available on AVR). */
static void st_append_dc(char* buf, size_t size, size_t* len, int16_t dc) {
    char tmp[8];
    uint8_t n = 0;
    int32_t v = dc;
    bool neg = v < 0;
    if (neg) v = -v;
    tmp[n++] = static_cast<char>('0' + (v % 10));
    tmp[n++] = '.';
    v /= 10;
    do {
        tmp[n++] = static_cast<char>('0' + (v % 10));
        v /= 10;
    } while (v > 0 && n < 7U);
    if (neg) tmp[n++] = '-';
    char out[9];
    uint8_t k = 0;
    while (n > 0U) out[k++] = tmp[--n];
    out[k] = '\0';
    st_append(buf, size, len, out);
}

static void st_append_hhmm(char* buf, size_t size, size_t* len, uint16_t minute) {
    char s[6];
    uint16_t h = static_cast<uint16_t>(minute / 60U);
    uint16_t m = static_cast<uint16_t>(minute % 60U);
    s[0] = static_cast<char>('0' + h / 10U);
    s[1] = static_cast<char>('0' + h % 10U);
    s[2] = ':';
    s[3] = static_cast<char>('0' + m / 10U);
    s[4] = static_cast<char>('0' + m % 10U);
    s[5] = '\0';
    st_append(buf, size, len, s);
}

static bool st_same_day(const SMART_THERMAL_Day& a, const SMART_THERMAL_Day& b) {
    if (a.count != b.count) return false;
    for (uint8_t i = 0; i < a.count; i++) {
        if (a.pts[i].minute != b.pts[i].minute || a.pts[i].level != b.pts[i].level) return false;
    }
    return true;
}

void smart_thermal_schedule::print_program(SMART_THERMAL_WriteFn write) const {
    if (write == NULL) return;
    // "D Mon-Sun" + 10 x " hh:mm=<11 chars>" = 9 + 180 -> 200 is enough
    char buf[200];
    size_t len = 0;

    for (uint8_t i = 0; i < _level_count; i++) {
        len = 0;
        buf[0] = '\0';
        st_append(buf, sizeof(buf), &len, "L ");
        st_append(buf, sizeof(buf), &len, _levels[i].name);
        st_append(buf, sizeof(buf), &len, " ");
        st_append_dc(buf, sizeof(buf), &len, _levels[i].temp_dc);
        if ((_levels[i].flags & SMART_THERMAL_LEVEL_NOPRE) != 0U) st_append(buf, sizeof(buf), &len, " nopre");
        write(buf);
    }

    uint8_t d = 0;
    while (d < 7U) {
        uint8_t e = d;
        while (e + 1U < 7U && st_same_day(_days[d], _days[e + 1U])) e++;
        len = 0;
        buf[0] = '\0';
        st_append(buf, sizeof(buf), &len, "D ");
        st_append(buf, sizeof(buf), &len, ST_DAY_NAMES[d]);
        if (e > d) {
            st_append(buf, sizeof(buf), &len, "-");
            st_append(buf, sizeof(buf), &len, ST_DAY_NAMES[e]);
        }
        const SMART_THERMAL_Day& day = _days[d];
        if (day.count == 0U) {
            st_append(buf, sizeof(buf), &len, " -");
        }
        for (uint8_t i = 0; i < day.count; i++) {
            st_append(buf, sizeof(buf), &len, " ");
            st_append_hhmm(buf, sizeof(buf), &len, day.pts[i].minute);
            st_append(buf, sizeof(buf), &len, "=");
            st_append(buf, sizeof(buf), &len, get_level_name(day.pts[i].level));
        }
        write(buf);
        d = static_cast<uint8_t>(e + 1U);
    }
}

#endif /* SMART_THERMAL_NO_TEXT */
