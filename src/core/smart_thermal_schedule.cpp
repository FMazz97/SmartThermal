/**
 * @file smart_thermal_schedule.cpp
 * @brief Weekly program: levels, days, validation, queries.
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#include "smart_thermal_schedule.h"
#include "smart_thermal_util.h"

#include <string.h>

static char st_upper(char c) {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 'a' + 'A') : c;
}

static bool st_name_equal(const char* a, const char* b) {
    while (*a != '\0' && *b != '\0') {
        if (st_upper(*a) != st_upper(*b)) return false;
        a++;
        b++;
    }
    return *a == *b;
}

smart_thermal_schedule::smart_thermal_schedule() {
    clear();
}

void smart_thermal_schedule::clear() {
    memset(_levels, 0, sizeof(_levels));
    memset(_days, 0, sizeof(_days));
    _level_count = 0;
}

/* ------------------------------------------------------------------------- */
/* Levels                                                                     */
/* ------------------------------------------------------------------------- */

bool smart_thermal_schedule::valid_name(const char* name, int8_t ignore_idx) const {
    if (name == NULL) return false;
    size_t len = strlen(name);
    if (len == 0 || len >= SMART_THERMAL_NAME_LEN) return false;
    // A leading digit would be confused with a level index in the text format.
    if (name[0] >= '0' && name[0] <= '9') return false;
    for (size_t i = 0; i < len; i++) {
        char c = name[i];
        if (c <= ' ' || c > '~' || c == '=' || c == ',' || c == '#') return false;
    }
    if (st_name_equal(name, "OFF")) return false;
    for (uint8_t i = 0; i < _level_count; i++) {
        if (static_cast<int8_t>(i) == ignore_idx) continue;
        if (st_name_equal(name, _levels[i].name)) return false;
    }
    return true;
}

int8_t smart_thermal_schedule::add_level(const char* name, float temp_c) {
    if (_level_count >= SMART_THERMAL_MAX_LEVELS) return -1;
    if (!valid_name(name, -1)) return -1;
    if (!smart_thermal_is_valid(temp_c) || temp_c < SMART_THERMAL_TEMP_MIN_C ||
        temp_c > SMART_THERMAL_TEMP_MAX_C) {
        return -1;
    }
    SMART_THERMAL_Level& l = _levels[_level_count];
    memset(&l, 0, sizeof(l));
    strncpy(l.name, name, SMART_THERMAL_NAME_LEN - 1U);
    l.temp_dc = smart_thermal_to_dc(temp_c);
    _level_count++;
    return static_cast<int8_t>(_level_count - 1U);
}

bool smart_thermal_schedule::set_level(uint8_t idx, const char* name, float temp_c) {
    if (idx >= _level_count) return false;
    if (name != NULL && !valid_name(name, static_cast<int8_t>(idx))) return false;
    if (!smart_thermal_is_valid(temp_c) || temp_c < SMART_THERMAL_TEMP_MIN_C ||
        temp_c > SMART_THERMAL_TEMP_MAX_C) {
        return false;
    }
    if (name != NULL) {
        memset(_levels[idx].name, 0, SMART_THERMAL_NAME_LEN);
        strncpy(_levels[idx].name, name, SMART_THERMAL_NAME_LEN - 1U);
    }
    _levels[idx].temp_dc = smart_thermal_to_dc(temp_c);
    return true;
}

bool smart_thermal_schedule::get_level(uint8_t idx, char* name_out, float* temp_out) const {
    if (idx >= _level_count) return false;
    if (name_out != NULL) {
        memcpy(name_out, _levels[idx].name, SMART_THERMAL_NAME_LEN);
    }
    if (temp_out != NULL) {
        *temp_out = smart_thermal_from_dc(_levels[idx].temp_dc);
    }
    return true;
}

bool smart_thermal_schedule::set_level_flags(uint8_t idx, uint8_t flags) {
    if (idx >= _level_count) return false;
    _levels[idx].flags = static_cast<uint8_t>(flags & SMART_THERMAL_LEVEL_NOPRE);
    return true;
}

uint8_t smart_thermal_schedule::get_level_flags(uint8_t idx) const {
    return (idx < _level_count) ? _levels[idx].flags : 0U;
}

uint8_t smart_thermal_schedule::get_level_count() const {
    return _level_count;
}

int8_t smart_thermal_schedule::find_level(const char* name) const {
    if (name == NULL) return -1;
    for (uint8_t i = 0; i < _level_count; i++) {
        if (st_name_equal(name, _levels[i].name)) return static_cast<int8_t>(i);
    }
    return -1;
}

const char* smart_thermal_schedule::get_level_name(uint8_t idx) const {
    if (idx == SMART_THERMAL_LEVEL_OFF) return "OFF";
    if (idx >= _level_count) return "";
    return _levels[idx].name;
}

float smart_thermal_schedule::get_level_temp(uint8_t idx) const {
    if (idx >= _level_count) return NAN;
    return smart_thermal_from_dc(_levels[idx].temp_dc);
}

/* ------------------------------------------------------------------------- */
/* Days                                                                       */
/* ------------------------------------------------------------------------- */

bool smart_thermal_schedule::validate_day(SMART_THERMAL_Day* day, uint8_t level_count) const {
    if (day->count > SMART_THERMAL_MAX_POINTS) return false;
    // insertion sort by minute (at most 10 items)
    for (uint8_t i = 1; i < day->count; i++) {
        SMART_THERMAL_Switch key = day->pts[i];
        int8_t j = static_cast<int8_t>(i - 1U);
        while (j >= 0 && day->pts[j].minute > key.minute) {
            day->pts[j + 1] = day->pts[j];
            j--;
        }
        day->pts[j + 1] = key;
    }
    for (uint8_t i = 0; i < day->count; i++) {
        if (day->pts[i].minute >= SMART_THERMAL_MINUTES_PER_DAY) return false;
        if (day->pts[i].level != SMART_THERMAL_LEVEL_OFF && day->pts[i].level >= level_count) {
            return false;
        }
        if (i > 0 && day->pts[i].minute == day->pts[i - 1U].minute) return false;
    }
    return true;
}

bool smart_thermal_schedule::set_day(uint8_t dow, const SMART_THERMAL_Switch* pts, uint8_t n) {
    if (dow > 6U || n > SMART_THERMAL_MAX_POINTS || (n > 0U && pts == NULL)) return false;
    SMART_THERMAL_Day tmp;
    memset(&tmp, 0, sizeof(tmp));
    tmp.count = n;
    for (uint8_t i = 0; i < n; i++) tmp.pts[i] = pts[i];
    if (!validate_day(&tmp, _level_count)) return false;
    _days[dow] = tmp;
    return true;
}

uint8_t smart_thermal_schedule::get_day(uint8_t dow, SMART_THERMAL_Switch* pts_out,
                                        uint8_t max) const {
    if (dow > 6U) return 0;
    const SMART_THERMAL_Day& d = _days[dow];
    if (pts_out != NULL) {
        for (uint8_t i = 0; i < d.count && i < max; i++) pts_out[i] = d.pts[i];
    }
    return d.count;
}

bool smart_thermal_schedule::copy_day(uint8_t from_dow, uint8_t to_mask) {
    if (from_dow > 6U) return false;
    for (uint8_t d = 0; d < 7U; d++) {
        if ((to_mask & SMART_THERMAL_DAY_BIT(d)) != 0U && d != from_dow) {
            _days[d] = _days[from_dow];
        }
    }
    return true;
}

bool smart_thermal_schedule::clear_day(uint8_t dow) {
    if (dow > 6U) return false;
    memset(&_days[dow], 0, sizeof(_days[dow]));
    return true;
}

/* ------------------------------------------------------------------------- */
/* Whole program                                                              */
/* ------------------------------------------------------------------------- */

SMART_THERMAL_Err smart_thermal_schedule::set_program(const SMART_THERMAL_Program* p) {
    if (p == NULL) return SMART_THERMAL_ERR_ARG;
    if (p->magic != SMART_THERMAL_PROGRAM_MAGIC || p->version != SMART_THERMAL_PROGRAM_VERSION) {
        return SMART_THERMAL_ERR_VERSION;
    }
    if (p->level_count > SMART_THERMAL_MAX_LEVELS) return SMART_THERMAL_ERR_COUNT;
    for (uint8_t d = 0; d < 7U; d++) {
        if (p->days[d].count > SMART_THERMAL_MAX_POINTS) return SMART_THERMAL_ERR_COUNT;
    }
    if (smart_thermal_program_crc(p) != p->crc) return SMART_THERMAL_ERR_CRC;

    // Validate into a scratch copy so that a failure leaves the program untouched.
    smart_thermal_schedule tmp;
    for (uint8_t i = 0; i < p->level_count; i++) {
        char name[SMART_THERMAL_NAME_LEN];
        memcpy(name, p->levels[i].name, SMART_THERMAL_NAME_LEN);
        name[SMART_THERMAL_NAME_LEN - 1U] = '\0';
        float t = smart_thermal_from_dc(p->levels[i].temp_dc);
        if (t < SMART_THERMAL_TEMP_MIN_C || t > SMART_THERMAL_TEMP_MAX_C) {
            return SMART_THERMAL_ERR_TEMP_RANGE;
        }
        int8_t li = tmp.add_level(name, t);
        if (li < 0) return SMART_THERMAL_ERR_LEVEL;
        tmp.set_level_flags(static_cast<uint8_t>(li), p->levels[i].flags);
    }
    for (uint8_t d = 0; d < 7U; d++) {
        SMART_THERMAL_Day day = p->days[d];
        if (!tmp.validate_day(&day, tmp._level_count)) {
            for (uint8_t i = 0; i < day.count; i++) {
                if (day.pts[i].level != SMART_THERMAL_LEVEL_OFF &&
                    day.pts[i].level >= tmp._level_count) {
                    return SMART_THERMAL_ERR_LEVEL;
                }
            }
            return SMART_THERMAL_ERR_ORDER;
        }
        tmp._days[d] = day;
    }
    *this = tmp;
    return SMART_THERMAL_OK;
}

void smart_thermal_schedule::get_program(SMART_THERMAL_Program* p) const {
    if (p == NULL) return;
    smart_thermal_program_init(p);
    p->level_count = _level_count;
    for (uint8_t i = 0; i < _level_count; i++) p->levels[i] = _levels[i];
    for (uint8_t d = 0; d < 7U; d++) p->days[d] = _days[d];
    smart_thermal_program_seal(p);
}

/* ------------------------------------------------------------------------- */
/* Queries                                                                    */
/* ------------------------------------------------------------------------- */

uint8_t smart_thermal_schedule::get_level_at(uint16_t minute_of_week) const {
    uint16_t mow = static_cast<uint16_t>(minute_of_week % SMART_THERMAL_MINUTES_PER_WEEK);
    uint8_t day = static_cast<uint8_t>(mow / SMART_THERMAL_MINUTES_PER_DAY);
    uint16_t minute = static_cast<uint16_t>(mow % SMART_THERMAL_MINUTES_PER_DAY);

    // Same day: last point not after the current minute.
    const SMART_THERMAL_Day& today = _days[day];
    for (int8_t i = static_cast<int8_t>(today.count - 1); i >= 0; i--) {
        if (today.pts[i].minute <= minute) return today.pts[i].level;
    }
    // Previous days (up to the same day of the previous week): their last point.
    for (uint8_t back = 1; back <= 7U; back++) {
        uint8_t d = static_cast<uint8_t>((day + 7U - back) % 7U);
        const SMART_THERMAL_Day& dd = _days[d];
        if (dd.count > 0U) return dd.pts[dd.count - 1U].level;
    }
    return SMART_THERMAL_LEVEL_OFF;
}

bool smart_thermal_schedule::get_next_point(uint16_t minute_of_week, uint16_t* delta_min) const {
    uint16_t mow = static_cast<uint16_t>(minute_of_week % SMART_THERMAL_MINUTES_PER_WEEK);
    uint8_t day = static_cast<uint8_t>(mow / SMART_THERMAL_MINUTES_PER_DAY);
    uint16_t minute = static_cast<uint16_t>(mow % SMART_THERMAL_MINUTES_PER_DAY);

    for (uint8_t fwd = 0; fwd <= 7U; fwd++) {
        uint8_t d = static_cast<uint8_t>((static_cast<unsigned>(day) + fwd) % 7U);
        const SMART_THERMAL_Day& dd = _days[d];
        for (uint8_t i = 0; i < dd.count; i++) {
            uint16_t m = dd.pts[i].minute;
            if (fwd == 0U && m <= minute) continue;       // must be strictly after
            if (fwd == 7U && m > minute) break;           // already counted at fwd == 0
            uint32_t delta = static_cast<uint32_t>(fwd) * SMART_THERMAL_MINUTES_PER_DAY + m - minute;
            if (delta_min != NULL) *delta_min = static_cast<uint16_t>(delta);
            return true;
        }
    }
    return false;
}
