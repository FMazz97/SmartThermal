/**
 * @file smart_thermal_binary.cpp
 * @brief Portable binary export/import of the program and of the learned model.
 *
 * Layout (little endian, written field by field: identical bytes on AVR and ESP32):
 *   'S' 'T' <format> <type>  payload  <crc16 lo> <crc16 hi>
 * type 'P' program:  level_count, levels (name[12], temp_dc i16), then 7 days
 *                    (count, count x (minute u16, level u8))
 * type 'M' model:    k, P, tau, L mean, L dev, Tev, hcut (f32), W of k, P, tau, L, Tev,
 *                    hcut (f32), profile[24] (i8, 0.05 °C/h)
 * The format byte only identifies the byte layout; an unknown one is refused.
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#include "smart_thermal_room.h"
#include "smart_thermal_util.h"

#include <string.h>

static void st_bin_header(smart_thermal_bw* w, uint8_t type) {
    smart_thermal_bw_u8(w, 'S');
    smart_thermal_bw_u8(w, 'T');
    smart_thermal_bw_u8(w, SMART_THERMAL_BIN_FORMAT);
    smart_thermal_bw_u8(w, type);
}

static size_t st_bin_finish(smart_thermal_bw* w) {
    if (!w->ok) return 0;
    uint16_t crc = smart_thermal_crc16(0xFFFFU, w->buf, w->pos);
    smart_thermal_bw_u16(w, crc);
    return w->ok ? w->pos : 0U;
}

/** Check header and CRC. @return OK and a reader positioned on the payload. */
/* Formats read: 1 (development builds before 0.1.0) and 2. The format found is returned in *format. */
static SMART_THERMAL_Err st_bin_open(const uint8_t* buf, size_t len, uint8_t type, smart_thermal_br* r,
                                     uint8_t* format) {
    if (buf == NULL || len < 6U) return SMART_THERMAL_ERR_ARG;
    if (buf[0] != 'S' || buf[1] != 'T' || buf[2] < 1U || buf[2] > SMART_THERMAL_BIN_FORMAT || buf[3] != type) {
        return SMART_THERMAL_ERR_VERSION;
    }
    *format = buf[2];
    uint16_t crc = static_cast<uint16_t>(buf[len - 2U] | static_cast<uint16_t>(buf[len - 1U] << 8));
    if (smart_thermal_crc16(0xFFFFU, buf, len - 2U) != crc) return SMART_THERMAL_ERR_CRC;
    r->buf = buf;
    r->size = len - 2U;
    r->pos = 4;
    r->ok = true;
    return SMART_THERMAL_OK;
}

/* ------------------------------------------------------------------------- */
/* Program                                                                    */
/* ------------------------------------------------------------------------- */

size_t smart_thermal_schedule::export_bin(uint8_t* buf, size_t size) const {
    if (buf == NULL) return 0;
    smart_thermal_bw w = {buf, size, 0, true};
    st_bin_header(&w, 'P');
    smart_thermal_bw_u8(&w, _level_count);
    for (uint8_t i = 0; i < _level_count; i++) {
        for (uint8_t c = 0; c < SMART_THERMAL_NAME_LEN; c++) {
            smart_thermal_bw_u8(&w, static_cast<uint8_t>(_levels[i].name[c]));
        }
        smart_thermal_bw_u16(&w, static_cast<uint16_t>(_levels[i].temp_dc));
        smart_thermal_bw_u8(&w, _levels[i].flags);
    }
    for (uint8_t d = 0; d < 7U; d++) {
        smart_thermal_bw_u8(&w, _days[d].count);
        for (uint8_t i = 0; i < _days[d].count; i++) {
            smart_thermal_bw_u16(&w, _days[d].pts[i].minute);
            smart_thermal_bw_u8(&w, _days[d].pts[i].level);
        }
    }
    return st_bin_finish(&w);
}

SMART_THERMAL_Err smart_thermal_schedule::import_bin(const uint8_t* buf, size_t len) {
    smart_thermal_br r;
    uint8_t format = 0;
    SMART_THERMAL_Err e = st_bin_open(buf, len, 'P', &r, &format);  // format 2: + level flags
    if (e != SMART_THERMAL_OK) return e;
    SMART_THERMAL_Program p;
    smart_thermal_program_init(&p);
    p.level_count = smart_thermal_br_u8(&r);
    if (p.level_count > SMART_THERMAL_MAX_LEVELS) return SMART_THERMAL_ERR_COUNT;
    for (uint8_t i = 0; i < p.level_count; i++) {
        for (uint8_t c = 0; c < SMART_THERMAL_NAME_LEN; c++) {
            p.levels[i].name[c] = static_cast<char>(smart_thermal_br_u8(&r));
        }
        p.levels[i].name[SMART_THERMAL_NAME_LEN - 1U] = '\0';
        p.levels[i].temp_dc = static_cast<int16_t>(smart_thermal_br_u16(&r));
        p.levels[i].flags = (format >= 2U) ? smart_thermal_br_u8(&r) : 0U;
    }
    for (uint8_t d = 0; d < 7U; d++) {
        p.days[d].count = smart_thermal_br_u8(&r);
        if (p.days[d].count > SMART_THERMAL_MAX_POINTS) return SMART_THERMAL_ERR_COUNT;
        for (uint8_t i = 0; i < p.days[d].count; i++) {
            p.days[d].pts[i].minute = smart_thermal_br_u16(&r);
            p.days[d].pts[i].level = smart_thermal_br_u8(&r);
        }
    }
    if (!r.ok || r.pos != r.size) return SMART_THERMAL_ERR_ARG;
    smart_thermal_program_seal(&p);
    return set_program(&p);  // full validation; nothing changes on error
}

size_t smart_thermal_room::export_program_bin(uint8_t* buf, size_t size) const {
    return _sched.export_bin(buf, size);
}

SMART_THERMAL_Err smart_thermal_room::import_program_bin(const uint8_t* buf, size_t len) {
    _pred_age_s = static_cast<uint32_t>(0xFFFF);
    _pre_latched = false;
    SMART_THERMAL_Err e = _sched.import_bin(buf, len);
    relink_levels();
    return e;
}

/* ------------------------------------------------------------------------- */
/* Learned model                                                              */
/* ------------------------------------------------------------------------- */

size_t smart_thermal_room::export_model_bin(uint8_t* buf, size_t size) const {
    if (buf == NULL) return 0;
    smart_thermal_bw w = {buf, size, 0, true};
    st_bin_header(&w, 'M');
    const float* const f[15] = {&_k, &_p, &_tau, &_l_mean, &_l_dev, &_tev, &_hcut,
                                &_w_k, &_w_p, &_w_tau, &_w_l, &_w_tev, &_w_hcut, &_tf_reg, &_tr_reg};
    for (uint8_t i = 0; i < 15U; i++) smart_thermal_bw_f32(&w, *f[i]);
    for (uint8_t i = 0; i < SMART_THERMAL_PROFILE_SLOTS; i++) {
        smart_thermal_bw_u8(&w, static_cast<uint8_t>(_profile[i]));
    }
    return st_bin_finish(&w);
}

SMART_THERMAL_Err smart_thermal_room::import_model_bin(const uint8_t* buf, size_t len) {
    smart_thermal_br r;
    uint8_t format = 0;
    SMART_THERMAL_Err e = st_bin_open(buf, len, 'M', &r, &format);
    if (e != SMART_THERMAL_OK) return e;
    // format 1: 13 floats; format 2: + flow and return at steady state
    uint8_t nf = (format >= 2U) ? 15U : 13U;
    float v[15];
    v[13] = v[14] = NAN;
    for (uint8_t i = 0; i < nf; i++) v[i] = smart_thermal_br_f32(&r);
    int8_t prof[SMART_THERMAL_PROFILE_SLOTS];
    for (uint8_t i = 0; i < SMART_THERMAL_PROFILE_SLOTS; i++) {
        prof[i] = static_cast<int8_t>(smart_thermal_br_u8(&r));
    }
    if (!r.ok || r.pos != r.size) return SMART_THERMAL_ERR_ARG;
    for (uint8_t i = 0; i < 13U; i++) {
        if (i != 5U && !smart_thermal_is_valid(v[i])) return SMART_THERMAL_ERR_ARG;  // Tev may be NAN
    }
    // values are taken as they are, only brought inside the plausibility limits
    float* const f[15] = {&_k, &_p, &_tau, &_l_mean, &_l_dev, &_tev, &_hcut,
                          &_w_k, &_w_p, &_w_tau, &_w_l, &_w_tev, &_w_hcut, &_tf_reg, &_tr_reg};
    for (uint8_t i = 0; i < 15U; i++) *f[i] = v[i];  // regime NAN = unknown (format 1)
    memcpy(_profile, prof, sizeof(_profile));
    clamp_model();
    abort_learning();
    _pred_age_s = static_cast<uint32_t>(0xFFFF);
    return SMART_THERMAL_OK;
}
