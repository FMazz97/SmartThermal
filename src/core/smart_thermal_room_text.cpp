/**
 * @file smart_thermal_room_text.cpp
 * @brief Text export/import of the learned model (M, W, Q lines).
 *
 *   M Th=18.50 P=3.200 tau=33.10 L=4.50 Ld=1.20 Tev=nan hc=0.330
 *   W k=80.0 P=60.0 tau=100.0 L=100.0 Tev=0.0 hc=5.0
 *   Q 0.00 0.00 ... (24 values, °C/h, hour 0..23)
 *
 * M: house time constant Th = 1/k (h), radiator power P (°C/h), radiator time constant
 *    tau (min), boiler delay mean L and deviation Ld (min), virtual outdoor temperature
 *    Tev (°C, nan = unknown), radiator charge meaning "warm" hc (0..1).
 * W: accumulated information (reliability) of each parameter.
 * Q: hourly internal-gain profile of the inhabited workdays.
 *
 * Tolerant, without version: unknown keys are ignored, missing keys keep their value,
 * values outside the plausibility limits are brought inside them. A line is atomic.
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#include "smart_thermal_room.h"
#include "smart_thermal_util.h"

#ifndef SMART_THERMAL_NO_TEXT

#include <string.h>

static char st_up_c(char c) {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 'a' + 'A') : c;
}

static bool st_space(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

/** Case-insensitive comparison of a key [k, k+len) with a name. */
static bool st_key_is(const char* k, size_t len, const char* name) {
    size_t n = strlen(name);
    if (n != len) return false;
    for (size_t i = 0; i < n; i++) {
        if (st_up_c(k[i]) != st_up_c(name[i])) return false;
    }
    return true;
}

static void st_put(char* buf, size_t size, size_t* len, const char* s) {
    while (*s != '\0' && *len + 1U < size) buf[(*len)++] = *s++;
    buf[*len] = '\0';
}

static void st_put_kv(char* buf, size_t size, size_t* len, const char* key, float v, uint8_t dec) {
    char num[16];
    smart_thermal_fmt_float(num, sizeof(num), v, dec);
    st_put(buf, size, len, " ");
    st_put(buf, size, len, key);
    st_put(buf, size, len, "=");
    st_put(buf, size, len, num);
}

void smart_thermal_room::print_model(SMART_THERMAL_WriteFn write) const {
    if (write == NULL) return;
    char buf[176];  // Q line: 2 + 24 x 6 characters
    size_t len = 0;

    buf[0] = '\0';
    st_put(buf, sizeof(buf), &len, "M");
    st_put_kv(buf, sizeof(buf), &len, "Th", 1.0f / _k, 2);
    st_put_kv(buf, sizeof(buf), &len, "P", _p, 3);
    st_put_kv(buf, sizeof(buf), &len, "tau", _tau, 2);
    st_put_kv(buf, sizeof(buf), &len, "L", _l_mean, 2);
    st_put_kv(buf, sizeof(buf), &len, "Ld", _l_dev, 2);
    st_put_kv(buf, sizeof(buf), &len, "Tev", _tev, 2);
    st_put_kv(buf, sizeof(buf), &len, "hc", _hcut, 3);
    st_put_kv(buf, sizeof(buf), &len, "Tf", _tf_reg, 1);
    st_put_kv(buf, sizeof(buf), &len, "Tr", _tr_reg, 1);
    write(buf);

    len = 0;
    buf[0] = '\0';
    st_put(buf, sizeof(buf), &len, "W");
    st_put_kv(buf, sizeof(buf), &len, "k", _w_k, 1);
    st_put_kv(buf, sizeof(buf), &len, "P", _w_p, 1);
    st_put_kv(buf, sizeof(buf), &len, "tau", _w_tau, 1);
    st_put_kv(buf, sizeof(buf), &len, "L", _w_l, 1);
    st_put_kv(buf, sizeof(buf), &len, "Tev", _w_tev, 1);
    st_put_kv(buf, sizeof(buf), &len, "hc", _w_hcut, 1);
    write(buf);

    len = 0;
    buf[0] = '\0';
    st_put(buf, sizeof(buf), &len, "Q");
    for (uint8_t i = 0; i < SMART_THERMAL_PROFILE_SLOTS; i++) {
        char num[12];
        smart_thermal_fmt_float(num, sizeof(num), static_cast<float>(_profile[i]) * 0.05f, 2);
        st_put(buf, sizeof(buf), &len, " ");
        st_put(buf, sizeof(buf), &len, num);
    }
    write(buf);
}

SMART_THERMAL_Err smart_thermal_room::parse_model_line(const char* line, uint8_t* err_pos) {
#define ST_FAIL(code, at)                                                  \
    do {                                                                   \
        if (err_pos != NULL) *err_pos = static_cast<uint8_t>((at) - line); \
        return (code);                                                     \
    } while (0)

    const char* p = line;
    while (st_space(*p)) p++;
    char cmd = st_up_c(*p);
    p++;
    if (*p != '\0' && !st_space(*p)) ST_FAIL(SMART_THERMAL_ERR_SYNTAX, p);

    if (cmd == 'Q') {
        int8_t prof[SMART_THERMAL_PROFILE_SLOTS];
        memcpy(prof, _profile, sizeof(prof));
        uint8_t i = 0;
        while (true) {
            while (st_space(*p)) p++;
            if (*p == '\0' || *p == '#') break;
            const char* at = p;
            float v = 0.0f;
            if (!smart_thermal_parse_float(&p, &v) || (*p != '\0' && !st_space(*p)) || !smart_thermal_is_valid(v)) {
                ST_FAIL(SMART_THERMAL_ERR_SYNTAX, at);
            }
            if (i < SMART_THERMAL_PROFILE_SLOTS) {  // extra values are ignored
                float x = smart_thermal_clampf(v / 0.05f, -127.0f, 127.0f);
                prof[i] = static_cast<int8_t>((x >= 0.0f) ? (x + 0.5f) : (x - 0.5f));
            }
            i++;
        }
        memcpy(_profile, prof, sizeof(prof));
        _pred_age_s = static_cast<uint32_t>(0xFFFF);
        return SMART_THERMAL_OK;
    }

    if (cmd != 'M' && cmd != 'W') ST_FAIL(SMART_THERMAL_ERR_SYNTAX, p - 1);

    // M: Th P tau L Ld Tev hc Tf Tr     W: k P tau L Tev hc
    static const char* const M_KEYS[9] = {"Th", "P", "tau", "L", "Ld", "Tev", "hc", "Tf", "Tr"};
    static const char* const W_KEYS[6] = {"k", "P", "tau", "L", "Tev", "hc"};
    const char* const* keys = (cmd == 'M') ? M_KEYS : W_KEYS;
    uint8_t nkeys = (cmd == 'M') ? 9U : 6U;
    float val[9] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    bool set[9] = {false, false, false, false, false, false, false, false, false};

    while (true) {
        while (st_space(*p)) p++;
        if (*p == '\0' || *p == '#') break;
        const char* key = p;
        while (*p != '\0' && *p != '=' && !st_space(*p)) p++;
        if (*p != '=') ST_FAIL(SMART_THERMAL_ERR_SYNTAX, key);
        size_t klen = static_cast<size_t>(p - key);
        p++;
        int8_t idx = -1;
        for (uint8_t i = 0; i < nkeys; i++) {
            if (st_key_is(key, klen, keys[i])) idx = static_cast<int8_t>(i);
        }
        if (idx < 0) {  // unknown key (e.g. from a newer version): skip it
            while (*p != '\0' && !st_space(*p)) p++;
            continue;
        }
        const char* at = p;
        float v = 0.0f;
        if (!smart_thermal_parse_float(&p, &v) || (*p != '\0' && !st_space(*p))) {
            ST_FAIL(SMART_THERMAL_ERR_SYNTAX, at);
        }
        bool nan_ok = (cmd == 'M' && (idx == 5 || idx >= 7));  // Tev, Tf, Tr may be unknown
        if (!smart_thermal_is_valid(v) && !nan_ok) ST_FAIL(SMART_THERMAL_ERR_SYNTAX, at);
        val[idx] = v;
        set[idx] = true;
    }

    if (cmd == 'M') {
        if (set[0]) _k = (val[0] > 0.0f) ? 1.0f / val[0] : 1.0f / SMART_THERMAL_HOUSE_TAU_MIN_H;
        if (set[1]) _p = val[1];
        if (set[2]) _tau = val[2];
        if (set[3]) _l_mean = val[3];
        if (set[4]) _l_dev = val[4];
        if (set[5]) _tev = val[5];
        if (set[6]) _hcut = val[6];
        if (set[7]) _tf_reg = val[7];
        if (set[8]) _tr_reg = val[8];
    } else {
        if (set[0]) _w_k = val[0];
        if (set[1]) _w_p = val[1];
        if (set[2]) _w_tau = val[2];
        if (set[3]) _w_l = val[3];
        if (set[4]) _w_tev = val[4];
        if (set[5]) _w_hcut = val[5];
    }
    clamp_model();
    abort_learning();
    _pred_age_s = static_cast<uint32_t>(0xFFFF);
    return SMART_THERMAL_OK;
#undef ST_FAIL
}

#endif /* SMART_THERMAL_NO_TEXT */
