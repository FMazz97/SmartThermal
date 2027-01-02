/**
 * @file smart_thermal_model.cpp
 * @brief Thermal model: observer (3-state Kalman filter) and forward simulation.
 *
 *   u_eff(t) = u(t - L)                    boiler delay on switch-on
 *   dh/dt    = (u_eff - h) / tau_rad       virtual radiator charge, 0..1
 *   dT/dt    = -k (T - T_ext) + P h phi(T) + q
 *   phi(T)   = ((T_flow - T) / (T_flow - 20))^1.3   (EN 442, 1 when T_flow unknown)
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#include "smart_thermal_room.h"
#include "smart_thermal_util.h"

/* Observer tuning */
static const float ST_KF_SIGMA_T = 0.01f;   /* °C per sqrt(min): unmodelled room dynamics */
static const float ST_KF_SIGMA_H = 0.01f;   /* per sqrt(min): radiator model error */
static const float ST_KF_SIGMA_Q = 0.6f;    /* °C/h per sqrt(h): internal gains random walk */
static const float ST_KF_SIGMA_Q_EMPTY = 0.1f; /* same, empty house at night */
static const float ST_KF_R = 0.0009f;       /* (0.03 °C)^2: DS18B20 quantisation + noise */
static const float ST_Q_MIN = -15.0f;
static const float ST_Q_MAX = 15.0f;

bool smart_thermal_room::ext_fresh() const {
    return _ext_seen &&
           _ext_age_s <= static_cast<uint32_t>(_cfg.ext_stale_min) * static_cast<uint32_t>(60);
}

bool smart_thermal_room::empty_night() const {
    // empty house at night: no people, no cooking, no sun -> internal gains are ~0
    if (!is_house_empty() || !_local_ok) return false;
    uint16_t a = _cfg.night_start_min;
    uint16_t b = _cfg.night_end_min;
    return (a <= b) ? (_mod >= a && _mod < b) : (_mod >= a || _mod < b);
}

float smart_thermal_room::phi(float t) const {
    float tf = water_ref_c();
    if (tf < 30.0f) return 1.0f;
    float d = tf - t;
    if (d < 1.0f) d = 1.0f;
    return powf(d / (tf - 20.0f), 1.3f);
}

float smart_thermal_room::te_eff() const {
    if (ext_fresh()) return _t_ext;
    if (smart_thermal_is_valid(_tev)) return _tev;
    // Nothing known yet: assume a plausible indoor/outdoor difference; the observer
    // puts the error into q and the virtual estimate replaces this as soon as possible.
    return (_kf_ok ? _xt : 18.0f) - 10.0f;
}

float smart_thermal_room::delay_pred_min() const {
    return _l_mean + 0.5f * _l_dev;
}

bool smart_thermal_room::workday_at(uint16_t off_min) const {
    if (!_local_ok) return false;
    uint32_t m = static_cast<uint32_t>(_mod) + off_min;
    uint8_t d = static_cast<uint8_t>((_dow + m / SMART_THERMAL_MINUTES_PER_DAY) % 7U);
    return (_cfg.workday_mask & SMART_THERMAL_DAY_BIT(d)) != 0U;
}

float smart_thermal_room::q_base(uint16_t off_min) const {
    if (!_local_ok || _vac_on || _ovr_type == SMART_THERMAL_OVERRIDE_AWAY) return 0.0f;
    if (!workday_at(off_min)) return 0.0f;
    uint32_t m = static_cast<uint32_t>(_mod) + off_min;
    uint8_t hour = static_cast<uint8_t>((m / static_cast<uint32_t>(60)) % static_cast<uint32_t>(24));
    return static_cast<float>(_profile[hour]) * 0.05f * _cfg.gain_profile_weight;
}

float smart_thermal_room::q_learn_prior() const {
    // empty house: the inhabited-house profile does not apply (only the sun by day)
    if (is_house_empty() || !_local_ok || !workday_at(0)) return 0.0f;
    return static_cast<float>(_profile[_mod / 60U]) * 0.05f;
}

/* ------------------------------------------------------------------------- */
/* Observer                                                                   */
/* ------------------------------------------------------------------------- */

/* Second measurement of the observer (design §18.4): the radiator charge from the water,
 * H = [0 1 0]. Sequential scalar update after the room temperature. */
void smart_thermal_room::kf_measure_h(float h_meas) {
    static const float R_H = 0.0064f;  // (0.08)^2: manifold vs radiators, arithmetic mean
    float s = _c11 + R_H;
    float k0 = _c01 / s;
    float k1 = _c11 / s;
    float k2 = _c12 / s;
    float y = h_meas - _xh;
    _xt += k0 * y;
    _xh = smart_thermal_clampf(_xh + k1 * y, 0.0f, 1.0f);
    _xq = smart_thermal_clampf(_xq + k2 * y, ST_Q_MIN, ST_Q_MAX);
    float c01 = _c01, c11 = _c11, c12 = _c12;
    _c00 -= k0 * c01;
    _c01 -= k0 * c11;
    _c02 -= k0 * c12;
    _c11 -= k1 * c11;
    _c12 -= k1 * c12;
    _c22 -= k2 * c12;
}

void smart_thermal_room::kf_init(float t) {
    _xt = t;
    _xh = (_cmd != 0U) ? 0.5f : 0.0f;
    _xq = 0.0f;
    _q_slow = 0.0f;
    _q_avg = 0.0f;
    _c00 = 0.0025f;
    _c11 = 0.25f;
    _c22 = 1.0f;
    _c01 = 0.0f;
    _c02 = 0.0f;
    _c12 = 0.0f;
    for (uint8_t i = 0; i < EV_N; i++) _evh[i] = _xh;
    _evh_s = 0;
    _kf_ok = true;
}

void smart_thermal_room::kf_step(float dt_s, float u_eff, float t_meas) {
    float dt_min = dt_s / 60.0f;
    float dt_h = dt_s / 3600.0f;
    float a = expf(-dt_min / _tau);
    float h1 = u_eff + (_xh - u_eff) * a;
    float hav = 0.5f * (_xh + h1);
    float ph = phi(_xt);
    float te = te_eff();

    // prediction
    float t1 = _xt + dt_h * (-_k * (_xt - te) + _p * hav * ph + _xq);
    float f00 = 1.0f - _k * dt_h;
    float f01 = _p * ph * dt_h * 0.5f * (1.0f + a);
    float f02 = dt_h;
    float f11 = a;

    float r00 = f00 * _c00 + f01 * _c01 + f02 * _c02;
    float r01 = f00 * _c01 + f01 * _c11 + f02 * _c12;
    float r02 = f00 * _c02 + f01 * _c12 + f02 * _c22;

    float n00 = r00 * f00 + r01 * f01 + r02 * f02 + ST_KF_SIGMA_T * ST_KF_SIGMA_T * dt_min;
    float n01 = r01 * f11;
    float n02 = r02;
    float n11 = f11 * _c11 * f11 + ST_KF_SIGMA_H * ST_KF_SIGMA_H * dt_min;
    float n12 = f11 * _c12;
    // empty house at night: q is known (~0), keep it from absorbing model errors
    bool quiet = empty_night();
    float sq = quiet ? ST_KF_SIGMA_Q_EMPTY : ST_KF_SIGMA_Q;
    float n22 = _c22 + sq * sq * dt_h;

    // update with the measured room temperature
    float y = t_meas - t1;
    float s = n00 + ST_KF_R;
    float k0 = n00 / s;
    float k1 = n01 / s;
    float k2 = n02 / s;

    _xt = t1 + k0 * y;
    _xh = smart_thermal_clampf(h1 + k1 * y, 0.0f, 1.0f);
    _xq = smart_thermal_clampf(_xq + k2 * y, ST_Q_MIN, ST_Q_MAX);

    _c00 = n00 - k0 * n00;
    _c01 = n01 - k0 * n01;
    _c02 = n02 - k0 * n02;
    _c11 = n11 - k1 * n01;
    _c12 = n12 - k1 * n02;
    _c22 = n22 - k2 * n02;
    if (_c22 > 4.0f) _c22 = 4.0f;  // keep q from wandering without information
    if (quiet) _xq *= expf(-dt_s / 1800.0f);

    // mean for the predictions: one step of the probe moves q, and a prediction carries it on for
    // hours. Not during an open window, which is not a gain of the room
    if (!_win_on) _q_avg += (_xq - _q_avg) * (dt_s / (dt_s + 600.0f));
    // slow internal-gain reference for the anomaly detector (time constant 2 h)
    _q_slow += (_xq - _q_slow) * (dt_s / (dt_s + 7200.0f));
}

/* ------------------------------------------------------------------------- */
/* Forward simulation                                                         */
/* ------------------------------------------------------------------------- */

void smart_thermal_room::simulate(uint16_t on_after_min, uint16_t horizon_min, float target,
                                  bool stop_at_peak, sim_result* r) const {
    float t = _xt;
    float h = _xh;
    float te = te_eff();
    bool never = (on_after_min == 0xFFFFU);
    bool has_target = smart_thermal_is_valid(target);

    // effective heating start, including the boiler delay
    float start = 0.0f;
    if (!never) {
        float delay = delay_pred_min();
        if (on_after_min == 0U && _cmd != 0U) {
            delay -= static_cast<float>(_cmd_on_s) / 60.0f;
            if (delay < 0.0f) delay = 0.0f;
        }
        start = static_cast<float>(on_after_min) + delay;
    }

    float dq = _q_avg - q_base(0);
    float a2 = expf(-2.0f / _tau);
    float a5 = expf(-5.0f / _tau);
    float e2 = expf(-2.0f / 60.0f);
    float e5 = expf(-5.0f / 60.0f);

    r->peak = t;
    r->reach_min = -1;
    if (has_target && t >= target) {
        r->t_end = t;
        r->reach_min = 0;
        return;
    }

    uint16_t m = 0;
    while (m < horizon_min) {
        uint16_t step = (m < 60U) ? 2U : 5U;
        if (static_cast<uint16_t>(horizon_min - m) < step) step = static_cast<uint16_t>(horizon_min - m);
        float stepf = static_cast<float>(step);
        float a;
        float e;
        if (step == 2U) {
            a = a2;
            e = e2;
        } else if (step == 5U) {
            a = a5;
            e = e5;
        } else {
            a = expf(-stepf / _tau);
            e = expf(-stepf / 60.0f);
        }
        float u = (!never && static_cast<float>(m) + 0.5f * stepf >= start) ? 1.0f : 0.0f;
        float h1 = u + (h - u) * a;
        float hav = 0.5f * (h + h1);
        float q = q_base(m) + dq;
        float dt = (stepf / 60.0f) * (-_k * (t - te) + _p * hav * phi(t) + q);
        t += dt;
        h = h1;
        dq *= e;
        m = static_cast<uint16_t>(m + step);
        if (t > r->peak) r->peak = t;
        if (has_target && t >= target) {
            r->reach_min = static_cast<int16_t>(m);
            break;
        }
        if (stop_at_peak && dt < 0.0f && h < 0.5f && (never || static_cast<float>(m) < start)) {
            break;
        }
    }
    r->t_end = t;
}
