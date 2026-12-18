/**
 * @file smart_thermal_learn.cpp
 * @brief Reliability-weighted learning, open-window and anomaly detection.
 *
 * Every estimate gets a weight w = w_fit * w_model * w_span (0..1): a smooth, long,
 * coherent stretch (night cooling) counts fully, a broken one (open window, cooking)
 * counts little or nothing. Parameters move by w / W toward the estimate, where W is
 * the accumulated information, capped to give a seasonal forgetting.
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#include "smart_thermal_room.h"
#include "smart_thermal_util.h"

#include <string.h>

/* information caps (forgetting) and "confident" levels */
static const float ST_WMAX_K = 80.0f, ST_WC_K = 8.0f;
static const float ST_WMAX_P = 60.0f, ST_WC_P = 6.0f;
static const float ST_WMAX_TAU = 100.0f, ST_WC_TAU = 8.0f;
static const float ST_WMAX_L = 100.0f, ST_WC_L = 8.0f;
static const float ST_WMAX_TEV = 30.0f, ST_WC_TEV = 4.0f;

static const float ST_SEG_COOL_MIN = 45.0f, ST_SEG_COOL_MAX = 120.0f;
static const float ST_SEG_HEAT_MIN = 20.0f, ST_SEG_HEAT_MAX = 60.0f;
static const float ST_L_THRESHOLD = 0.12f;      /* °C above the no-heat path */
static const float ST_EMPTY_BOOST = 1.5f;       /* weight of data from an empty-house night */

static float st_minf(float a, float b) { return a < b ? a : b; }
static float st_maxf(float a, float b) { return a > b ? a : b; }

float smart_thermal_room::conf_of(float w, float w_conf) const {
    return st_minf(1.0f, w / w_conf);
}

float smart_thermal_room::conf_total() const {
    float c_loss = st_maxf(conf_of(_w_k, ST_WC_K), conf_of(_w_tev, ST_WC_TEV));
    return 0.3f * c_loss + 0.3f * conf_of(_w_p, ST_WC_P) + 0.2f * conf_of(_w_tau, ST_WC_TAU) +
           0.2f * conf_of(_w_l, ST_WC_L);
}

void smart_thermal_room::apply_param(float* val, float* w_acc, float est, float w, float w_max,
                                     float lo, float hi, float step_abs) {
    if (w < 0.02f || !smart_thermal_is_valid(est)) return;
    est = smart_thermal_clampf(est, lo, hi);
    float wn = st_minf(*w_acc + w, w_max);
    float g = w / wn;
    float step = g * (est - *val);
    float lim = st_maxf(((*w_acc < 2.0f) ? 0.5f : 0.2f) * fabsf(*val), step_abs);
    step = smart_thermal_clampf(step, -lim, lim);
    *val = smart_thermal_clampf(*val + step, lo, hi);
    *w_acc = wn;
}

/* ------------------------------------------------------------------------- */
/* Sample ring and slope                                                      */
/* ------------------------------------------------------------------------- */

void smart_thermal_room::ring_push(uint32_t mono, float t) {
    _ring_m[_ring_head] = mono;
    _ring_t[_ring_head] = t;
    _ring_head = static_cast<uint8_t>((_ring_head + 1U) % RING);
    if (_ring_n < RING) _ring_n++;
}

bool smart_thermal_room::ring_slope(float* slope_c_h, float* t_max) const {
    if (_ring_n < 5U) return false;
    uint8_t newest = static_cast<uint8_t>((static_cast<unsigned>(_ring_head) + RING - 1U) % RING);
    uint32_t m0 = _ring_m[newest];
    float y0 = _ring_t[newest];
    float n = 0.0f, sx = 0.0f, sy = 0.0f, sxx = 0.0f, sxy = 0.0f;
    float span = 0.0f;
    float tmax = y0;
    for (uint8_t i = 0; i < _ring_n; i++) {
        uint8_t idx = static_cast<uint8_t>((static_cast<unsigned>(_ring_head) + RING - 1U - i) % RING);
        uint32_t age = m0 - _ring_m[idx];
        if (age > 600UL) break;
        if (_ring_t[idx] > tmax) tmax = _ring_t[idx];
        if (age > 480UL) continue;
        float x = -static_cast<float>(age) / 60.0f;  // minutes, <= 0
        float y = _ring_t[idx] - y0;
        n += 1.0f;
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
        if (-x > span) span = -x;
    }
    *t_max = tmax;
    if (n < 5.0f || span < 4.0f) return false;
    float d = sxx - sx * sx / n;
    if (d <= 0.0f) return false;
    *slope_c_h = 60.0f * (sxy - sx * sy / n) / d;
    return true;
}

/* ------------------------------------------------------------------------- */
/* Window and anomaly detection                                               */
/* ------------------------------------------------------------------------- */

void smart_thermal_room::detect(float dt_s, float t) {
    uint32_t dt = static_cast<uint32_t>(dt_s);
    float slope = 0.0f;
    float tmax = t;
    if (!ring_slope(&slope, &tmax)) return;

    float slope_model = -_k * (_xt - te_eff()) + _p * _xh * phi(_xt) + _q_slow;
    float e = slope - slope_model;
    float conf = conf_total();

    // open window: much faster drop than the model, with a real absolute drop
    if (_cfg.window_enable != 0U) {
        if (!_win_on) {
            if (_win_block_s == 0UL && e <= -_cfg.window_slope_c_h && (tmax - t) >= _cfg.window_drop_c) {
                _win_cond_s += dt;
            } else {
                _win_cond_s = 0;
            }
            if (_win_cond_s >= 180UL) {
                _win_on = true;
                _win_s = 0;
                _win_rec_s = 0;
                if (!_anom_on) {
                    _anom_on = true;
                    _anom_int = 0.0f;
                    _anom_quiet_s = 0;
                    abort_learning();
                }
            }
        } else {
            _win_s += dt;
            if (e >= -0.5f) {
                _win_rec_s += dt;
            } else {
                _win_rec_s = 0;
            }
            bool closed = (_win_s >= 300UL && _win_rec_s >= 300UL);
            bool timeout = _win_s >= static_cast<uint32_t>(_cfg.window_timeout_min) * 60UL;
            if (closed || timeout) {
                _win_on = false;
                _win_block_s = 600UL;
                _win_cond_s = 0;
            }
        }
    }

    // generic anomaly: slope far from the model for 3 minutes
    float thr = 1.5f * (1.0f + 2.0f * (1.0f - conf));
    float ae = fabsf(e);
    if (!_anom_on) {
        if (ae > thr) {
            _anom_cond_s += dt;
        } else {
            _anom_cond_s = 0;
        }
        if (_anom_cond_s >= 180UL) {
            _anom_on = true;
            _anom_int = 0.0f;
            _anom_quiet_s = 0;
            abort_learning();
        }
    }
    if (_anom_on) {
        _anom_int += ae * dt_s / 3600.0f;
        if (ae < 0.5f * thr) {
            _anom_quiet_s += dt;
        } else {
            _anom_quiet_s = 0;
        }
        if (_anom_quiet_s >= 300UL && !_win_on) {
            // severity 1..3 -> hold between anomaly_hold_min and anomaly_hold_max
            float g = smart_thermal_clampf(_anom_int / (thr * 10.0f / 60.0f), 1.0f, 3.0f);
            float lo = static_cast<float>(_cfg.anomaly_hold_min_min);
            float hi = static_cast<float>(_cfg.anomaly_hold_max_min);
            uint32_t hold = static_cast<uint32_t>((lo + (hi - lo) * (g - 1.0f) * 0.5f) * 60.0f);
            if (hold > _hold_s) _hold_s = hold;
            _anom_on = false;
            _anom_cond_s = 0;
        }
    }
}

/* ------------------------------------------------------------------------- */
/* Learning                                                                   */
/* ------------------------------------------------------------------------- */

bool smart_thermal_room::learning_allowed() const {
    return _cfg.learning_enable != 0U && !_disc && !_anom_on && _hold_s == 0UL && !_win_on &&
           _mode != SMART_THERMAL_MODE_FAULT;
}

void smart_thermal_room::abort_learning() {
    seg_reset();
    _tau_on = false;
    _l_on = false;
}

void smart_thermal_room::seg_reset() {
    memset(&_seg, 0, sizeof(_seg));
}

void smart_thermal_room::learn(float dt_s, float t) {
    if (!learning_allowed()) {
        abort_learning();
        return;
    }
    events_step(dt_s, t);

    bool fresh = ext_fresh();
    uint8_t virt = fresh ? 0U : 1U;
    uint8_t type = 0;
    if (_cmd == 0U && _xh < 0.05f) {
        type = 1;
    } else if (_cmd != 0U && _xh > 0.6f) {
        type = 2;
        if (virt != 0U && (!smart_thermal_is_valid(_tev) || _tev_age_s > 6UL * 3600UL)) type = 0;
    }
    if (type == 0U) {
        seg_close();
    } else {
        if (_seg.type != 0U && (_seg.type != type || _seg.virt != virt)) seg_close();
        seg_add(dt_s, t, type, virt);
        float dur = static_cast<float>(_seg.dur_s) / 60.0f;
        if (dur >= ((type == 1U) ? ST_SEG_COOL_MAX : ST_SEG_HEAT_MAX)) seg_close();
    }
    profile_step();
}

void smart_thermal_room::seg_add(float dt_s, float t, uint8_t type, uint8_t virt) {
    if (_seg.type == 0U) {
        seg_reset();
        _seg.type = type;
        _seg.virt = virt;
        _seg.y0 = t;
        _seg.empty = empty_night() ? 1U : 0U;
    } else {
        _seg.dur_s += static_cast<uint32_t>(dt_s);
        if (!empty_night()) _seg.empty = 0;
    }
    float x = static_cast<float>(_seg.dur_s) / 60.0f;
    float y = t - _seg.y0;
    float dte = t - te_eff();
    float qp = q_learn_prior();
    float hphi = _xh * phi(t);
    _seg.n++;
    _seg.st += x;
    _seg.sy += y;
    _seg.stt += x * x;
    _seg.sty += x * y;
    _seg.syy += y * y;
    _seg.s_dte += dte;
    _seg.s_q += qp;
    _seg.s_hphi += hphi;
    _seg.s_model += -_k * dte + _p * hphi + qp;
}

void smart_thermal_room::seg_close() {
    if (_seg.type == 0U) return;
    segment s = _seg;
    seg_reset();

    float dur = static_cast<float>(s.dur_s) / 60.0f;
    if (s.n < 5U || dur < ((s.type == 1U) ? ST_SEG_COOL_MIN : ST_SEG_HEAT_MIN)) return;
    float n = static_cast<float>(s.n);
    float sxx = s.stt - s.st * s.st / n;
    float sxy = s.sty - s.st * s.sy / n;
    float syy = s.syy - s.sy * s.sy / n;
    if (sxx <= 0.0f) return;
    float b = sxy / sxx;
    float slope = 60.0f * b;
    float rms = sqrtf(st_maxf(0.0f, (syy - b * sxy) / (n - 2.0f)));

    float w_fit = expf(-(rms / 0.05f) * (rms / 0.05f));
    float dT = fabsf(slope) * dur / 60.0f;
    float w_span = st_minf(1.0f, dur / 60.0f) * (0.3f + 0.7f * st_minf(1.0f, dT / 0.3f));
    float dev = fabsf(slope - s.s_model / n);
    float mdte = s.s_dte / n;
    float qp = s.s_q / n;
    float mean_t = s.y0 + s.sy / n;
    float boost = (s.empty != 0U) ? ST_EMPTY_BOOST : 1.0f;

    if (s.type == 1U) {
        if (s.virt == 0U) {
            if (mdte < 3.0f || fabsf(qp) > 0.3f) return;
            float k_est = (qp - slope) / mdte;
            if (k_est <= 0.0f) return;
            float c = conf_of(_w_k, ST_WC_K);
            float sc = 0.3f + 3.0f * (1.0f - c);
            float w = w_fit * w_span * expf(-(dev / sc) * (dev / sc)) * boost;
            apply_param(&_k, &_w_k, k_est, w, ST_WMAX_K, 1.0f / 200.0f, 1.0f / 3.0f, 0.0f);
        } else {
            float te_est = mean_t + (slope - qp) / _k;
            if (te_est < -40.0f || te_est > mean_t) return;
            float w = w_fit * w_span * boost;
            if (w < 0.02f) return;
            if (!smart_thermal_is_valid(_tev)) {
                _tev = te_est;
            } else {
                _tev += 0.5f * w * (te_est - _tev);
            }
            _w_tev = st_minf(_w_tev + w, ST_WMAX_TEV);
            _tev_age_s = 0;
        }
        return;
    }

    // heating segment
    float hphi = s.s_hphi / n;
    if (hphi < 0.5f) return;
    float p_est = (slope + _k * mdte - qp) / hphi;
    if (p_est <= 0.0f) return;
    float c = conf_of(_w_p, ST_WC_P);
    float sc = 0.3f + 3.0f * (1.0f - c);
    float c_loss = (s.virt != 0U) ? conf_of(_w_tev, ST_WC_TEV) : conf_of(_w_k, ST_WC_K);
    float w = w_fit * w_span * expf(-(dev / sc) * (dev / sc)) * (0.3f + 0.7f * c_loss) * boost;
    apply_param(&_p, &_w_p, p_est, w, ST_WMAX_P, 0.3f, 10.0f, 0.0f);
}

/* ---- switch events: boiler delay (on) and radiator inertia (off) ---- */

void smart_thermal_room::events_on_command_change(uint8_t cmd) {
    if (cmd != 0U) {
        _tau_on = false;
        _l_on = (_xh < 0.5f);
        _l_empty = empty_night();
        _l_ts = _xt;
        _l_hs = _xh;
        _l_h0 = _xh;
        _l_s = 0;
        _l_hits = 0;
    } else {
        _l_on = false;
        _tau_on = (_xh >= 0.5f);
        _tau_empty = empty_night();
        _tau_t0 = _xt;                                        // T at the start of the window
        _tau_h0 = smart_thermal_clampf(_tau, 10.0f, 45.0f);   // window length W (min)
        _tau_dev = _xq;                                       // internal gain at the start
        _tau_qdev = 0.0f;                                     // its largest change since
        _tau_phi0 = -1.0f;                                    // I1, < 0 = first window running
        _tau_int = 0.0f;                                      // loss integral of the window
        _tau_s = 0;
    }
}

void smart_thermal_room::events_step(float dt_s, float t) {
    float dt_h = dt_s / 3600.0f;
    float te = te_eff();
    float qp = q_learn_prior();
    float c_p = conf_of(_w_p, ST_WC_P);
    float c_tau = conf_of(_w_tau, ST_WC_TAU);
    float c_loss = ext_fresh() ? conf_of(_w_k, ST_WC_K) : conf_of(_w_tev, ST_WC_TEV);
    if (!empty_night()) {
        _l_empty = false;
        _tau_empty = false;
    }

    // Boiler delay: compare the room with a shadow path "as if still off".
    if (_l_on && _cmd != 0U) {
        _l_s += static_cast<uint32_t>(dt_s);
        float a = expf(-(dt_s / 60.0f) / _tau);
        float hs1 = _l_hs * a;
        float hav = 0.5f * (_l_hs + hs1);
        _l_ts += dt_h * (-_k * (_l_ts - te) + _p * hav * phi(_l_ts) + qp);
        _l_hs = hs1;
        if (t - _l_ts >= ST_L_THRESHOLD) {
            _l_hits++;
        } else {
            _l_hits = 0;
        }
        if (_l_hits >= 2U) {
            // first crossing ~ one sample ago; remove the time a first-order lag needs
            // to accumulate the threshold: s = sqrt(2 tau thr / (P/60 phi (1 - h0)))
            float t_d = static_cast<float>(_l_s) / 60.0f - dt_s / 60.0f;
            float rate = (_p / 60.0f) * phi(t) * (1.0f - _l_h0);
            float s_th = (rate > 0.0f) ? sqrtf(2.0f * _tau * ST_L_THRESHOLD / rate) : 0.0f;
            float l_est = smart_thermal_clampf(t_d - s_th, 0.0f, 30.0f);
            float w = (0.3f + 0.7f * c_p) * (0.3f + 0.7f * c_tau) * ((_l_h0 < 0.3f) ? 1.0f : 0.5f) *
                      (_l_empty ? ST_EMPTY_BOOST : 1.0f);
            float old_mean = _l_mean;
            float old_w = _w_l;
            apply_param(&_l_mean, &_w_l, l_est, w, ST_WMAX_L, 0.0f, 30.0f, 3.0f);
            if (_w_l > old_w) {
                float g = (_w_l - old_w) / _w_l;
                _l_dev += g * (fabsf(l_est - old_mean) - _l_dev);
                _l_dev = smart_thermal_clampf(_l_dev, 0.0f, 15.0f);
            }
            _l_on = false;
        } else if (_l_s > 3600UL) {
            _l_on = false;  // no clear response within an hour: nothing reliable to learn
        }
    }

    // Radiator inertia from the SHAPE of the heat released after switch-off.
    // Excess heating rate r(t) = dT/dt + k (T - Te) - q = P phi h0 exp(-t / tau).
    // Over two consecutive windows of length W: I2 / I1 = exp(-W / tau), so
    // tau = W / ln(I1 / I2), independent of P and of the estimated radiator charge.
    if (_tau_on && _cmd == 0U) {
        _tau_s += static_cast<uint32_t>(dt_s);
        _tau_int += (_k * (_xt - te) - qp) * dt_h;
        float dq = fabsf(_xq - _tau_dev);
        if (dq > _tau_qdev) _tau_qdev = dq;
        float win = _tau_h0;
        if (fabsf(qp) > 0.3f) {
            // only quiet hours: a large expected internal gain hides the radiator shape
            _tau_on = false;
        } else if (static_cast<float>(_tau_s) / 60.0f >= win) {
            float integral = (_xt - _tau_t0) + _tau_int;
            if (_tau_phi0 < 0.0f) {
                // end of the first window
                _tau_phi0 = (integral > 0.0f) ? integral : 0.0f;
                _tau_t0 = _xt;
                _tau_int = 0.0f;
                _tau_s = 0;
                if (_tau_phi0 < 0.1f) _tau_on = false;  // too little heat to see a shape
            } else {
                float i1 = _tau_phi0;
                float i2 = integral;
                if (i2 > 0.02f && i2 < 0.95f * i1) {
                    float tau_est = win / logf(i1 / i2);
                    // internal gains changing during the event (cooking starting...) spoil it
                    float wq = expf(-(_tau_qdev / 0.3f) * (_tau_qdev / 0.3f));
                    float w = (0.3f + 0.7f * c_loss) * st_minf(1.0f, i1 / 0.5f) * ((i2 > 0.05f) ? 1.0f : 0.5f) * wq *
                              (_tau_empty ? ST_EMPTY_BOOST : 1.0f);
                    apply_param(&_tau, &_w_tau, tau_est, w, ST_WMAX_TAU, 3.0f, 120.0f, 5.0f);
                }
                _tau_on = false;
            }
        }
    }
}

/* ---- hourly internal-gain profile (workdays only) ---- */

void smart_thermal_room::profile_step() {
    if (!_local_ok) return;
    uint8_t hour = static_cast<uint8_t>(_mod / 60U);
    if (hour != _prof_hour) {
        if (_prof_hour < SMART_THERMAL_PROFILE_SLOTS && _prof_n >= 30U) {
            float mean = _prof_acc / static_cast<float>(_prof_n);
            float cur = static_cast<float>(_profile[_prof_hour]) * 0.05f;
            float nv = (cur + 0.2f * (mean - cur)) / 0.05f;
            nv = smart_thermal_clampf(nv, -127.0f, 127.0f);
            _profile[_prof_hour] = static_cast<int8_t>((nv >= 0.0f) ? (nv + 0.5f) : (nv - 0.5f));
        }
        _prof_acc = 0.0f;
        _prof_n = 0;
        _prof_hour = hour;
    }
    // only with nearly cold radiators: q would otherwise absorb radiator-model errors
    bool allowed = workday_at(0) && !is_house_empty() && _xh < 0.3f &&
                   conf_total() * 100.0f >= static_cast<float>(_cfg.conf_min);
    if (allowed) {
        _prof_acc += _xq;
        _prof_n++;
    }
}
