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

static const float ST_SEG_COOL_MIN = 20.0f, ST_SEG_COOL_MAX = 120.0f;
static const float ST_SEG_COOL_LONG = 45.0f;    /* shorter cooling stretches need a 0.3 °C drop */
static const float ST_SEG_H_MAX = 0.3f;         /* cooling stretches: residual radiator charge below this */
static const float ST_SEG_HEAT_MIN = 20.0f, ST_SEG_HEAT_MAX = 60.0f;
static const float ST_L_THRESHOLD = 0.12f;      /* °C above the no-heat path */
static const float ST_EMPTY_BOOST = 1.5f;       /* weight of data from an empty-house night */
static const float ST_P_MAX = SMART_THERMAL_POWER_MAX_C_H;
/* cold-start event (design §18.8, proposal 3) */
static const float ST_EV_TAU[7] = {6.0f, 10.0f, 16.0f, 25.0f, 40.0f, 64.0f, 100.0f};  /* candidates, min */
static const float ST_EV_GAIN = 1.0f;           /* weight of one good event, in "good stretches" */
static const uint32_t ST_EV_MAX_S = static_cast<uint32_t>(5) * static_cast<uint32_t>(3600);
static const uint32_t ST_EV_TAIL_S = static_cast<uint32_t>(2) * static_cast<uint32_t>(3600);
static const uint32_t ST_EV_MIN_S = static_cast<uint32_t>(90) * static_cast<uint32_t>(60);     /* an ON after this closes the event */
static const uint32_t ST_EV_SETTLE_S = static_cast<uint32_t>(5) * static_cast<uint32_t>(3600); /* virtual radiators: ~3 x the longest candidate */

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
        if (age > static_cast<uint32_t>(600)) break;
        if (_ring_t[idx] > tmax) tmax = _ring_t[idx];
        if (age > static_cast<uint32_t>(480)) continue;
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

/* Sudden drop over the last ~3 minutes (design §9.5), measured from the lowest reading of the
 * minutes before: noise goes up and down, a window only down. True for a steady fall (no
 * rise, at least two falling steps), so a single wrong reading is not enough. */
bool smart_thermal_room::ring_drop(float* drop, float* minutes) const {
    if (_ring_n < 5U) return false;
    uint8_t newest = static_cast<uint8_t>((static_cast<unsigned>(_ring_head) + RING - 1U) % RING);
    float now = _ring_t[newest];
    float next = now;       // the reading after the one examined
    float low = 0.0f;
    uint8_t falls = 0;
    uint8_t before = 0;     // readings older than the 3 minutes
    for (uint8_t i = 1; i < _ring_n; i++) {
        uint8_t idx = static_cast<uint8_t>((static_cast<unsigned>(_ring_head) + RING - 1U - i) % RING);
        uint32_t age = _ring_m[newest] - _ring_m[idx];
        float y = _ring_t[idx];
        if (before == 0U) {
            if (age > static_cast<uint32_t>(270)) return false;  // readings missing
            if (y < next - 0.01f) return false;                  // it rose in between
            if (y > next + 0.01f) falls++;
            next = y;
        }
        if (age >= static_cast<uint32_t>(150)) {
            if (age > static_cast<uint32_t>(600)) break;
            if (before == 0U) *minutes = static_cast<float>(age) / 60.0f;
            if (before == 0U || y < low) low = y;
            before++;
        }
    }
    *drop = low - now;
    return falls >= 2U && before >= 3U;
}

/* Steady rise over the last ~3 minutes: no fall, at least two rising steps. */
bool smart_thermal_room::ring_rise(float* rise) const {
    if (_ring_n < 4U) return false;
    uint8_t newest = static_cast<uint8_t>((static_cast<unsigned>(_ring_head) + RING - 1U) % RING);
    float next = _ring_t[newest];
    uint8_t rises = 0;
    for (uint8_t i = 1; i < _ring_n; i++) {
        uint8_t idx = static_cast<uint8_t>((static_cast<unsigned>(_ring_head) + RING - 1U - i) % RING);
        uint32_t age = _ring_m[newest] - _ring_m[idx];
        float y = _ring_t[idx];
        if (age > static_cast<uint32_t>(270) || y > next + 0.01f) return false;
        if (y < next - 0.01f) rises++;
        next = y;
        if (age >= static_cast<uint32_t>(150)) {
            *rise = _ring_t[newest] - y;
            return rises >= 2U;
        }
    }
    return false;
}

/* Change over the last ~3 minutes, whatever its shape. */
bool smart_thermal_room::ring_change(float* change) const {
    if (_ring_n < 3U) return false;
    uint8_t newest = static_cast<uint8_t>((static_cast<unsigned>(_ring_head) + RING - 1U) % RING);
    for (uint8_t i = 1; i < _ring_n; i++) {
        uint8_t idx = static_cast<uint8_t>((static_cast<unsigned>(_ring_head) + RING - 1U - i) % RING);
        uint32_t age = _ring_m[newest] - _ring_m[idx];
        if (age > static_cast<uint32_t>(270)) return false;
        if (age >= static_cast<uint32_t>(150)) {
            *change = _ring_t[newest] - _ring_t[idx];
            return true;
        }
    }
    return false;
}

/* End of an open window (design §9.5). When in doubt the heating stays off. */
static const float ST_WIN_RISE_C = 0.15f;        /* quick end: rise in ~3 minutes ... */
static const float ST_WIN_RECOVERY = 0.25f;      /* ... and part of the whole drop recovered */
static const uint32_t ST_WIN_TRIAL_S = static_cast<uint32_t>(600);
static const float ST_WIN_REOPEN_C = 0.12f;      /* fall during the trial, two steps of a DS18B20 */

void smart_thermal_room::detect(float dt_s, float t) {
    uint32_t dt = static_cast<uint32_t>(dt_s);
    float slope = 0.0f;
    float tmax = t;
    if (!ring_slope(&slope, &tmax)) return;

    float te = te_eff();
    float ph = phi(_xt);
    float slope_model = -_k * (_xt - te) + _p * _xh * ph + _q_slow;
    float e = slope - slope_model;
    float conf = conf_total();

    // Tolerance for a model that is not trusted yet (design §18.8, proposal 1): the extra
    // slope the room could have if its true 1/k were the shortest plausible one (cooling),
    // or its true P the largest one (heating), weighted by the missing confidence. With a
    // trusted model both vanish and the thresholds are the fixed ones.
    float c_k = ext_fresh() ? conf_of(_w_k, ST_WC_K) : conf_of(_w_tev, ST_WC_TEV);
    float dte = st_maxf(0.0f, _xt - te);
    float u_k = (1.0f - c_k) * dte * st_maxf(0.0f, 1.0f / SMART_THERMAL_HOUSE_TAU_MIN_H - _k);
    float u_p = (1.0f - conf_of(_w_p, ST_WC_P)) * st_maxf(0.0f, ST_P_MAX - _p) * _xh * ph;

    // open window: much faster drop than the model, with a real absolute drop
    if (_cfg.window_enable != 0U) {
        // trial after the end of a window: it was only a lull if the room falls again, beyond
        // its normal cooling; the same episode goes on (its timeout too)
        if (!_win_on && _win_trial_s > 0U) {
            _win_trial_s = (_win_trial_s > dt) ? _win_trial_s - dt : 0U;
            _win_top = st_maxf(t, _win_top - _k * dte * dt_s / 3600.0f);
            if (!_blk_hold && _win_top - t >= ST_WIN_REOPEN_C) {
                _win_on = true;
                _win_again = true;
                _win_trial_s = 0;
                _win_rec_s = 0;
                if (!_anom_on) {
                    _anom_on = true;
                    _anom_int = 0.0f;
                    _anom_quiet_s = 0;
                    abort_learning();
                }
            }
        }
        if (!_win_on) {
            // an open window at least doubles the losses: the drop beyond the model must also
            // exceed the expected loss rate (fast rooms cool quickly by themselves)
            float w_thr = _cfg.window_slope_c_h + u_k + _k * dte;
            // and the room must really cool faster than it would with the radiators off
            bool fast_drop = slope <= -(_cfg.window_slope_c_h + _k * dte);
            // not while the heat source is blocked: the slower room is explained (design §3)
            if (_win_block_s == 0U && !_blk_hold && e <= -w_thr && fast_drop && (tmax - t) >= _cfg.window_drop_c) {
                _win_cond_s += dt;
            } else {
                _win_cond_s = 0;
            }
            // fast path: the whole window_drop_c within about 3 minutes, beyond what the room
            // could lose by itself; the slope above stays for a window ajar
            float drop = 0.0f, mins = 0.0f;
            bool fast = false;
            if (_win_block_s == 0U && !_blk_hold && ring_drop(&drop, &mins)) {
                float own = (_k * dte + u_k) * mins / 60.0f;
                fast = drop >= _cfg.window_drop_c + own && drop >= _cfg.window_slope_c_h * mins / 60.0f + own;
            }
            if (fast || _win_cond_s >= static_cast<uint32_t>(180)) {
                _win_on = true;
                _win_ref = tmax;
                _win_min = t;
                _win_trial_s = 0;
                _win_again = false;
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
            bool closed = (_win_s >= static_cast<uint32_t>(300) && _win_rec_s >= static_cast<uint32_t>(300));
            bool timeout = _win_s >= static_cast<uint32_t>(_cfg.window_timeout_min) * static_cast<uint32_t>(60);
            // quick end: a clear rebound with the heating off, a good part of the drop recovered
            if (t < _win_min) _win_min = t;
            float rise = 0.0f;
            if (!closed && !_win_again && _win_s >= static_cast<uint32_t>(300) && ring_rise(&rise) &&
                rise >= ST_WIN_RISE_C && t - _win_min >= ST_WIN_RECOVERY * (_win_ref - _win_min)) {
                closed = true;
            }
            if (closed || timeout) {
                _win_on = false;
                _win_trial_s = timeout ? 0U : ST_WIN_TRIAL_S;
                _win_top = t;
                _win_block_s = static_cast<uint32_t>(600);
                _win_cond_s = 0;
            }
        }
    }

    // generic anomaly: slope far from the model for 3 minutes
    float thr = 1.5f * (1.0f + 2.0f * (1.0f - conf));
    float ae = fabsf(e);
    bool out_band = (e < -(thr + u_k)) || (e > thr + u_p);
    bool quiet = (e > -0.5f * (thr + u_k)) && (e < 0.5f * (thr + u_p));
    if (!_anom_on) {
        if (out_band && !_blk_hold) {
            _anom_cond_s += dt;
        } else {
            _anom_cond_s = 0;
        }
        if (_anom_cond_s >= static_cast<uint32_t>(180)) {
            _anom_on = true;
            _anom_int = 0.0f;
            _anom_quiet_s = 0;
            abort_learning();
        }
    }
    if (_anom_on) {
        _anom_int += ae * dt_s / 3600.0f;
        if (quiet) {
            _anom_quiet_s += dt;
        } else {
            _anom_quiet_s = 0;
        }
        if (_anom_quiet_s >= static_cast<uint32_t>(300) && !_win_on) {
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
    return _cfg.learning_enable != 0U && !_disc && !_anom_on && _hold_s == 0U && !_win_on &&
           _mode != SMART_THERMAL_MODE_FAULT;
}

void smart_thermal_room::abort_learning() {
    seg_reset();
    _ev.on = 0;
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
    if (_cmd == 0U && _xh < ST_SEG_H_MAX) {
        type = 1;
    } else if (_cmd != 0U && _xh > 0.6f) {
        type = 2;
        if (virt != 0U && (!smart_thermal_is_valid(_tev) || _tev_age_s > static_cast<uint32_t>(6) * static_cast<uint32_t>(3600))) type = 0;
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

/* Stretches are fitted on the trajectory of the physical model (design §18.8, proposal 2),
 * not on a straight line: the temperature of a fast room bends within minutes.
 *
 *   cooling      A = T - T0 - ∫(q + P·h·φ) dt          B = ∫(T - Te) dt     A = a - k·B
 *   cooling, Tev A = T - T0 - ∫(q + P·h·φ - k·T) dt    B = ∫k dt            A = a + Tev·B
 *   heating      A = T - T0 - ∫(q - k·(T - Te)) dt      B = ∫h·φ dt          A = a + P·B
 *
 * The intercept a absorbs the noise of the first reading; the residual radiator heat is
 * subtracted, so cooling stretches can start before the radiators are cold. */
void smart_thermal_room::seg_add(float dt_s, float t, uint8_t type, uint8_t virt) {
    bool first = (_seg.type == 0U);
    if (first) {
        seg_reset();
        _seg.type = type;
        _seg.virt = virt;
        _seg.y0 = t;
        _seg.t_prev = t;
        _seg.empty = empty_night() ? 1U : 0U;
    } else {
        _seg.dur_s += static_cast<uint32_t>(dt_s);
        if (!empty_night()) _seg.empty = 0;
        float dt_h = dt_s / 3600.0f;
        float tm = 0.5f * (t + _seg.t_prev);
        float qp = q_learn_prior();
        float hphi = _xh * phi(tm);
        if (type == 1U && virt == 0U) {
            _seg.cum_d += (qp + _p * hphi) * dt_h;
            _seg.cum_b += (tm - te_eff()) * dt_h;
        } else if (type == 1U) {
            _seg.cum_d += (qp + _p * hphi - _k * tm) * dt_h;
            _seg.cum_b += _k * dt_h;
        } else {
            _seg.cum_d += (qp - _k * (tm - te_eff())) * dt_h;
            _seg.cum_b += hphi * dt_h;
        }
        _seg.t_prev = t;
    }
    float av = t - _seg.y0 - _seg.cum_d;
    float bv = _seg.cum_b;
    float dte = t - te_eff();
    float qp = q_learn_prior();
    float hphi = _xh * phi(t);
    /* Workaround for an avr-gcc 7.3.0 miscompile (Arduino AVR Boards, PlatformIO; design
     * §16 point 6). The original last line of this function was
     *
     *     _seg.s_model += -_k * dte + _p * hphi + qp;
     *
     * Inlined into update() by LTO, it was compiled with r31 used as a scratch register
     * (ldi r31 / sub / sbc) to build the address of s_model while Z (r31:r30) still held
     * the pointer used next to read _k: _k was read from outside the RAM (about 3 on a
     * Mega instead of 0.04), every stretch looked inconsistent with the model and was
     * dropped. The PC was not affected. Computing the term here, before the sums, gives
     * correct code; scripts/avr_z_clobber_check.py looks for the pattern in a build.
     * Do not move it back without checking the disassembly. */
    float model = -_k * dte + _p * hphi + qp;
    _seg.n++;
    _seg.sa += av;
    _seg.sb += bv;
    _seg.saa += av * av;
    _seg.sab += av * bv;
    _seg.sbb += bv * bv;
    _seg.s_t += t;
    _seg.s_dte += dte;
    _seg.s_q += qp;
    _seg.s_h += _xh;
    _seg.s_hphi += hphi;
    _seg.s_model += model;
}

void smart_thermal_room::seg_close() {
    if (_seg.type == 0U) return;
    segment s = _seg;
    seg_reset();

    float dur = static_cast<float>(s.dur_s) / 60.0f;
    if (s.n < 5U || dur < ((s.type == 1U) ? ST_SEG_COOL_MIN : ST_SEG_HEAT_MIN)) return;
    float dT = fabsf(s.t_prev - s.y0);
    if (s.type == 1U && dur < ST_SEG_COOL_LONG && dT < 0.3f) return;  // too little signal

    // least squares A = a + theta·B
    float n = static_cast<float>(s.n);
    float sxx = s.sbb - s.sb * s.sb / n;
    float sxy = s.sab - s.sa * s.sb / n;
    float syy = s.saa - s.sa * s.sa / n;
    if (!(sxx > 1e-9f)) return;
    float theta = sxy / sxx;
    float rms = sqrtf(st_maxf(0.0f, (syy - theta * sxy) / (n - 2.0f)));

    float w_fit = expf(-(rms / 0.05f) * (rms / 0.05f));
    float w_span = st_minf(1.0f, dur / 60.0f) * (0.3f + 0.7f * st_minf(1.0f, dT / 0.3f));
    float slope = (s.t_prev - s.y0) * 60.0f / dur;  // mean measured slope, °C/h
    float dev = fabsf(slope - s.s_model / n);
    float mdte = s.s_dte / n;
    float qp = s.s_q / n;
    float mean_t = s.s_t / n;
    float boost = (s.empty != 0U) ? ST_EMPTY_BOOST : 1.0f;

    if (s.type == 1U) {
        // residual radiator heat: full weight up to h 0.05, none at ST_SEG_H_MAX
        float w_h = smart_thermal_clampf((ST_SEG_H_MAX - s.s_h / n) / (ST_SEG_H_MAX - 0.05f), 0.0f, 1.0f);
        if (s.virt == 0U) {
            if (mdte < 3.0f || fabsf(qp) > 0.3f) return;
            float k_est = -theta;
            if (k_est <= 0.0f) return;
            float c = conf_of(_w_k, ST_WC_K);
            // deviation scale: as the detection tolerance, wide while k is not trusted
            float sc = 0.3f + 3.0f * (1.0f - c) +
                       (1.0f - c) * mdte * st_maxf(0.0f, 1.0f / SMART_THERMAL_HOUSE_TAU_MIN_H - _k);
            float w = w_fit * w_span * w_h * expf(-(dev / sc) * (dev / sc)) * boost;
            apply_param(&_k, &_w_k, k_est, w, ST_WMAX_K, 1.0f / 200.0f, 1.0f / SMART_THERMAL_HOUSE_TAU_MIN_H, 0.0f);
        } else {
            float te_est = theta;
            if (te_est < -40.0f || te_est > mean_t) return;
            float w = w_fit * w_span * w_h * boost;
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
    float p_est = theta;
    if (p_est <= 0.0f) return;
    float c = conf_of(_w_p, ST_WC_P);
    float sc = 0.3f + 3.0f * (1.0f - c) + (1.0f - c) * st_maxf(0.0f, ST_P_MAX - _p) * hphi;
    float c_loss = (s.virt != 0U) ? conf_of(_w_tev, ST_WC_TEV) : conf_of(_w_k, ST_WC_K);
    float w = w_fit * w_span * expf(-(dev / sc) * (dev / sc)) * (0.3f + 0.7f * c_loss) * boost;
    apply_param(&_p, &_w_p, p_est, w, ST_WMAX_P, 0.3f, ST_P_MAX, 0.0f);
}

/* ---- switch events: boiler delay (on) and radiator inertia (off) ---- */

void smart_thermal_room::learn_delay(float l_est, float w) {
    l_est = smart_thermal_clampf(l_est, 0.0f, 30.0f);
    float old_mean = _l_mean;
    float old_w = _w_l;
    apply_param(&_l_mean, &_w_l, l_est, w, ST_WMAX_L, 0.0f, 30.0f, 3.0f);
    if (_w_l > old_w) {
        float g = (_w_l - old_w) / _w_l;
        _l_dev += g * (fabsf(l_est - old_mean) - _l_dev);
        _l_dev = smart_thermal_clampf(_l_dev, 0.0f, 15.0f);
    }
}

void smart_thermal_room::events_on_command_change(uint8_t cmd) {
    if (cmd != 0U) {
        // events end on an ON (after at least one OFF and ST_EV_MIN_S) and the next one starts
        if (_ev.on != 0U && _ev.off_after_s > 0U && _ev.s >= ST_EV_MIN_S) {
            ev_finish();
            _ev.on = 0;
        }
        // any ON can start an event once the virtual radiators have forgotten their start
        // without the outdoor sensor the virtual Te is used: k stays frozen (INDOOR_ONLY)
        bool virt_ok = smart_thermal_is_valid(_tev) && _tev_age_s <= static_cast<uint32_t>(6) * static_cast<uint32_t>(3600);
        if (_ev.on == 0U && _evh_s >= ST_EV_SETTLE_S && (ext_fresh() || virt_ok) && learning_allowed()) {
            memset(&_ev, 0, sizeof(_ev));
            _ev.on = 1;
            _ev.virt = ext_fresh() ? 0U : 1U;
        }
        // boiler delay: measured on the flow when the probes and its regime are known
        // (design §18.3), otherwise estimated with the "shadow" path on the room
        _lm_on = probes_ok() && smart_thermal_is_valid(_tf_reg) && _xh < 0.2f &&
                 _tf_reg - _t_flow_live >= 5.0f && _cfg.learning_enable != 0U;
        _lm_flow0 = _t_flow_live;
        _l_on = (_xh < 0.5f) && !_lm_on;
        _l_empty = empty_night();
        _l_ts = _xt;
        _l_hs = _xh;
        _l_h0 = _xh;
        _l_s = 0;
        _l_hits = 0;
    } else {
        _l_on = false;
    }
}

void smart_thermal_room::events_step(float dt_s, float t) {
    float dt_h = dt_s / 3600.0f;
    float te = te_eff();
    float qp = q_learn_prior();
    float c_p = conf_of(_w_p, ST_WC_P);
    float c_tau = conf_of(_w_tau, ST_WC_TAU);
    if (!empty_night()) _l_empty = false;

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
            learn_delay(l_est, w);
            _l_on = false;
        } else if (_l_s > static_cast<uint32_t>(3600)) {
            _l_on = false;  // no clear response within an hour: nothing reliable to learn
        }
    }

    if (_ev.on != 0U) ev_step(dt_s, t);
}

/* ---- identification event: joint fit of k, P and tau_rad (design §18.8, proposal 3) ----
 * Seven virtual radiators, one per candidate tau_rad, are always simulated from the real
 * command: for each hypothesis the charge h is known at any time (the unknown start is
 * forgotten after ~3 x the longest candidate). With tau_rad fixed the trajectory is linear:
 *     T(t) - T(0) - ∫q_prior dt = -k·∫(T - Te) dt + P·∫h_tau·φ dt + a
 * q is not an unknown: over a few hours a constant gain and the losses are almost
 * indistinguishable. Normal equations are accumulated per candidate (no raw data kept);
 * the candidate with the smallest error gives k, P and tau_rad together. */

void smart_thermal_room::ev_radiators_step(float dt_s, float u, float t) {
    bool acc = (_ev.on != 0U && _ev.n > 0U);
    float k_dt = (dt_s / 3600.0f) * (acc ? phi(0.5f * (t + _ev.t_prev)) : 0.0f);
    for (uint8_t i = 0; i < EV_N; i++) {
        float a = expf(-(dt_s / 60.0f) / ST_EV_TAU[i]);
        float h1 = u + (_evh[i] - u) * a;
        if (acc) _ev.cum_h[i] += 0.5f * (_evh[i] + h1) * k_dt;
        _evh[i] = h1;
    }
    if (_evh_s < ST_EV_SETTLE_S) _evh_s += static_cast<uint32_t>(dt_s);
}

/* packed upper triangle of a symmetric 3x3 matrix */
static const uint8_t ST_PK[3][3] = {{0, 1, 2}, {1, 3, 4}, {2, 4, 5}};

static bool st_solve3(const float* pk, const float* rhs, float* x) {
    float m[3][4];
    float scale = 0.0f;
    for (uint8_t i = 0; i < 3U; i++) {
        for (uint8_t j = 0; j < 3U; j++) m[i][j] = pk[ST_PK[i][j]];
        m[i][3] = rhs[i];
        scale = st_maxf(scale, fabsf(m[i][i]));
    }
    if (!(scale > 0.0f)) return false;
    for (uint8_t c = 0; c < 3U; c++) {
        uint8_t piv = c;
        for (uint8_t r = static_cast<uint8_t>(c + 1U); r < 3U; r++) {
            if (fabsf(m[r][c]) > fabsf(m[piv][c])) piv = r;
        }
        if (fabsf(m[piv][c]) < 1e-7f * scale) return false;
        if (piv != c) {
            for (uint8_t j = 0; j < 4U; j++) {
                float tmp = m[c][j];
                m[c][j] = m[piv][j];
                m[piv][j] = tmp;
            }
        }
        for (uint8_t r = static_cast<uint8_t>(c + 1U); r < 3U; r++) {
            float f = m[r][c] / m[c][c];
            for (uint8_t j = c; j < 4U; j++) m[r][j] -= f * m[c][j];
        }
    }
    for (int8_t i = 2; i >= 0; i--) {
        float acc = m[i][3];
        for (uint8_t j = static_cast<uint8_t>(i + 1); j < 3U; j++) acc -= m[i][j] * x[j];
        x[i] = acc / m[i][i];
    }
    return true;
}

void smart_thermal_room::ev_step(float dt_s, float t) {
    float r[3];
    float y = 0.0f;
    if (_ev.n == 0U) {
        _ev.t0 = t;
        _ev.t_prev = t;
        r[0] = 0.0f;
    } else {
        uint32_t dt = static_cast<uint32_t>(dt_s);
        float dt_h = dt_s / 3600.0f;
        float tm = 0.5f * (t + _ev.t_prev);
        _ev.s += dt;
        _ev.cum_loss += (tm - te_eff()) * dt_h;
        _ev.cum_q += q_learn_prior() * dt_h;
        if (_cmd != 0U) {
            _ev.on_s += dt;
        } else {
            _ev.off_after_s += dt;
        }
        // cum_h is advanced by ev_radiators_step() in the same update
        _ev.t_prev = t;
        y = t - _ev.t0 - _ev.cum_q;
        r[0] = -_ev.cum_loss;
    }
    r[2] = 1.0f;
    for (uint8_t i = 0; i < EV_N; i++) {
        r[1] = _ev.cum_h[i];
        float* a = _ev.a[i];
        for (uint8_t p = 0; p < 3U; p++) {
            _ev.b[i][p] += r[p] * y;
            for (uint8_t q = p; q < 3U; q++) a[ST_PK[p][q]] += r[p] * r[q];
        }
    }
    _ev.syy += y * y;
    _ev.n++;

    if (_ev.s >= ST_EV_MAX_S || (_cmd == 0U && _cmd_off_s >= ST_EV_TAIL_S)) {
        ev_finish();
        _ev.on = 0;
    }
}

void smart_thermal_room::ev_finish() {
    if (_ev.n < 40U || _ev.on_s < static_cast<uint32_t>(600) || _ev.off_after_s < static_cast<uint32_t>(1200)) return;
    float sse[EV_N];
    float xk[EV_N], xp[EV_N];
    bool ok[EV_N];
    int8_t best = -1;
    for (uint8_t i = 0; i < EV_N; i++) {
        float x[3] = {0.0f, 0.0f, 0.0f};
        ok[i] = st_solve3(_ev.a[i], _ev.b[i], x);
        sse[i] = 0.0f;
        xk[i] = xp[i] = 0.0f;
        if (!ok[i]) continue;
        sse[i] = st_maxf(0.0f, _ev.syy - (x[0] * _ev.b[i][0] + x[1] * _ev.b[i][1] + x[2] * _ev.b[i][2]));
        xk[i] = x[0];
        xp[i] = x[1];
        if (best < 0 || sse[i] < sse[best]) best = static_cast<int8_t>(i);
    }
    if (best < 0) return;
    uint8_t ib = static_cast<uint8_t>(best);
    float k_est = xk[ib];
    float p_est = xp[ib];
    if (!(k_est > 1.0f / 200.0f) || k_est > 1.5f / SMART_THERMAL_HOUSE_TAU_MIN_H) return;
    if (!(p_est > 0.3f) || p_est > 1.5f * ST_P_MAX) return;

    float n = static_cast<float>(_ev.n);
    float rms = sqrtf(sse[ib] / (n - 3.0f));
    float w_fit = expf(-(rms / 0.05f) * (rms / 0.05f));

    // separability: variance of k and P in the fit; the cumulative residual is strongly
    // correlated, so count about one independent sample per half hour
    float n_eff = st_maxf(1.0f, static_cast<float>(_ev.s) / 1800.0f);
    float var = sse[ib] / (n - 3.0f) * (n / n_eff);
    float e0[3] = {1.0f, 0.0f, 0.0f};
    float e1[3] = {0.0f, 1.0f, 0.0f};
    float z0[3], z1[3];
    float w_k = 0.0f;
    float w_p = 0.0f;
    if (st_solve3(_ev.a[ib], e0, z0) && z0[0] > 0.0f) {
        float rel = sqrtf(var * z0[0]) / k_est;
        w_k = 1.0f / (1.0f + (rel / 0.1f) * (rel / 0.1f));
    }
    if (st_solve3(_ev.a[ib], e1, z1) && z1[1] > 0.0f) {
        float rel = sqrtf(var * z1[1]) / p_est;
        w_p = 1.0f / (1.0f + (rel / 0.1f) * (rel / 0.1f));
    }

    // tau_rad: parabola on the error in log scale around the best candidate
    float w_tau = 0.0f;
    float tau_est = ST_EV_TAU[ib];
    if (ib > 0U && ib + 1U < EV_N && ok[ib - 1U] && ok[ib + 1U]) {
        float x0 = logf(ST_EV_TAU[ib - 1U]), x1 = logf(ST_EV_TAU[ib]), x2 = logf(ST_EV_TAU[ib + 1U]);
        float s0 = sse[ib - 1U], s1 = sse[ib], s2 = sse[ib + 1U];
        float den = (x1 - x0) * (s1 - s2) - (x1 - x2) * (s1 - s0);
        float xv = x1;
        if (fabsf(den) > 1e-12f) {
            xv = x1 - 0.5f * ((x1 - x0) * (x1 - x0) * (s1 - s2) - (x1 - x2) * (x1 - x2) * (s1 - s0)) / den;
        }
        xv = smart_thermal_clampf(xv, x0, x2);
        tau_est = expf(xv);
        float sharp = (st_minf(s0, s2) - s1) / st_maxf(s1, 1e-9f);
        w_tau = smart_thermal_clampf(sharp / 0.3f, 0.0f, 1.0f);
    }

    float g = ST_EV_GAIN * w_fit;
    if (g * w_k > 0.01f && _ev.virt == 0U) {
        apply_param(&_k, &_w_k, k_est, g * w_k, ST_WMAX_K, 1.0f / 200.0f, 1.0f / SMART_THERMAL_HOUSE_TAU_MIN_H, 0.0f);
    }
    if (g * w_p > 0.01f) apply_param(&_p, &_w_p, p_est, g * w_p, ST_WMAX_P, 0.3f, ST_P_MAX, 0.0f);
    if (g * w_tau > 0.01f) apply_param(&_tau, &_w_tau, tau_est, g * w_tau, ST_WMAX_TAU, 3.0f, 120.0f, 5.0f);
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
    // and only once the cooling terms are trusted: otherwise q learns the error of k and
    // tau_rad at the hours after a setpoint drop, and those hours are then excluded from
    // learning k and tau_rad themselves (design §18.8)
    bool allowed = workday_at(0) && !is_house_empty() && _xh < 0.3f &&
                   conf_total() * 100.0f >= static_cast<float>(_cfg.conf_min) &&
                   conf_of(_w_k, ST_WC_K) >= 0.8f && conf_of(_w_tau, ST_WC_TAU) >= 0.5f;
    if (allowed) {
        _prof_acc += _xq;
        _prof_n++;
    }
}

/* ------------------------------------------------------------------------- */
/* Room sensor check (design §11.1)                                           */
/* ------------------------------------------------------------------------- */

/* A sensor that follows the room cools toward the outdoor temperature at a constant relative
 * rate all night. One that follows the air (hanging free, on a light panel) drops fast to the
 * temperature of the walls and then slowly with them: its early rate is much higher than the
 * late one. The residual radiator heat only lowers the early rate, so it cannot raise a false
 * alarm; the sun would, hence the evening and night hours only. */
static const uint32_t ST_SC_EARLY_S = static_cast<uint32_t>(3600);      /* after the stop */
static const uint32_t ST_SC_EARLY_END_S = static_cast<uint32_t>(9000);
static const uint32_t ST_SC_LATE_S = static_cast<uint32_t>(12600);
static const uint32_t ST_SC_LATE_MIN_S = static_cast<uint32_t>(3600);   /* late window at ST_SC_MIN_DTE_C */
static const uint16_t ST_SC_FROM_MIN = 17U * 60U;
static const float ST_SC_MIN_DROP_C = 0.2f;    /* late drop, > 3 steps of a DS18B20 */
static const float ST_SC_MIN_DTE_C = 8.0f;     /* difference with the outdoor temperature over the window */
static const uint8_t ST_SC_NIGHTS = 4;         /* before any answer */
static const uint8_t ST_SC_MEMORY = 8;         /* nights in the running mean */
static const float ST_SC_SUSPECT = 1.4f;       /* early / late; a real room stays below ~1.15 */

void smart_thermal_room::sensor_reset() {
    _sc_phase = 4;
    _sc_n = 0;
    _sc_t0 = _sc_int = _sc_early = 0.0f;
    _sc_ratio = NAN;
}

void smart_thermal_room::sensor_step(float dt_s) {
    bool night = _local_ok && (_mod >= ST_SC_FROM_MIN || _mod < _cfg.night_end_min);
    bool stop = _cmd != 0U || !night;
    bool refused = _win_on || !ext_fresh();
    if (_sc_phase == 3U && !refused) {
        float dt_h = dt_s / 3600.0f;
        if (!stop) _sc_int += (_xt - te_eff()) * dt_h;
        if (stop || _cmd_off_s >= ST_SC_LATE_S + static_cast<uint32_t>(5) * static_cast<uint32_t>(3600)) {
            // enough signal: one hour at the lowest accepted difference (less if it is colder)
            float drop = _sc_t0 - _xt;
            float min_int = ST_SC_MIN_DTE_C * static_cast<float>(ST_SC_LATE_MIN_S) / 3600.0f;
            if (drop >= ST_SC_MIN_DROP_C && _sc_int >= min_int && _sc_early > 0.0f) {
                float r = smart_thermal_clampf(_sc_early * _sc_int / drop, 0.2f, 4.0f);
                if (_sc_n < ST_SC_MEMORY) _sc_n++;
                _sc_ratio = smart_thermal_is_valid(_sc_ratio)
                                ? _sc_ratio + (r - _sc_ratio) / static_cast<float>(_sc_n)
                                : r;
            }
            _sc_phase = 4;
        }
    }
    if (_cmd != 0U) {
        _sc_phase = 0;  // the next stop starts a new attempt
        return;
    }
    if (refused || !night) {
        _sc_phase = 4;
        return;
    }
    if (_sc_phase == 0U && _cmd_off_s >= ST_SC_EARLY_S) {
        _sc_phase = 1;
        _sc_t0 = _xt;
        _sc_int = 0.0f;
    } else if (_sc_phase == 1U) {
        _sc_int += (_xt - te_eff()) * dt_s / 3600.0f;
        if (_cmd_off_s >= ST_SC_EARLY_END_S) {
            _sc_phase = 2;
            // (drop / integral) = loss rate toward the outdoor temperature
            _sc_early = (_sc_int >= 1.5f * ST_SC_MIN_DTE_C) ? (_sc_t0 - _xt) / _sc_int : 0.0f;
        }
    } else if (_sc_phase == 2U && _cmd_off_s >= ST_SC_LATE_S) {
        _sc_phase = 3;
        _sc_t0 = _xt;
        _sc_int = 0.0f;
    }
}

float smart_thermal_room::get_sensor_ratio() const { return _sc_ratio; }

uint8_t smart_thermal_room::get_sensor_check() const {
    bool k_known = conf_of(_w_k, ST_WC_K) >= 0.8f;
    if (k_known && _k > 1.0f / SMART_THERMAL_HOUSE_TAU_LOW_H) return SMART_THERMAL_SENSOR_SUSPECT;
    if (_sc_n < ST_SC_NIGHTS) return SMART_THERMAL_SENSOR_UNKNOWN;
    return static_cast<uint8_t>((_sc_ratio >= ST_SC_SUSPECT) ? SMART_THERMAL_SENSOR_SUSPECT
                                                              : SMART_THERMAL_SENSOR_OK);
}
