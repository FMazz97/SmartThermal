/**
 * @file smart_thermal_room.cpp
 * @brief Room controller: update cycle, setpoint timeline, decisions, API.
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#include "smart_thermal_room.h"
#include "smart_thermal_util.h"

#include <string.h>

static float st_max0(float v) { return (v > 0.0f) ? v : 0.0f; }

static const uint32_t ST_MAX_GAP_S = static_cast<uint32_t>(900);      /* larger steps are discontinuities */
static const uint32_t ST_PRED_REFRESH_S = static_cast<uint32_t>(300); /* cached predictions refresh period */
static const uint16_t ST_COAST_HORIZON = 240U;   /* look-ahead for the end-of-period stop */
/* hysteresis between "OFF when the peak reaches hi" and "no ON while the peak is above hi"
 * (design §6.2, delta), and the room drop below which the peak veto no longer holds */
static const float ST_PEAK_GAP_C = 0.05f;
static const float ST_PEAK_SAFETY_C = 0.2f;
/* steady state of the water (design §5.1, §24): smallest flow - return of a heated circuit, how
 * far from the known flow it is a different boiler setting, steady time to accept it */
static const float ST_RG_DIFF_C = 3.0f;
static const float ST_RG_NEAR_C = 5.0f;
static const float ST_RG_SAME_C = 3.0f;
static const float ST_RG_FIRST_S = 180.0f;
static const float ST_RG_NEW_S = 900.0f;
/* radiator pulse: flow rise that shows the boiler heating, return of a circuit still hot */
static const float ST_FLOW_STEP_C = 5.0f;
static const float ST_RETURN_HOT_C = 40.0f;
/* a preheat starts only if heating now raises the room at the change time at least this much */
static const float ST_PRE_GAIN_C = 0.05f;
static const uint16_t ST_SAFETY_HORIZON = 1440U; /* preheat safety cap, 24 h */

smart_thermal_room::smart_thermal_room() {
    begin(NULL);
}

/* ------------------------------------------------------------------------- */
/* Configuration and reset                                                    */
/* ------------------------------------------------------------------------- */

void smart_thermal_room::begin(const SMART_THERMAL_Config* cfg) {
    SMART_THERMAL_Config c;
    if (cfg != NULL) {
        c = *cfg;
    } else {
        smart_thermal_default_config(&c);
    }
    set_config(c);
    reset_learning();

    _kf_ok = false;
    _xt = NAN;
    _xh = 0.0f;
    _xq = 0.0f;
    _q_slow = 0.0f;
    _q_avg = 0.0f;
    _c00 = _c01 = _c02 = _c11 = _c12 = _c22 = 0.0f;

    _have_mono = false;
    _last_mono = 0;
    _local_ok = false;
    _dow = 0;
    _mod = 0;
    _disc = true;

    _t_ext = NAN;
    _ext_seen = false;
    _ext_age_s = 0;
    _tev_age_s = 0;
    _room_bad_s = 0;
    _t_flow_live = NAN;
    _power_w = NAN;
    _t_ret = NAN;
    _flow_ema = _ret_ema = NAN;
    _lm_on = false;
    _lm_flow0 = NAN;
    _fr_ret0 = _pulse_ret0 = NAN;
    _fr_min = _fr_max = NAN;
    _blk_hold = false;
    _blk_after_s = 0;

    _out = 0;
    _cmd = 0;
    _cmd_on_s = 0;
    _cmd_off_s = 0;
    _out_s = 0;
    _state = SMART_THERMAL_STATE_IDLE;
    _mode = SMART_THERMAL_MODE_NO_SCHEDULE;
    _setpoint = NAN;
    _last_sched_sp = NAN;
    _af_latched = false;

    _ovr_type = SMART_THERMAL_OVERRIDE_NONE;
    _ovr_rem_s = 0;
    _ovr_pending = false;
    _ovr_away_mod = 0;
    link_set(&_ovr_sp, SMART_THERMAL_Setpoint(NAN), false);
    link_set(&_ovr_ret, SMART_THERMAL_Setpoint(NAN), true);
    _vac_on = false;
    _vac_end = 0;
    link_set(&_vac_sp, SMART_THERMAL_Setpoint(NAN), false);
    link_set(&_vac_ret, SMART_THERMAL_Setpoint(NAN), true);
    _force_rem_s = 0;
    _fault_s = 0;
    _pulse_on = false;
    _pulse_new = false;
    _pulse_s = 0;
    _pulse_est_s = 0.0f;
    _fr_on = false;
    _fr_armed = false;

    _pre_latched = false;
    _sp_reached = false;
    _sp_reached_for = NAN;
    _pre_target = NAN;
    _pre_rem_s = 0;
    _pre_in_min = -1;
    _arrival = NAN;
    _peak = NAN;
    _pred_age_s = ST_PRED_REFRESH_S;

    memset(_ring_m, 0, sizeof(_ring_m));
    memset(_ring_t, 0, sizeof(_ring_t));
    _ring_n = 0;
    _ring_head = 0;

    _win_on = false;
    _win_s = _win_cond_s = _win_rec_s = _win_block_s = 0;
    _win_ref = _win_min = _win_top = 0.0f;
    _win_trial_s = 0;
    _win_again = false;
    _anom_on = false;
    _anom_cond_s = _anom_quiet_s = _hold_s = 0;
    _anom_int = 0.0f;
}

void smart_thermal_room::set_config(const SMART_THERMAL_Config& cfg) {
    _cfg = cfg;
    if (_cfg.max_preheat_min > ST_SAFETY_HORIZON) _cfg.max_preheat_min = ST_SAFETY_HORIZON;
    if (_cfg.arrival_margin_c < 0.0f) _cfg.arrival_margin_c = 0.0f;
    if (_cfg.hyst_low_c < 0.0f) _cfg.hyst_low_c = 0.0f;
    if (_cfg.hyst_high_c < 0.0f) _cfg.hyst_high_c = 0.0f;
    if (_cfg.end_margin_c < 0.0f) _cfg.end_margin_c = 0.0f;
    if (_cfg.short_tol_c < 0.0f) _cfg.short_tol_c = 0.0f;
    if (_cfg.window_timeout_min < 5U) _cfg.window_timeout_min = 5U;
    if (_cfg.window_slope_c_h < 0.5f) _cfg.window_slope_c_h = 0.5f;
    if (_cfg.anomaly_hold_max_min < _cfg.anomaly_hold_min_min) {
        _cfg.anomaly_hold_max_min = _cfg.anomaly_hold_min_min;
    }
    if (_cfg.conf_min > 100U) _cfg.conf_min = 100U;
    if (_cfg.preheat_end_mode > SMART_THERMAL_PREHEAT_END_EARLY) {
        _cfg.preheat_end_mode = SMART_THERMAL_PREHEAT_END_CONTINUOUS;
    }
    if (_cfg.fault_period_min == 0U) _cfg.fault_period_min = 1U;
    if (_cfg.fault_on_min > _cfg.fault_period_min) _cfg.fault_on_min = _cfg.fault_period_min;
    if (_cfg.night_start_min >= SMART_THERMAL_MINUTES_PER_DAY) _cfg.night_start_min = 22U * 60U;
    if (_cfg.night_end_min >= SMART_THERMAL_MINUTES_PER_DAY) _cfg.night_end_min = 5U * 60U;
    if (!smart_thermal_is_valid(_cfg.pulse_dt_c) || _cfg.pulse_dt_c < 1.0f) _cfg.pulse_dt_c = 1.0f;
    if (_cfg.pulse_timeout_min == 0U) _cfg.pulse_timeout_min = 1U;
    if (_cfg.pulse_timeout_min > 60U) _cfg.pulse_timeout_min = 60U;
    if (_cfg.return_hold_min == 0U) _cfg.return_hold_min = 1U;
    if (_cfg.return_hold_min > 240U) _cfg.return_hold_min = 240U;
    if (!smart_thermal_is_valid(_cfg.gain_profile_weight)) _cfg.gain_profile_weight = 0.0f;
    _cfg.gain_profile_weight = smart_thermal_clampf(_cfg.gain_profile_weight, 0.0f, 1.0f);
    _cfg.workday_mask = static_cast<uint8_t>(_cfg.workday_mask & SMART_THERMAL_ALL_DAYS);
    _pred_age_s = ST_PRED_REFRESH_S;
}

void smart_thermal_room::get_config(SMART_THERMAL_Config* cfg) const {
    if (cfg != NULL) *cfg = _cfg;
}

void smart_thermal_room::reset_learning() {
    float tau_h = smart_thermal_clampf(_cfg.init_house_tau_h, SMART_THERMAL_HOUSE_TAU_MIN_H, 200.0f);
    _k = 1.0f / tau_h;
    _p = smart_thermal_clampf(_cfg.init_power_c_h, 0.3f, SMART_THERMAL_POWER_MAX_C_H);
    _tau = smart_thermal_clampf(_cfg.init_tau_rad_min, 3.0f, 120.0f);
    _l_mean = smart_thermal_clampf(_cfg.init_delay_min, 0.0f, 30.0f);
    _l_dev = 2.0f;
    _tev = NAN;
    _w_k = _w_p = _w_tau = _w_l = _w_tev = 0.0f;
    memset(_profile, 0, sizeof(_profile));
    seg_reset();
    memset(&_ev, 0, sizeof(_ev));
    _l_on = false;
    _l_ts = _l_hs = _l_h0 = 0.0f;
    _l_s = 0;
    _l_hits = 0;
    _l_empty = false;
    _hcut = smart_thermal_clampf(_cfg.init_pulse_hcut, 0.05f, 0.95f);
    _w_hcut = 0.0f;
    _tf_reg = (_cfg.t_flow_c >= 30.0f) ? _cfg.t_flow_c : static_cast<float>(NAN);
    _tr_reg = NAN;
    _rg_flow = NAN;
    _rg_seen = false;
    _rg_s = 0.0f;
    _prof_acc = 0.0f;
    _prof_n = 0;
    _prof_hour = 0xFFU;
    sensor_reset();
}

/* ------------------------------------------------------------------------- */
/* Update cycle                                                               */
/* ------------------------------------------------------------------------- */

uint8_t smart_thermal_room::update(const SMART_THERMAL_Time& time, float t_room, float t_ext) {
    return update(smart_thermal_make_inputs(time, t_room, t_ext));
}

uint8_t smart_thermal_room::update(const SMART_THERMAL_Inputs& in) {
    /* ---- time ---- */
    bool mono_ok = (in.time.flags & SMART_THERMAL_TIME_MONO_OK) != 0U;
    uint32_t dt = static_cast<uint32_t>(60);
    _disc = false;
    if (mono_ok) {
        if (_have_mono) {
            int32_t d = static_cast<int32_t>(in.time.mono_s - _last_mono);
            if (d < 0 || static_cast<uint32_t>(d) > ST_MAX_GAP_S) {
                _disc = true;  // NTP first sync, reset, DST applied to mono_s...
            } else {
                dt = static_cast<uint32_t>(d);
            }
        } else {
            _disc = true;
            dt = 0;
        }
        _have_mono = true;
        _last_mono = in.time.mono_s;
    } else {
        _disc = true;  // nominal minute for the timers, no physics
    }
    _local_ok = (in.time.flags & SMART_THERMAL_TIME_LOCAL_OK) != 0U && in.time.dow <= 6U &&
                in.time.minute_of_day < SMART_THERMAL_MINUTES_PER_DAY;
    if (_local_ok) {
        _dow = in.time.dow;
        _mod = in.time.minute_of_day;
    }
    advance_timers(dt);
    resolve_override();
    if (_vac_on && _have_mono && static_cast<int32_t>(_vac_end - _last_mono) <= 0) {
        _vac_on = false;
        if (smart_thermal_is_valid(_vac_ret.temp)) {
            // return temperature (design §8): an override for return_hold_min from the end
            uint32_t late = _last_mono - _vac_end;
            uint32_t hold = static_cast<uint32_t>(_cfg.return_hold_min) * static_cast<uint32_t>(60);
            if (late < hold) start_return_override(_vac_ret, hold - late);
        }
        link_set(&_vac_ret, SMART_THERMAL_Setpoint(NAN), true);
    }

    /* ---- inputs ---- */
    _t_flow_live = (smart_thermal_is_valid(in.t_flow) && in.t_flow > 0.0f && in.t_flow < 95.0f)
                       ? in.t_flow
                       : static_cast<float>(NAN);
    _power_w = smart_thermal_is_valid(in.heat_power_w) ? in.heat_power_w : static_cast<float>(NAN);
    _t_ret = (smart_thermal_is_valid(in.t_return) && in.t_return > 0.0f && in.t_return < 95.0f)
                 ? in.t_return
                 : static_cast<float>(NAN);
    if (smart_thermal_is_valid(in.t_ext) && in.t_ext > -50.0f && in.t_ext < 60.0f) {
        if (!ext_fresh()) {
            _t_ext = in.t_ext;
        } else {
            float fdt = static_cast<float>(dt);
            _t_ext += (in.t_ext - _t_ext) * (fdt / (fdt + 300.0f));
        }
        _ext_seen = true;
        _ext_age_s = 0;
    } else {
        _ext_age_s += dt;
    }

    /* ---- heating state during the last interval ---- */
    uint8_t cmd = _out;
    if (in.heat_actual == 0 || in.heat_actual == 1) {
        cmd = static_cast<uint8_t>(in.heat_actual);
    } else if (smart_thermal_is_valid(_power_w)) {
        cmd = (_power_w > _cfg.heat_power_on_w) ? 1U : 0U;
    }
    if (cmd != _cmd) {
        if (_kf_ok) events_on_command_change(cmd);
        // flow/return calibration of "radiators warm": every start from cold radiators
        _fr_on = (cmd != 0U) && _kf_ok && _xh < 0.2f && _cfg.learning_enable != 0U;
        _fr_armed = false;
        _fr_min = _fr_max = NAN;
        _fr_ret0 = _t_ret;
        _cmd = cmd;
        _cmd_on_s = 0;
        _cmd_off_s = 0;
    }
    if (_cmd != 0U) {
        _cmd_on_s += dt;
    } else {
        _cmd_off_s += dt;
    }
    blocked_step(dt, in.heat_blocked);
    water_step(dt);
    flow_return_step(dt);

    /* ---- room temperature ---- */
    bool room_ok = smart_thermal_is_valid(in.t_room) && in.t_room > -30.0f && in.t_room < 60.0f;
    if (!room_ok) {
        _room_bad_s += dt;
        if (_room_bad_s < static_cast<uint32_t>(_cfg.room_fault_min) * static_cast<uint32_t>(60)) return _out;
        abort_learning();
        _ring_n = 0;
        _mode = SMART_THERMAL_MODE_FAULT;
        _state = SMART_THERMAL_STATE_FAULT;
        _fault_s += dt;
        uint8_t out = 0;
        if (_force_rem_s > 0U) {
            out = 1;
            _state = SMART_THERMAL_STATE_FORCED;
        } else if (_pulse_on) {
            out = 1;
            _state = SMART_THERMAL_STATE_PULSE;
        } else if (_cfg.fault_mode == SMART_THERMAL_FAULT_DUTY) {
            uint32_t phase = (_fault_s / static_cast<uint32_t>(60)) % static_cast<uint32_t>(_cfg.fault_period_min);
            out = (phase < static_cast<uint32_t>(_cfg.fault_on_min)) ? 1U : 0U;
        }
        if (out != _out) {
            _out = out;
            _out_s = 0;
        } else {
            _out_s += dt;
        }
        return _out;
    }
    // physics over the whole time since the last valid reading: isolated NAN readings
    // (design §3) must not squeeze two minutes of change into one
    uint32_t pdt = dt + _room_bad_s;
    if (_room_bad_s >= static_cast<uint32_t>(_cfg.room_fault_min) * static_cast<uint32_t>(60)) {
        pdt = dt;      // back from FAULT: restart the physics from this reading
        _disc = true;
    }
    _room_bad_s = 0;
    _fault_s = 0;
    float t = in.t_room;

    /* ---- observer ---- */
    if (!_kf_ok) {
        kf_init(t);
    } else if (_disc || dt == 0U) {
        _xt = t;
        _ring_n = 0;
        _evh_s = 0;  // unknown time jump: the virtual radiators must settle again
        abort_learning();
    } else {
        float u = 0.0f;
        if (_cmd != 0U) {
            float on_end = static_cast<float>(_cmd_on_s);
            float on_start = on_end - static_cast<float>(pdt);
            float l_s = _l_mean * 60.0f;
            float act = on_end - ((on_start > l_s) ? on_start : l_s);
            u = smart_thermal_clampf(act / static_cast<float>(pdt), 0.0f, 1.0f);
        }
        kf_step(static_cast<float>(pdt), u, t);
        // radiator charge measured from the water (design §18.4): the pump runs with the
        // heating, the manifold mean is the radiator water after a couple of minutes
        // Not while the hot front travels through the radiators: flow already hot, return
        // still cold, the manifold mean overrates the radiator water (start of an ON).
        if (_cmd != 0U && _cmd_on_s >= static_cast<uint32_t>(120) && probes_ok() && water_regime_known() &&
            _t_flow_live - _t_ret <= 1.5f * (_tf_reg - _tr_reg) + 2.0f) {
            float d_reg = water_ref_c() - t;
            if (d_reg >= 5.0f) {
                float d = st_max0(0.5f * (_t_flow_live + _t_ret) - t);
                kf_measure_h(smart_thermal_clampf(powf(d / d_reg, 1.3f), 0.0f, 1.0f));
            }
        }
        ev_radiators_step(static_cast<float>(pdt), u, t);
    }
    if (mono_ok) ring_push(_last_mono, t);

    /* ---- mode ---- */
    if (!_local_ok) {
        _mode = SMART_THERMAL_MODE_NO_SCHEDULE;
    } else if (conf_total() * 100.0f < static_cast<float>(_cfg.conf_min)) {
        _mode = SMART_THERMAL_MODE_BASIC;
    } else {
        _mode = static_cast<uint8_t>(ext_fresh() ? SMART_THERMAL_MODE_FULL : SMART_THERMAL_MODE_INDOOR_ONLY);
    }

    /* ---- detection and learning ---- */
    if (!_disc && dt > 0U) {
        detect(static_cast<float>(pdt), t);
        learn(static_cast<float>(pdt), t);
        sensor_step(static_cast<float>(pdt));
    } else {
        _sc_phase = 4;  // time jump: this night does not count
    }

    /* ---- decision ---- */
    uint8_t out = decide(t);
    bool hard = _state == SMART_THERMAL_STATE_FORCED || _state == SMART_THERMAL_STATE_ANTIFREEZE ||
                _state == SMART_THERMAL_STATE_WINDOW || _state == SMART_THERMAL_STATE_PULSE;
    if (out != _out && !hard) {
        uint16_t min_s = (_out != 0U) ? _cfg.min_on_s : _cfg.min_off_s;
        if (min_s > 0U && _out_s < static_cast<uint32_t>(min_s)) out = _out;
    }
    if (out != _out) {
        _out = out;
        _out_s = 0;
        _pred_age_s = ST_PRED_REFRESH_S;
    } else {
        _out_s += dt;
    }
    if (_pred_age_s >= ST_PRED_REFRESH_S) {
        refresh_predictions(_setpoint);
        _pred_age_s = 0;
    }
    return _out;
}

void smart_thermal_room::advance_timers(uint32_t dt) {
    if (_force_rem_s > 0U) _force_rem_s = (_force_rem_s > dt) ? _force_rem_s - dt : 0U;
    if (_hold_s > 0U) _hold_s = (_hold_s > dt) ? _hold_s - dt : 0U;
    if (_win_block_s > 0U) _win_block_s = (_win_block_s > dt) ? _win_block_s - dt : 0U;
    if (_pre_rem_s > 0U) _pre_rem_s = (_pre_rem_s > dt) ? _pre_rem_s - dt : 0U;
    _pred_age_s += dt;
    _tev_age_s += dt;
    if ((_ovr_type == SMART_THERMAL_OVERRIDE_FOR || _ovr_type == SMART_THERMAL_OVERRIDE_UNTIL_NEXT ||
         _ovr_type == SMART_THERMAL_OVERRIDE_AWAY) &&
        !_ovr_pending) {
        if (_ovr_rem_s > dt) {
            _ovr_rem_s -= dt;
        } else if (_ovr_type == SMART_THERMAL_OVERRIDE_AWAY && smart_thermal_is_valid(_ovr_ret.temp)) {
            // return temperature (design §8): an override for return_hold_min from the return
            uint32_t late = dt - _ovr_rem_s;
            uint32_t hold = static_cast<uint32_t>(_cfg.return_hold_min) * static_cast<uint32_t>(60);
            if (late < hold) {
                sp_link ret = _ovr_ret;
                start_return_override(ret, hold - late);
            } else {
                clear_override();
            }
        } else {
            clear_override();
        }
    }
}

void smart_thermal_room::resolve_override() {
    if (!_ovr_pending || !_local_ok) return;
    if (_ovr_type == SMART_THERMAL_OVERRIDE_UNTIL_NEXT) {
        uint16_t mow = static_cast<uint16_t>(_dow * SMART_THERMAL_MINUTES_PER_DAY + _mod);
        uint16_t d = 0;
        if (_sched.get_next_point(mow, &d)) {
            _ovr_rem_s = static_cast<uint32_t>(d) * static_cast<uint32_t>(60);
        } else {
            _ovr_type = SMART_THERMAL_OVERRIDE_MANUAL;  // empty program: nothing to wait for
        }
    } else if (_ovr_type == SMART_THERMAL_OVERRIDE_AWAY) {
        uint16_t d = static_cast<uint16_t>((_ovr_away_mod + SMART_THERMAL_MINUTES_PER_DAY - _mod) %
                                           SMART_THERMAL_MINUTES_PER_DAY);
        if (d == 0U) d = SMART_THERMAL_MINUTES_PER_DAY;
        _ovr_rem_s = static_cast<uint32_t>(d) * static_cast<uint32_t>(60);
    }
    _ovr_pending = false;
}

/* ------------------------------------------------------------------------- */
/* Setpoint timeline: vacation > override > program, floored at antifreeze    */
/* ------------------------------------------------------------------------- */

uint16_t smart_thermal_room::horizon_min() const {
    return (_cfg.max_preheat_min == 0U) ? ST_SAFETY_HORIZON : _cfg.max_preheat_min;
}

float smart_thermal_room::base_setpoint_at(uint16_t off_min, uint8_t* level_out) const {
    uint32_t off_s = static_cast<uint32_t>(off_min) * static_cast<uint32_t>(60);
    if (level_out != NULL) *level_out = SMART_THERMAL_LEVEL_OFF;
    uint32_t hold_s = static_cast<uint32_t>(_cfg.return_hold_min) * static_cast<uint32_t>(60);
    if (_vac_on) {
        int32_t rem = static_cast<int32_t>(_vac_end - _last_mono);
        if (rem > 0 && off_s < static_cast<uint32_t>(rem)) return link_temp(_vac_sp);
        // the return part belongs to the vacation: above an older override too (design §8)
        if (smart_thermal_is_valid(_vac_ret.temp) && off_s < static_cast<uint32_t>((rem > 0) ? rem : 0) + hold_s) {
            return link_temp(_vac_ret);
        }
    }
    // a vacation with a return temperature replaces any older override when it ends
    bool vac_replaces = _vac_on && smart_thermal_is_valid(_vac_ret.temp);
    if (_ovr_type != SMART_THERMAL_OVERRIDE_NONE && !vac_replaces) {
        bool active = _ovr_type == SMART_THERMAL_OVERRIDE_MANUAL || _ovr_pending || off_s < _ovr_rem_s;
        if (active) return link_temp(_ovr_sp);
        if (_ovr_type == SMART_THERMAL_OVERRIDE_AWAY && smart_thermal_is_valid(_ovr_ret.temp) &&
            off_s < _ovr_rem_s + hold_s) {
            return link_temp(_ovr_ret);
        }
    }
    if (_local_ok) {
        uint32_t mow = (static_cast<uint32_t>(_dow) * SMART_THERMAL_MINUTES_PER_DAY + _mod + off_min) %
                       SMART_THERMAL_MINUTES_PER_WEEK;
        uint8_t lvl = _sched.get_level_at(static_cast<uint16_t>(mow));
        if (level_out != NULL) *level_out = lvl;
        return _sched.get_level_temp(lvl);
    }
    return smart_thermal_is_valid(_last_sched_sp) ? _last_sched_sp : _cfg.fallback_setpoint_c;
}

float smart_thermal_room::setpoint_at(uint16_t off_min) const {
    float s = base_setpoint_at(off_min, NULL);
    if (!smart_thermal_is_valid(s) || s < _cfg.antifreeze_c) s = _cfg.antifreeze_c;
    return s;
}

bool smart_thermal_room::next_change(uint16_t from_off, uint16_t horizon, uint16_t* at_off) const {
    uint32_t best = static_cast<uint32_t>(0xFFFFFFFF);
    if (_local_ok) {
        uint32_t mow = (static_cast<uint32_t>(_dow) * SMART_THERMAL_MINUTES_PER_DAY + _mod + from_off) %
                       SMART_THERMAL_MINUTES_PER_WEEK;
        uint16_t d = 0;
        if (_sched.get_next_point(static_cast<uint16_t>(mow), &d)) {
            best = static_cast<uint32_t>(from_off) + d;
        }
    }
    uint32_t hold_m = static_cast<uint32_t>(_cfg.return_hold_min);
    if (_vac_on) {
        int32_t rem = static_cast<int32_t>(_vac_end - _last_mono);
        if (rem > 0) {
            uint32_t m = (static_cast<uint32_t>(rem) + static_cast<uint32_t>(59)) / static_cast<uint32_t>(60);
            if (m > from_off && m < best) best = m;
            if (smart_thermal_is_valid(_vac_ret.temp) && m + hold_m > from_off && m + hold_m < best) {
                best = m + hold_m;
            }
        }
    }
    if ((_ovr_type == SMART_THERMAL_OVERRIDE_FOR || _ovr_type == SMART_THERMAL_OVERRIDE_UNTIL_NEXT ||
         _ovr_type == SMART_THERMAL_OVERRIDE_AWAY) &&
        !_ovr_pending && !(_vac_on && smart_thermal_is_valid(_vac_ret.temp))) {
        uint32_t m = (_ovr_rem_s + static_cast<uint32_t>(59)) / static_cast<uint32_t>(60);
        if (m > from_off && m < best) best = m;
        if (_ovr_type == SMART_THERMAL_OVERRIDE_AWAY && smart_thermal_is_valid(_ovr_ret.temp) &&
            m + hold_m > from_off && m + hold_m < best) {
            best = m + hold_m;
        }
    }
    if (best > horizon) return false;
    *at_off = static_cast<uint16_t>(best);
    return true;
}

/* ------------------------------------------------------------------------- */
/* Decision                                                                   */
/* ------------------------------------------------------------------------- */

/* A change toward a level flagged "nopre" is followed only from its start time (design
 * §18.6). Vacation, overrides and OFF have no flags. */
bool smart_thermal_room::preheat_allowed_at(uint16_t off_min) const {
    uint8_t lvl = SMART_THERMAL_LEVEL_OFF;
    base_setpoint_at(off_min, &lvl);
    return (_sched.get_level_flags(lvl) & SMART_THERMAL_LEVEL_NOPRE) == 0U;
}

bool smart_thermal_room::check_preheat(float t, float s_now, float* target, uint16_t* at_off) {
    uint16_t h = horizon_min();
    uint16_t off = 0;
    for (uint8_t i = 0; i < 8U; i++) {
        uint16_t c = 0;
        if (!next_change(off, h, &c)) break;
        float tgt = setpoint_at(c) - _cfg.arrival_margin_c;
        float start_below = _pre_latched ? tgt : tgt - _cfg.hyst_low_c;
        if (tgt > s_now - _cfg.hyst_low_c + 0.01f && t < start_below && preheat_allowed_at(c)) {
            // already heating: stopping costs the boiler delay again, so ask "if I stop now
            // and restart in a minute, am I still in time?" (no off-minute before a preheat)
            sim_result r;
            simulate((_out != 0U) ? 1U : 0U, c, tgt, false, &r);
            if (r.reach_min < 0) {  // starting now is already just in time (or late)
                // ... but only if heating now still changes the arrival: a few minutes
                // before the change the heat would come after it (boiler delay)
                sim_result r_on, r_off;
                simulate(0, c, NAN, false, &r_on);
                simulate(0xFFFFU, c, NAN, false, &r_off);
                if (r_on.t_end - r_off.t_end >= ST_PRE_GAIN_C) {
                    *target = tgt;
                    *at_off = c;
                    return true;
                }
            }
        }
        off = c;
    }
    return false;
}

uint8_t smart_thermal_room::decide(float t) {
    float s_now = setpoint_at(0);
    _setpoint = s_now;
    if (_local_ok) _last_sched_sp = s_now;

    // 0. forced ON
    if (_force_rem_s > 0U) {
        if (_cfg.force_max_c > 0.0f && t >= _cfg.force_max_c) {
            _force_rem_s = 0;
        } else {
            _state = SMART_THERMAL_STATE_FORCED;
            return 1;
        }
    }
    // 0b. radiator pulse (continues with an open window, no room limit)
    if (_pulse_on) {
        _state = SMART_THERMAL_STATE_PULSE;
        return 1;
    }
    // 2. antifreeze (1 = room fault is handled before)
    if (t < _cfg.antifreeze_c) {
        _af_latched = true;
    } else if (t >= _cfg.antifreeze_c + 0.5f) {
        _af_latched = false;
    }
    if (_af_latched) {
        _state = SMART_THERMAL_STATE_ANTIFREEZE;
        return 1;
    }
    // 3. open window
    if (_win_on) {
        _pre_latched = false;
        _state = SMART_THERMAL_STATE_WINDOW;
        return 0;
    }

    bool basic = (_mode == SMART_THERMAL_MODE_BASIC);
    bool timeline = _local_ok;
    float lo = s_now - _cfg.hyst_low_c;
    float hi = s_now + _cfg.hyst_high_c;

    if (!smart_thermal_is_valid(_sp_reached_for) || fabsf(s_now - _sp_reached_for) > 0.05f) {
        _sp_reached_for = s_now;
        _sp_reached = false;
    }
    if (t >= lo) _sp_reached = true;

    // 4. preheat
    bool pre = false;
    if (timeline) {
        if (_pre_latched && (_pre_rem_s == 0U || (basic && t >= _pre_target))) _pre_latched = false;
        if (_pre_latched && !basic) {
            // is the target reached by the change time with the heat already in the radiators?
            uint16_t rem = static_cast<uint16_t>(_pre_rem_s / static_cast<uint32_t>(60));
            bool done = t >= _pre_target;
            sim_result rp;
            if (!done) {
                simulate(0xFFFFU, rem, NAN, false, &rp);
                done = rp.t_end >= _pre_target;
            }
            if (done && _cfg.preheat_end_mode == SMART_THERMAL_PREHEAT_END_CONTINUOUS) {
                // the target is only setpoint - margin: stop now only if the regulation, which
                // aims at the setpoint from the change on, would not start the boiler again
                float peak_min = smart_thermal_clampf(3.0f * _tau + delay_pred_min(), 60.0f, 360.0f);
                simulate(0xFFFFU, static_cast<uint16_t>(rem + static_cast<uint16_t>(peak_min)), NAN, true, &rp);
                done = rp.peak >= _pre_target + _cfg.arrival_margin_c + _cfg.hyst_high_c;
            }
            if (done) _pre_latched = false;
        }
        float tgt = NAN;
        uint16_t at = 0;
        if (basic) {
            uint16_t off = 0;
            for (uint8_t i = 0; i < 8U; i++) {
                uint16_t c = 0;
                // already heating: keep on if the fixed preheat starts within the boiler delay
                uint16_t lead = (_out != 0U) ? static_cast<uint16_t>(delay_pred_min() + 1.5f) : 0U;
                if (!next_change(off, static_cast<uint16_t>(_cfg.basic_preheat_min + lead), &c)) break;
                float g = setpoint_at(c) - _cfg.arrival_margin_c;
                float start_below = _pre_latched ? g : g - _cfg.hyst_low_c;
                // a fixed preheat that cannot deliver heat before the change is pointless
                bool useful = _pre_latched || static_cast<float>(c) > delay_pred_min() + 1.0f;
                if (g > lo + 0.01f && t < start_below && useful && preheat_allowed_at(c)) {
                    pre = true;
                    tgt = g;
                    at = c;
                    break;
                }
                off = c;
            }
        } else {
            pre = check_preheat(t, s_now, &tgt, &at);
        }
        if (pre && !_pre_latched && _win_trial_s > 0U) {
            // a window has just been closed and the room is still going back up by itself: what
            // is missing is not known yet (design §9.5)
            float change = 0.0f;
            if (ring_change(&change) && change > 0.01f) pre = false;
        }
        if (pre && !_pre_latched) {
            _pre_latched = true;
            _pre_target = tgt;
            _pre_rem_s = static_cast<uint32_t>(at) * static_cast<uint32_t>(60);
        }
        pre = pre || _pre_latched;
    }

    // 5. regulation on the current setpoint
    bool reg;
    sim_result r;
    uint16_t peak_h = static_cast<uint16_t>(smart_thermal_clampf(3.0f * _tau + delay_pred_min(), 60.0f, 360.0f));
    if (_out != 0U) {
        simulate(0xFFFFU, peak_h, NAN, true, &r);
        bool off_cond = basic ? (t >= hi || r.peak >= hi + 0.2f) : (r.peak >= hi);
        reg = !off_cond;
    } else {
        if (basic) {
            reg = (t <= lo);
        } else {
            uint16_t lh = static_cast<uint16_t>(delay_pred_min() + 1.5f);
            simulate(0xFFFFU, lh, NAN, false, &r);
            reg = (r.t_end <= lo);
        }
        // the residual heat is already enough (design §6.2): starting now would only be
        // undone. Not when the room is clearly cold and does not rise as measured: then the
        // predicted peak is a model error and will not come (a room at the arrival margin,
        // still rising after the preheat, keeps the veto)
        float slope = 0.0f, tmax = 0.0f;
        bool rising = ring_slope(&slope, &tmax) && slope > 0.0f;
        if (reg && (t > lo - ST_PEAK_SAFETY_C || rising)) {
            simulate(0xFFFFU, peak_h, NAN, true, &r);
            float veto = (basic ? hi + 0.2f : hi) - ST_PEAK_GAP_C;
            if (r.peak >= veto) reg = false;
        }
    }

    // 6. vetoes on regulation before a downward change
    bool coast = false;
    if (reg && !basic && timeline) {
        uint16_t c = 0;
        // the heat left in the radiators helps for about 3 tau: stopping earlier saves nothing,
        // it only keeps the room below the setpoint and follows the noise of a long prediction
        float guard = (_cfg.short_guard_min > 0U) ? static_cast<float>(_cfg.short_guard_min) : delay_pred_min() + _tau;
        float ahead = _l_mean + 3.0f * _tau;
        if (ahead < guard) ahead = guard;
        if (ahead > static_cast<float>(ST_COAST_HORIZON)) ahead = static_cast<float>(ST_COAST_HORIZON);
        if (next_change(0, static_cast<uint16_t>(ahead), &c)) {
            float s_next = setpoint_at(c);
            if (s_next < s_now - 0.05f) {
                if (_cfg.end_coast_enable != 0U && _sp_reached) {
                    simulate(0xFFFFU, c, NAN, false, &r);
                    // from OFF the room must be clearly short, or the output flickers
                    float slack = (_out == 0U) ? _cfg.hyst_low_c : 0.0f;
                    if (r.t_end >= s_now - _cfg.end_margin_c - slack) {
                        reg = false;
                        coast = true;
                    }
                }
                if (reg && _out == 0U) {
                    if (static_cast<float>(c) <= guard && t >= s_now - _cfg.short_tol_c &&
                        t >= s_next - _cfg.hyst_low_c) {
                        reg = false;
                        coast = true;
                    }
                }
            }
        }
    }

    if (pre || reg) {
        _state = static_cast<uint8_t>(pre ? SMART_THERMAL_STATE_PREHEAT : SMART_THERMAL_STATE_HEATING);
        return 1;
    }
    _state = static_cast<uint8_t>((coast || _xh > 0.1f) ? SMART_THERMAL_STATE_COASTING
                                                         : SMART_THERMAL_STATE_IDLE);
    return 0;
}

void smart_thermal_room::refresh_predictions(float s_now) {
    if (!_kf_ok) return;
    sim_result r;
    uint16_t peak_h = static_cast<uint16_t>(smart_thermal_clampf(3.0f * _tau + delay_pred_min(), 60.0f, 360.0f));
    simulate(0xFFFFU, peak_h, NAN, true, &r);
    _peak = r.peak;

    _pre_in_min = -1;
    _arrival = NAN;
    if (!_local_ok || !smart_thermal_is_valid(s_now)) return;

    // first upward change in the horizon
    uint16_t h = horizon_min();
    uint16_t off = 0;
    uint16_t c = 0;
    float tgt = NAN;
    bool found = false;
    for (uint8_t i = 0; i < 8U; i++) {
        if (!next_change(off, h, &c)) break;
        float g = setpoint_at(c) - _cfg.arrival_margin_c;
        if (g > s_now - _cfg.hyst_low_c + 0.01f) {
            tgt = g;
            found = true;
            break;
        }
        off = c;
    }
    if (!found) return;
    if (!preheat_allowed_at(c)) {
        // never preheated: the room is followed from the change time
        simulate(0xFFFFU, c, NAN, false, &r);
        _arrival = r.t_end;
        return;
    }

    if (_mode == SMART_THERMAL_MODE_BASIC) {
        if (_xt < tgt) {
            _pre_in_min = static_cast<int16_t>((c > _cfg.basic_preheat_min) ? c - _cfg.basic_preheat_min : 0);
        }
        return;
    }
    if (_state == SMART_THERMAL_STATE_PREHEAT) {
        simulate(0, c, NAN, false, &r);
        _pre_in_min = 0;
        _arrival = r.t_end;
        return;
    }
    simulate(0, c, tgt, false, &r);
    if (r.reach_min < 0) {  // already late: should start now
        simulate(0, c, NAN, false, &r);
        _pre_in_min = 0;
        _arrival = r.t_end;
        return;
    }
    simulate(c, c, tgt, false, &r);  // heating starting at the change time == no preheat
    if (r.reach_min >= 0) {
        _arrival = r.t_end;
        return;  // no preheat needed
    }
    // latest start that still reaches the target: binary search
    uint16_t lo = 0;
    uint16_t hi = c;
    while (static_cast<uint16_t>(hi - lo) > 2U) {
        uint16_t mid = static_cast<uint16_t>(lo + (hi - lo) / 2U);
        simulate(mid, c, tgt, false, &r);
        if (r.reach_min >= 0) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    simulate(lo, c, NAN, false, &r);
    _pre_in_min = static_cast<int16_t>(lo);
    _arrival = r.t_end;
}

/* ------------------------------------------------------------------------- */
/* Program forwarding                                                         */
/* ------------------------------------------------------------------------- */

int8_t smart_thermal_room::add_level(const char* name, float temp_c) {
    _pred_age_s = ST_PRED_REFRESH_S;
    return _sched.add_level(name, temp_c);
}
bool smart_thermal_room::set_level(uint8_t idx, const char* name, float temp_c) {
    _pred_age_s = ST_PRED_REFRESH_S;
    _pre_latched = false;
    bool ok = _sched.set_level(idx, name, temp_c);
    relink_levels();
    return ok;
}
bool smart_thermal_room::get_level(uint8_t idx, char* name_out, float* temp_out) const {
    return _sched.get_level(idx, name_out, temp_out);
}
uint8_t smart_thermal_room::get_level_count() const { return _sched.get_level_count(); }
bool smart_thermal_room::set_level_flags(uint8_t idx, uint8_t flags) {
    _pred_age_s = ST_PRED_REFRESH_S;
    return _sched.set_level_flags(idx, flags);
}
uint8_t smart_thermal_room::get_level_flags(uint8_t idx) const { return _sched.get_level_flags(idx); }
int8_t smart_thermal_room::find_level(const char* name) const { return _sched.find_level(name); }
bool smart_thermal_room::set_day(uint8_t dow, const SMART_THERMAL_Switch* pts, uint8_t n) {
    _pred_age_s = ST_PRED_REFRESH_S;
    _pre_latched = false;
    return _sched.set_day(dow, pts, n);
}
uint8_t smart_thermal_room::get_day(uint8_t dow, SMART_THERMAL_Switch* pts_out, uint8_t max) const {
    return _sched.get_day(dow, pts_out, max);
}
bool smart_thermal_room::copy_day(uint8_t from_dow, uint8_t to_mask) {
    _pred_age_s = ST_PRED_REFRESH_S;
    _pre_latched = false;
    return _sched.copy_day(from_dow, to_mask);
}
bool smart_thermal_room::clear_day(uint8_t dow) {
    _pred_age_s = ST_PRED_REFRESH_S;
    _pre_latched = false;
    return _sched.clear_day(dow);
}
SMART_THERMAL_Err smart_thermal_room::set_program(const SMART_THERMAL_Program* p) {
    _pred_age_s = ST_PRED_REFRESH_S;
    _pre_latched = false;
    SMART_THERMAL_Err e = _sched.set_program(p);
    relink_levels();
    return e;
}
void smart_thermal_room::get_program(SMART_THERMAL_Program* p) const { _sched.get_program(p); }

float smart_thermal_room::get_setpoint_at(uint8_t dow, uint16_t minute) const {
    if (dow > 6U || minute >= SMART_THERMAL_MINUTES_PER_DAY) return NAN;
    uint8_t lvl = _sched.get_level_at(static_cast<uint16_t>(dow * SMART_THERMAL_MINUTES_PER_DAY + minute));
    float t = _sched.get_level_temp(lvl);
    return (smart_thermal_is_valid(t) && t > _cfg.antifreeze_c) ? t : _cfg.antifreeze_c;
}

#ifndef SMART_THERMAL_NO_TEXT
SMART_THERMAL_Err smart_thermal_room::parse_line(const char* line, uint8_t* err_pos) {
    if (err_pos != NULL) *err_pos = 0;
    if (line == NULL) return SMART_THERMAL_ERR_ARG;
    const char* p = line;
    while (*p == ' ' || *p == '\t') p++;
    char c = *p;
    if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
    _pred_age_s = ST_PRED_REFRESH_S;
    if (c == 'M' || c == 'W' || c == 'Q') return parse_model_line(line, err_pos);
    _pre_latched = false;
    SMART_THERMAL_Err e = _sched.parse_line(line, err_pos);
    relink_levels();
    return e;
}
void smart_thermal_room::print_program(SMART_THERMAL_WriteFn write) const {
    _sched.print_program(write);
}
#endif

/* ------------------------------------------------------------------------- */
/* Overrides, vacation, force                                                 */
/* ------------------------------------------------------------------------- */

static float st_override_temp(float temp_c) {
    if (!smart_thermal_is_valid(temp_c)) return NAN;  // antifreeze only
    return smart_thermal_clampf(temp_c, SMART_THERMAL_TEMP_MIN_C, SMART_THERMAL_TEMP_MAX_C);
}

static bool st_is_off(const char* n) {
    return (n[0] == 'O' || n[0] == 'o') && (n[1] == 'F' || n[1] == 'f') && (n[2] == 'F' || n[2] == 'f') &&
           n[3] == '\0';
}

/* A temperature, or a level of the program kept linked by index and name (design §8).
 * "OFF" = antifreeze; for a return temperature NAN means "the program", so OFF becomes the
 * lowest level temperature. */
bool smart_thermal_room::link_set(sp_link* l, const SMART_THERMAL_Setpoint& sp, bool is_return) const {
    sp_link n;
    n.level = SMART_THERMAL_LEVEL_OFF;
    n.name[0] = '\0';
    if (sp.level == NULL) {
        n.temp = st_override_temp(sp.temp_c);
    } else if (st_is_off(sp.level)) {
        n.temp = is_return ? SMART_THERMAL_TEMP_MIN_C : static_cast<float>(NAN);
    } else {
        int8_t idx = _sched.find_level(sp.level);
        if (idx < 0) return false;
        n.level = static_cast<uint8_t>(idx);
        n.temp = st_override_temp(_sched.get_level_temp(n.level));
        uint8_t i = 0;
        for (; i + 1U < SMART_THERMAL_NAME_LEN && sp.level[i] != '\0'; i++) n.name[i] = sp.level[i];
        n.name[i] = '\0';
    }
    *l = n;
    return true;
}

float smart_thermal_room::link_temp(const sp_link& l) const {
    if (l.level == SMART_THERMAL_LEVEL_OFF) return l.temp;
    float t = _sched.get_level_temp(l.level);
    return smart_thermal_is_valid(t) ? st_override_temp(t) : l.temp;
}

/* After a program change: find the linked levels again by name; a level that no longer
 * exists leaves its last known temperature. */
void smart_thermal_room::relink_levels() {
    sp_link* const links[4] = {&_ovr_sp, &_ovr_ret, &_vac_sp, &_vac_ret};
    for (uint8_t i = 0; i < 4U; i++) {
        sp_link* l = links[i];
        if (l->level == SMART_THERMAL_LEVEL_OFF) continue;
        int8_t idx = _sched.find_level(l->name);
        if (idx >= 0) {
            l->level = static_cast<uint8_t>(idx);
            l->temp = st_override_temp(_sched.get_level_temp(l->level));
        } else {
            l->level = SMART_THERMAL_LEVEL_OFF;
        }
    }
    _pred_age_s = ST_PRED_REFRESH_S;
}

void smart_thermal_room::start_return_override(const sp_link& ret, uint32_t rem_s) {
    _ovr_type = SMART_THERMAL_OVERRIDE_FOR;
    _ovr_sp = ret;
    _ovr_rem_s = rem_s;
    _ovr_pending = false;
    link_set(&_ovr_ret, SMART_THERMAL_Setpoint(NAN), true);
    _pre_latched = false;
    _pred_age_s = ST_PRED_REFRESH_S;
}

bool smart_thermal_room::set_override_until_next(SMART_THERMAL_Setpoint sp) {
    sp_link l;
    if (!link_set(&l, sp, false)) return false;
    link_set(&_ovr_ret, SMART_THERMAL_Setpoint(NAN), true);
    _ovr_type = SMART_THERMAL_OVERRIDE_UNTIL_NEXT;
    _ovr_sp = l;
    _ovr_rem_s = 0;
    _ovr_pending = true;
    _pre_latched = false;
    _pred_age_s = ST_PRED_REFRESH_S;
    resolve_override();
    return true;
}

bool smart_thermal_room::set_override_for(SMART_THERMAL_Setpoint sp, uint16_t minutes) {
    if (minutes == 0U) {
        clear_override();
        return true;
    }
    sp_link l;
    if (!link_set(&l, sp, false)) return false;
    link_set(&_ovr_ret, SMART_THERMAL_Setpoint(NAN), true);
    _ovr_type = SMART_THERMAL_OVERRIDE_FOR;
    _ovr_sp = l;
    _ovr_rem_s = static_cast<uint32_t>(minutes) * static_cast<uint32_t>(60);
    _ovr_pending = false;
    _pre_latched = false;
    _pred_age_s = ST_PRED_REFRESH_S;
    return true;
}

bool smart_thermal_room::set_override_manual(SMART_THERMAL_Setpoint sp) {
    sp_link l;
    if (!link_set(&l, sp, false)) return false;
    link_set(&_ovr_ret, SMART_THERMAL_Setpoint(NAN), true);
    _ovr_type = SMART_THERMAL_OVERRIDE_MANUAL;
    _ovr_sp = l;
    _ovr_rem_s = 0;
    _ovr_pending = false;
    _pre_latched = false;
    _pred_age_s = ST_PRED_REFRESH_S;
    return true;
}

bool smart_thermal_room::set_away_until(uint8_t hour, uint8_t minute, SMART_THERMAL_Setpoint sp,
                                        SMART_THERMAL_Setpoint return_sp) {
    if (hour > 23U || minute > 59U) return false;
    sp_link l, r;
    if (!link_set(&l, sp, false) || !link_set(&r, return_sp, true)) return false;
    _ovr_type = SMART_THERMAL_OVERRIDE_AWAY;
    _ovr_sp = l;
    _ovr_ret = r;
    _ovr_away_mod = static_cast<uint16_t>(static_cast<uint16_t>(hour) * 60U + minute);
    _ovr_rem_s = 0;
    _ovr_pending = true;
    _pre_latched = false;
    _pred_age_s = ST_PRED_REFRESH_S;
    resolve_override();
    return true;
}

void smart_thermal_room::clear_override() {
    _ovr_type = SMART_THERMAL_OVERRIDE_NONE;
    link_set(&_ovr_sp, SMART_THERMAL_Setpoint(NAN), false);
    link_set(&_ovr_ret, SMART_THERMAL_Setpoint(NAN), true);
    _ovr_rem_s = 0;
    _ovr_pending = false;
    _pre_latched = false;
    _pred_age_s = ST_PRED_REFRESH_S;
}

void smart_thermal_room::get_override_info(SMART_THERMAL_OverrideInfo* info) const {
    if (info == NULL) return;
    bool away = (_ovr_type == SMART_THERMAL_OVERRIDE_AWAY);
    info->type = _ovr_type;
    info->temp_c = link_temp(_ovr_sp);
    info->level = _ovr_sp.level;
    info->return_temp_c = away ? link_temp(_ovr_ret) : static_cast<float>(NAN);
    info->return_level = away ? _ovr_ret.level : static_cast<uint8_t>(SMART_THERMAL_LEVEL_OFF);
    if (_ovr_type == SMART_THERMAL_OVERRIDE_NONE) {
        info->remaining_min = 0;
    } else if (_ovr_type == SMART_THERMAL_OVERRIDE_MANUAL || _ovr_pending) {
        info->remaining_min = 0xFFFFU;
    } else {
        uint32_t m = (_ovr_rem_s + static_cast<uint32_t>(59)) / static_cast<uint32_t>(60);
        info->remaining_min = static_cast<uint16_t>((m > static_cast<uint32_t>(0xFFFE)) ? static_cast<uint32_t>(0xFFFE) : m);
    }
}

bool smart_thermal_room::set_vacation(uint32_t end_mono_s, SMART_THERMAL_Setpoint sp, SMART_THERMAL_Setpoint return_sp) {
    sp_link l, r;
    if (!link_set(&l, sp, false) || !link_set(&r, return_sp, true)) return false;
    _vac_on = true;
    _vac_end = end_mono_s;
    _vac_sp = l;
    _vac_ret = r;
    _pre_latched = false;
    _pred_age_s = ST_PRED_REFRESH_S;
    return true;
}

void smart_thermal_room::clear_vacation() {
    _vac_on = false;
    link_set(&_vac_ret, SMART_THERMAL_Setpoint(NAN), true);
    _pre_latched = false;
    _pred_age_s = ST_PRED_REFRESH_S;
}

bool smart_thermal_room::get_vacation(uint32_t* end_mono_s, float* temp_c, float* return_temp_c, uint8_t* level,
                                      uint8_t* return_level) const {
    if (end_mono_s != NULL) *end_mono_s = _vac_end;
    if (temp_c != NULL) *temp_c = link_temp(_vac_sp);
    if (return_temp_c != NULL) *return_temp_c = link_temp(_vac_ret);
    if (level != NULL) *level = _vac_sp.level;
    if (return_level != NULL) *return_level = _vac_ret.level;
    return _vac_on;
}

void smart_thermal_room::force_on_for(uint16_t minutes) {
    if (minutes == 0U) {
        clear_force();
        return;
    }
    if (minutes > 240U) minutes = 240U;
    _force_rem_s = static_cast<uint32_t>(minutes) * static_cast<uint32_t>(60);
}

void smart_thermal_room::clear_force() {
    _force_rem_s = 0;
}

uint16_t smart_thermal_room::get_force_remaining_min() const {
    return static_cast<uint16_t>((_force_rem_s + static_cast<uint32_t>(59)) / static_cast<uint32_t>(60));
}

/* ------------------------------------------------------------------------- */
/* Radiator pulse                                                             */
/* ------------------------------------------------------------------------- */

float smart_thermal_room::pulse_estimate_s() const {
    // time for the radiator charge to reach "warm" (h_cut), boiler delay included
    float h = _kf_ok ? _xh : 0.0f;
    if (h >= _hcut) return 0.0f;
    float delay = _l_mean;
    if (_cmd != 0U) {
        delay -= static_cast<float>(_cmd_on_s) / 60.0f;
        if (delay < 0.0f) delay = 0.0f;
    }
    float m = delay + _tau * logf((1.0f - h) / (1.0f - _hcut));
    float cap = static_cast<float>(_cfg.pulse_timeout_min);
    return 60.0f * ((m < cap) ? m : cap);
}

void smart_thermal_room::heat_radiators() {
    _pulse_on = true;
    _pulse_new = true;
    _pulse_s = 0;
    _pulse_est_s = pulse_estimate_s();
}

void smart_thermal_room::clear_heat_radiators() {
    _pulse_on = false;
}

bool smart_thermal_room::is_heating_radiators() const {
    return _pulse_on;
}

uint16_t smart_thermal_room::get_pulse_remaining_min() const {
    if (!_pulse_on) return 0;
    float rem = pulse_estimate_s();
    float to = static_cast<float>(_cfg.pulse_timeout_min) * 60.0f - static_cast<float>(_pulse_s);
    if (rem > to) rem = to;
    if (rem < 0.0f) rem = 0.0f;
    return static_cast<uint16_t>((rem + 59.0f) / 60.0f);
}

void smart_thermal_room::flow_return_step(uint32_t dt_s) {
    bool sensors = smart_thermal_is_valid(_t_flow_live) && smart_thermal_is_valid(_t_ret);
    float diff = sensors ? _t_flow_live - _t_ret : 0.0f;
    uint32_t timeout_s = static_cast<uint32_t>(_cfg.pulse_timeout_min) * static_cast<uint32_t>(60);

    // Until the return regime is learned, the radiators are warm when flow - return drops
    // below pulse_dt_c after having been above it with the boiler really heating:
    //  - the flow has risen from its lowest value since the heating went on (warm water left
    //    in the pipes by the last cycle also makes a difference, which mixing then cancels);
    //  - and it is still near its highest value (falling flow = hot water priority).
    bool warm = false;
    if (sensors && _cmd != 0U) {
        if (!smart_thermal_is_valid(_fr_min) || _t_flow_live < _fr_min) {
            _fr_min = _t_flow_live;
            _fr_max = _t_flow_live;
        }
        if (_t_flow_live > _fr_max) _fr_max = _t_flow_live;
        bool heating = _t_flow_live >= _fr_min + ST_FLOW_STEP_C && _t_flow_live >= _fr_max - ST_FLOW_STEP_C;
        if (heating && diff >= _cfg.pulse_dt_c) _fr_armed = true;
        warm = _fr_armed && heating && diff < _cfg.pulse_dt_c;
    }

    // Calibration: the model charge when the radiators are warm is the learned h_cut.
    bool reg_ret = sensors && smart_thermal_is_valid(_tr_reg);
    if (_fr_on) {
        if (_cmd == 0U || !sensors || _cmd_on_s > timeout_s) {
            _fr_on = false;
        } else if (reg_ret && smart_thermal_is_valid(_fr_ret0)) {
            // radiators warm when the return has made 90 % of its rise to the regime
            float span = _tr_reg - _fr_ret0;
            if (span < 3.0f) {
                _fr_on = false;  // already warm: nothing to calibrate
            } else if ((_t_ret - _fr_ret0) >= 0.9f * span) {
                if (_kf_ok && !_anom_on) apply_param(&_hcut, &_w_hcut, _xh, 1.0f, 20.0f, 0.05f, 0.95f, 0.1f);
                _fr_on = false;
            }
        } else if (!reg_ret && warm) {
            if (_kf_ok && !_anom_on) {
                apply_param(&_hcut, &_w_hcut, _xh, 1.0f, 20.0f, 0.05f, 0.95f, 0.1f);
            }
            _fr_on = false;
        }
    }

    // Pulse: sensors if present, otherwise the model charge; always the safety timeout.
    if (_pulse_on) {
        if (_pulse_new) {
            _pulse_new = false;  // the time of this step elapsed before the request
            _pulse_ret0 = _t_ret;
        } else {
            _pulse_s += dt_s;
        }
        bool done = _pulse_s >= timeout_s;
        if (!done) {
            if (reg_ret && smart_thermal_is_valid(_pulse_ret0)) {
                // return at 90 % of its rise to the regime; already near it: done
                float span = _tr_reg - _pulse_ret0;
                done = span < 3.0f || (_t_ret - _pulse_ret0) >= 0.9f * span;
            } else if (sensors) {
                // a circuit still hot from the last cycle may never show the difference: with
                // a hot return the model charge decides, not the timeout
                bool still_hot = !_fr_armed && diff < _cfg.pulse_dt_c && _t_ret >= ST_RETURN_HOT_C;
                done = warm || (still_hot && _kf_ok && _xh >= _hcut);
            } else if (_kf_ok && _mode != SMART_THERMAL_MODE_FAULT) {
                done = _xh >= _hcut;
            } else {
                done = static_cast<float>(_pulse_s) >= _pulse_est_s;
            }
        }
        if (done) _pulse_on = false;
    }
}

/* ------------------------------------------------------------------------- */
/* Persistence                                                                */
/* ------------------------------------------------------------------------- */

#if defined(__GNUC__)
__attribute__((noinline))
#endif
static void st_limit(float* v, float lo, float hi, float def) {
    *v = smart_thermal_is_valid(*v) ? smart_thermal_clampf(*v, lo, hi) : def;
}

void smart_thermal_room::clamp_model() {
    st_limit(&_k, 1.0f / 200.0f, 1.0f / SMART_THERMAL_HOUSE_TAU_MIN_H, 1.0f / 25.0f);
    st_limit(&_p, 0.3f, SMART_THERMAL_POWER_MAX_C_H, 2.0f);
    st_limit(&_tau, 3.0f, 120.0f, 25.0f);
    st_limit(&_l_mean, 0.0f, 30.0f, 5.0f);
    st_limit(&_l_dev, 0.0f, 15.0f, 2.0f);
    st_limit(&_tev, -40.0f, 40.0f, static_cast<float>(NAN));  // NAN = unknown, allowed
    st_limit(&_hcut, 0.05f, 0.95f, 0.33f);
    st_limit(&_tf_reg, 20.0f, 95.0f, static_cast<float>(NAN));  // NAN = unknown, allowed
    st_limit(&_tr_reg, 20.0f, 95.0f, static_cast<float>(NAN));
    st_limit(&_w_k, 0.0f, 80.0f, 0.0f);
    st_limit(&_w_p, 0.0f, 60.0f, 0.0f);
    st_limit(&_w_tau, 0.0f, 100.0f, 0.0f);
    st_limit(&_w_l, 0.0f, 100.0f, 0.0f);
    st_limit(&_w_tev, 0.0f, 30.0f, 0.0f);
    st_limit(&_w_hcut, 0.0f, 20.0f, 0.0f);
}

/* ------------------------------------------------------------------------- */
/* Diagnostics                                                                */
/* ------------------------------------------------------------------------- */

uint8_t smart_thermal_room::get_output() const { return _out; }
uint8_t smart_thermal_room::get_state() const { return _state; }
uint8_t smart_thermal_room::get_mode() const { return _mode; }
float smart_thermal_room::get_setpoint() const { return _setpoint; }
float smart_thermal_room::get_room_temp() const { return _kf_ok ? _xt : static_cast<float>(NAN); }

const char* smart_thermal_room::get_active_level_name() const {
    if (_vac_on) return "VACATION";
    if (_ovr_type == SMART_THERMAL_OVERRIDE_AWAY) return "AWAY";
    if (_ovr_type != SMART_THERMAL_OVERRIDE_NONE) return "OVERRIDE";
    if (!_local_ok) return "";
    uint8_t lvl = SMART_THERMAL_LEVEL_OFF;
    base_setpoint_at(0, &lvl);
    return _sched.get_level_name(lvl);
}

bool smart_thermal_room::get_next_change(SMART_THERMAL_Change* out) const {
    if (out == NULL) return false;
    // skip switch points that do not change the effective setpoint (e.g. hidden by an override)
    float s_now = setpoint_at(0);
    uint16_t off = 0;
    for (uint8_t i = 0; i < 16U; i++) {
        uint16_t c = 0;
        if (!next_change(off, static_cast<uint16_t>(SMART_THERMAL_MINUTES_PER_WEEK), &c)) return false;
        float s = setpoint_at(c);
        if (fabsf(s - s_now) > 0.05f) {
            uint8_t lvl = SMART_THERMAL_LEVEL_OFF;
            base_setpoint_at(c, &lvl);
            out->in_min = c;
            out->temp_c = s;
            out->level = lvl;
            return true;
        }
        off = c;
    }
    return false;
}

int16_t smart_thermal_room::get_preheat_start_in_min() const { return _pre_in_min; }
float smart_thermal_room::get_predicted_arrival_temp() const { return _arrival; }
float smart_thermal_room::get_predicted_peak() const { return _peak; }
float smart_thermal_room::get_predicted_overshoot() const {
    return (smart_thermal_is_valid(_peak) && smart_thermal_is_valid(_setpoint)) ? _peak - _setpoint : static_cast<float>(NAN);
}
float smart_thermal_room::get_virtual_t_ext() const { return _tev; }
float smart_thermal_room::get_house_time_constant_h() const { return 1.0f / _k; }
float smart_thermal_room::get_heating_power() const { return _p; }
float smart_thermal_room::get_radiator_time_constant_min() const { return _tau; }
float smart_thermal_room::get_boiler_delay_min() const { return _l_mean; }
float smart_thermal_room::get_radiator_charge() const { return _xh; }
float smart_thermal_room::get_internal_gain() const { return _xq; }
uint8_t smart_thermal_room::get_model_confidence() const {
    return static_cast<uint8_t>(conf_total() * 100.0f + 0.5f);
}
bool smart_thermal_room::is_window_open() const { return _win_on; }
bool smart_thermal_room::is_anomaly() const { return _anom_on || _hold_s > 0U; }
float smart_thermal_room::get_heat_power_w() const { return _power_w; }
float smart_thermal_room::get_radiator_warm_charge() const { return _hcut; }
float smart_thermal_room::get_flow_regime_c() const { return _tf_reg; }
float smart_thermal_room::get_return_regime_c() const { return _tr_reg; }

/* ---- flow and return probes (design §18.1, §18.3) ---- */

bool smart_thermal_room::probes_ok() const {
    return smart_thermal_is_valid(_t_flow_live) && smart_thermal_is_valid(_t_ret);
}

bool smart_thermal_room::water_regime_known() const {
    return smart_thermal_is_valid(_tf_reg) && smart_thermal_is_valid(_tr_reg);
}

/* Water temperature used by φ: the mean radiator water at steady state once learned,
 * otherwise the configured flow, otherwise 0 (φ ≡ 1). Never the live reading:
 * with the pump stopped the probes read still water in the pipes (design §18.5). */
float smart_thermal_room::water_ref_c() const {
    if (water_regime_known()) return 0.5f * (_tf_reg + _tr_reg);
    return _cfg.t_flow_c;
}

/* Flow and return at steady state (design §5.1, §24). Only readings of a circuit that really
 * receives heat count: with hot water priority flow and return nearly touch, however steady they
 * are. The level of the flow alone does not tell: the boiler may just be set lower. */
void smart_thermal_room::water_regime_step(float dt_s) {
    bool known = water_regime_known();
    float need = known ? 0.5f * (_tf_reg - _tr_reg) : ST_RG_DIFF_C;
    if (need < ST_RG_DIFF_C) need = ST_RG_DIFF_C;
    if (_cmd == 0U || _cmd_on_s < static_cast<uint32_t>(1200) || _blk_hold || _t_flow_live - _t_ret < need ||
        fabsf(_t_flow_live - _flow_ema) >= 0.25f) {
        return;
    }
    if (smart_thermal_is_valid(_tf_reg) && fabsf(_t_flow_live - _tf_reg) <= ST_RG_NEAR_C) {
        _rg_s = 0.0f;
        _rg_seen = true;
        if (fabsf(_t_ret - _ret_ema) >= 0.25f) return;  // the return is still rising
        float g = dt_s / (dt_s + 3.0f * 3600.0f);
        _tf_reg += (_t_flow_live - _tf_reg) * g;
        _tr_reg = known ? _tr_reg + (_t_ret - _tr_reg) * g : _t_ret;
        return;
    }
    // no flow measured yet (t_flow_c is an estimate), or the boiler is set differently: the new
    // one is accepted once it has lasted long enough, also over more heating cycles. The flow is
    // enough: with slow radiators the return hardly ever gets steady
    if (_rg_s <= 0.0f || fabsf(_t_flow_live - _rg_flow) > ST_RG_SAME_C) {
        _rg_s = 0.0f;
        _rg_flow = _t_flow_live;
    }
    _rg_s += dt_s;
    _rg_flow += (_t_flow_live - _rg_flow) * dt_s / _rg_s;  // mean of the candidate
    bool seen = known || _rg_seen;
    if (_rg_s < (seen ? ST_RG_NEW_S : ST_RG_FIRST_S)) return;
    _rg_s = 0.0f;
    _rg_seen = true;
    if (seen && _tf_reg > 25.0f && _rg_flow > 25.0f) {
        // the same radiators with different water (EN 442, as in phi()): the temperatures over the
        // room scale together, the power with their 1.3 power. Not for the first measure: P was
        // learned with the real water, only the estimate was wrong
        float r = (_rg_flow - 20.0f) / (_tf_reg - 20.0f);
        if (known) _tr_reg = 20.0f + (_tr_reg - 20.0f) * r;
        _p *= smart_thermal_clampf(powf(r, 1.3f), 0.6f, 1.5f);
        _p = smart_thermal_clampf(_p, 0.3f, SMART_THERMAL_POWER_MAX_C_H);
        abort_learning();  // stretches begun with the old water
        _pred_age_s = ST_PRED_REFRESH_S;
    }
    _tf_reg = _rg_flow;
}

void smart_thermal_room::water_step(uint32_t dt_s) {
    if (!probes_ok()) {
        _flow_ema = _ret_ema = NAN;
        _lm_on = false;
        return;
    }
    float dt = static_cast<float>(dt_s);
    float a = dt / (dt + 300.0f);
    if (!smart_thermal_is_valid(_flow_ema) || !smart_thermal_is_valid(_ret_ema)) {
        _flow_ema = _t_flow_live;
        _ret_ema = _t_ret;
    } else {
        _flow_ema += (_t_flow_live - _flow_ema) * a;
        _ret_ema += (_t_ret - _ret_ema) * a;
    }
    if (_cfg.learning_enable == 0U) return;

    water_regime_step(dt);

    // 18.3 boiler delay: from ON to the flow at half of its rise to the regime
    if (_lm_on) {
        if (_cmd == 0U || _cmd_on_s > static_cast<uint32_t>(3600) || !smart_thermal_is_valid(_tf_reg)) {
            _lm_on = false;
        } else if (_t_flow_live >= _lm_flow0 + 0.5f * (_tf_reg - _lm_flow0)) {
            learn_delay((static_cast<float>(_cmd_on_s) - 0.5f * dt) / 60.0f, 1.0f);
            _lm_on = false;
        }
    }
}
/* Heat source blocked (design §3): the block itself and the transient after it are kept
 * out of learning. With the probes and a learned flow regime the transient lasts until the
 * flow is back within 5 °C of it (the DHW threshold of §18.4), at most 30 min; otherwise
 * 10 min. Observer, prediction and output are not affected. */
void smart_thermal_room::blocked_step(uint32_t dt_s, int8_t flag) {
    if (flag == 1) {
        _blk_hold = true;
        _blk_after_s = 0;
        _fr_on = false;  // nor a calibration of "radiators warm"
        return;
    }
    if (!_blk_hold) return;
    _blk_after_s += dt_s;
    if (_cmd != 0U && probes_ok() && smart_thermal_is_valid(_tf_reg)) {
        if (_t_flow_live >= _tf_reg - 5.0f || _blk_after_s >= static_cast<uint32_t>(1800)) _blk_hold = false;
    } else if (_blk_after_s >= static_cast<uint32_t>(600)) {
        _blk_hold = false;
    }
}

bool smart_thermal_room::is_house_empty() const {
    return _vac_on || _ovr_type == SMART_THERMAL_OVERRIDE_AWAY;
}
