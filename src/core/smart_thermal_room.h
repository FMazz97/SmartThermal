/**
 * @file smart_thermal_room.h
 * @brief Predictive heating controller for one room (native ESP-IDF / core API).
 *
 * The room receives time, temperatures and (optionally) the real heating state once a
 * minute through update(), and returns 1 (heat) or 0 (no heat). It owns the weekly
 * program, a self-learning thermal model and the predictive logic: optimal preheat
 * start, early stop against radiator overshoot, early stop before a lower period,
 * open-window detection, overrides, vacation, forced ON, radiator pulse, degraded modes.
 * See docs/design.md for the full design.
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#ifndef SMART_THERMAL_ROOM_H
#define SMART_THERMAL_ROOM_H

#include "smart_thermal_types.h"
#include "smart_thermal_schedule.h"

class smart_thermal_room {
  public:
    smart_thermal_room();

    /**
     * Apply a configuration (NULL = defaults), reset the learned model to the initial
     * parameters of the configuration and clear the runtime state. The program is kept.
     */
    void begin(const SMART_THERMAL_Config* cfg = NULL);

    /** Change the configuration at runtime; the learned model is kept. */
    void set_config(const SMART_THERMAL_Config& cfg);
    void get_config(SMART_THERMAL_Config* cfg) const;

    /** One control step (reference rate: once a minute). @return 1 = heat ON, 0 = OFF. */
    uint8_t update(const SMART_THERMAL_Inputs& in);
    /** Shortcut: heat_actual unknown, no flow temperature, no measured power. */
    uint8_t update(const SMART_THERMAL_Time& time, float t_room, float t_ext);

    /* ---- weekly program (forwarded to the schedule) ---- */

    int8_t add_level(const char* name, float temp_c);
    bool set_level(uint8_t idx, const char* name, float temp_c);
    bool get_level(uint8_t idx, char* name_out, float* temp_out) const;
    /** Level flags, e.g. SMART_THERMAL_LEVEL_NOPRE (never preheated). */
    bool set_level_flags(uint8_t idx, uint8_t flags);
    uint8_t get_level_flags(uint8_t idx) const;
    uint8_t get_level_count() const;
    int8_t find_level(const char* name) const;
    bool set_day(uint8_t dow, const SMART_THERMAL_Switch* pts, uint8_t n);
    uint8_t get_day(uint8_t dow, SMART_THERMAL_Switch* pts_out, uint8_t max) const;
    bool copy_day(uint8_t from_dow, uint8_t to_mask);
    bool clear_day(uint8_t dow);
    SMART_THERMAL_Err set_program(const SMART_THERMAL_Program* p);
    void get_program(SMART_THERMAL_Program* p) const;
    /** Program setpoint at a day/minute (antifreeze when OFF), overrides ignored. */
    float get_setpoint_at(uint8_t dow, uint16_t minute) const;
    /** Program as portable bytes (same on every MCU). @return length, 0 if buf too small. */
    size_t export_program_bin(uint8_t* buf, size_t size) const;
    SMART_THERMAL_Err import_program_bin(const uint8_t* buf, size_t len);
#ifndef SMART_THERMAL_NO_TEXT
    /**
     * Apply one text line: program lines (L, D) or learned-model lines (M, W, Q).
     * See docs/design.md §7.3 and §12.
     */
    SMART_THERMAL_Err parse_line(const char* line, uint8_t* err_pos = NULL);
    /** Print the program (L, D lines). */
    void print_program(SMART_THERMAL_WriteFn write) const;
    /** Print the learned model (M, W, Q lines). */
    void print_model(SMART_THERMAL_WriteFn write) const;
#endif

    /* ---- overrides (one at a time; a new one replaces the previous) ---- */

    /*
     * Every temperature below may also be a level name: set_override_for("Comfort", 60).
     * @return false when a level name is unknown (nothing changes).
     */

    /** sp until the next switch point of the program. */
    bool set_override_until_next(SMART_THERMAL_Setpoint sp);
    /** sp for the given minutes. */
    bool set_override_for(SMART_THERMAL_Setpoint sp, uint16_t minutes);
    /** sp until clear_override(). */
    bool set_override_manual(SMART_THERMAL_Setpoint sp);
    /**
     * Day out: temp_c (NAN = antifreeze) until hh:mm local. From the return time:
     * return_temp_c for return_hold_min minutes (NAN = the program at once), then the
     * program. The preheat reaches the return temperature at the return time.
     */
    bool set_away_until(uint8_t hour, uint8_t minute, SMART_THERMAL_Setpoint sp,
                        SMART_THERMAL_Setpoint return_sp = SMART_THERMAL_Setpoint(NAN));
    void clear_override();
    void get_override_info(SMART_THERMAL_OverrideInfo* info) const;

    /**
     * Vacation until end_mono_s (same clock as SMART_THERMAL_Time::mono_s), temp_c NAN =
     * antifreeze. From the end: return_temp_c for return_hold_min minutes (NAN = the
     * program at once). Not saved: after a reboot the sketch sets it again.
     */
    bool set_vacation(uint32_t end_mono_s, SMART_THERMAL_Setpoint sp,
                      SMART_THERMAL_Setpoint return_sp = SMART_THERMAL_Setpoint(NAN));
    void clear_vacation();
    /**
     * @return true when a vacation is active; outputs may be NULL. Levels:
     * SMART_THERMAL_LEVEL_OFF when the temperature is not a program level.
     */
    bool get_vacation(uint32_t* end_mono_s, float* temp_c, float* return_temp_c = NULL, uint8_t* level = NULL,
                      uint8_t* return_level = NULL) const;

    /** Heat ON for the given minutes (1..240) whatever the temperature. */
    void force_on_for(uint16_t minutes);
    void clear_force();
    uint16_t get_force_remaining_min() const;

    /**
     * Short pulse that only warms the radiators up: ON until they are warm (flow - return
     * below pulse_dt_c when measured, otherwise the learned radiator charge), at most
     * pulse_timeout_min. No room temperature limit; continues with an open window.
     */
    void heat_radiators();
    void clear_heat_radiators();
    bool is_heating_radiators() const;
    uint16_t get_pulse_remaining_min() const;   /**< model estimate, 0 when not running */

    /* ---- persistence of the learned model ---- */

    /** Learned model as portable bytes (SMART_THERMAL_MODEL_BIN_SIZE). @return length or 0. */
    size_t export_model_bin(uint8_t* buf, size_t size) const;
    SMART_THERMAL_Err import_model_bin(const uint8_t* buf, size_t len);
    /** Forget everything learned and restart from the initial parameters. */
    void reset_learning();

    /* ---- diagnostics ---- */

    uint8_t get_output() const;
    uint8_t get_state() const;                 /**< SMART_THERMAL_State */
    uint8_t get_mode() const;                  /**< SMART_THERMAL_Mode */
    float get_setpoint() const;                /**< effective setpoint now */
    float get_room_temp() const;               /**< filtered room temperature */
    const char* get_active_level_name() const; /**< level, or VACATION / AWAY / OVERRIDE */
    bool get_next_change(SMART_THERMAL_Change* out) const;
    int16_t get_preheat_start_in_min() const;  /**< -1 none, 0 = preheating now */
    float get_predicted_arrival_temp() const;  /**< at the next upward change, NAN if none */
    float get_predicted_peak() const;          /**< peak if the heating stays/goes off now */
    float get_predicted_overshoot() const;     /**< peak - setpoint */
    float get_virtual_t_ext() const;           /**< outdoor estimate (INDOOR_ONLY), NAN if unknown */
    float get_house_time_constant_h() const;   /**< 1/k */
    float get_heating_power() const;           /**< P, °C/h */
    float get_radiator_time_constant_min() const;
    float get_boiler_delay_min() const;
    float get_radiator_charge() const;         /**< h, 0..1 */
    float get_internal_gain() const;           /**< q, °C/h */
    uint8_t get_model_confidence() const;      /**< 0..100 % */
    bool is_window_open() const;
    bool is_anomaly() const;                   /**< anomaly running or learning on hold */
    float get_heat_power_w() const;            /**< last measured power (reserved), NAN if none */
    float get_radiator_warm_charge() const;    /**< learned charge meaning "radiators warm" */
    float get_flow_regime_c() const;           /**< learned flow temperature at steady state, NAN = unknown */
    float get_return_regime_c() const;         /**< learned return temperature at steady state, NAN = unknown */
    /**
     * Position check of the room sensor (SMART_THERMAL_SensorCheck), information only. It
     * compares, on nights with the heating off, the cooling just after the stop with the
     * cooling some hours later. Needs the outdoor temperature; restarts after a reboot.
     */
    uint8_t get_sensor_check() const;
    float get_sensor_ratio() const;            /**< mean early / late cooling rate, NAN = no night yet */
    bool is_house_empty() const;               /**< vacation or day out active */

  private:
    /* simulation result */
    struct sim_result {
        float    t_end;
        float    peak;
        int16_t  reach_min;   /* -1 = target not reached */
    };

    /* learning segment (linear fit of a steady regime) */
    struct segment {
        uint8_t  type;        /* 0 none, 1 cool, 2 heat */
        uint8_t  virt;        /* 1 = virtual outdoor temperature used */
        uint16_t n;
        float    y0;          /* first reading */
        float    t_prev;      /* last reading */
        float    cum_d, cum_b;            /* running integrals of the known drive and of the regressor */
        float    sa, sb, saa, sab, sbb;   /* trajectory fit A = a + theta·B (design §18.8) */
        float    s_t, s_dte, s_q, s_h, s_hphi, s_model;
        uint32_t dur_s;
        uint8_t  empty;       /* 1 = every sample in an empty-house night */
    };

    /* identification event: joint fit of k, P and tau_rad (design §18.8, proposal 3) */
    static const uint8_t EV_N = 7;   /* tau_rad candidates */
    struct cold_event {
        uint8_t  on;
        uint8_t  virt;                   /* 1 = virtual outdoor temperature (k not updated) */
        uint16_t n;
        uint32_t s, on_s, off_after_s;   /* elapsed, heating time, off time after the first ON */
        float    t0, t_prev;
        float    cum_loss, cum_q;        /* ∫(T - Te) dt, ∫q_prior dt */
        float    syy;
        float    cum_h[EV_N];            /* ∫h·φ dt per candidate */
        float    a[EV_N][6];             /* normal matrix, packed upper triangle (k, P, intercept) */
        float    b[EV_N][3];
    };

    /* ---- timeline (smart_thermal_room.cpp) ---- */
    float base_setpoint_at(uint16_t off_min, uint8_t* level_out) const;
    float setpoint_at(uint16_t off_min) const;
    bool next_change(uint16_t from_off, uint16_t horizon, uint16_t* at_off) const;
    uint16_t horizon_min() const;
    void resolve_override();
    /* temperature or level of an override, day out or vacation (design §8) */
    struct sp_link {
        float   temp;       /* temperature, or the last known one of the level */
        uint8_t level;      /* program level, SMART_THERMAL_LEVEL_OFF = a temperature */
        char    name[SMART_THERMAL_NAME_LEN];
    };
    bool link_set(sp_link* l, const SMART_THERMAL_Setpoint& sp, bool is_return) const;
    float link_temp(const sp_link& l) const;
    void relink_levels();
    void start_return_override(const sp_link& ret, uint32_t rem_s);
    void advance_timers(uint32_t dt_s);
    uint8_t decide(float t);
    bool check_preheat(float t, float s_now, float* target, uint16_t* at_off);
    bool preheat_allowed_at(uint16_t off_min) const;
    void refresh_predictions(float s_now);
    void flow_return_step(uint32_t dt_s);
    void water_step(uint32_t dt_s);
    void water_regime_step(float dt_s);
    void blocked_step(uint32_t dt_s, int8_t flag);
    bool probes_ok() const;
    bool water_regime_known() const;
    float water_ref_c() const;
    void learn_delay(float l_est, float w);
    void clamp_model();
    float pulse_estimate_s() const;
#ifndef SMART_THERMAL_NO_TEXT
    SMART_THERMAL_Err parse_model_line(const char* line, uint8_t* err_pos);
#endif

    /* ---- model (smart_thermal_model.cpp) ---- */
    bool ext_fresh() const;
    bool empty_night() const;
    float phi(float t) const;
    float te_eff() const;
    float delay_pred_min() const;
    float q_base(uint16_t off_min) const;
    float q_learn_prior() const;
    bool workday_at(uint16_t off_min) const;
    void kf_init(float t);
    void kf_step(float dt_s, float u_eff, float t_meas);
    void kf_measure_h(float h_meas);
    void simulate(uint16_t on_after_min, uint16_t horizon_min, float target, bool stop_at_peak,
                  sim_result* r) const;

    /* ---- learning and detection (smart_thermal_learn.cpp) ---- */
    void ring_push(uint32_t mono, float t);
    bool ring_slope(float* slope_c_h, float* t_max) const;
    bool ring_drop(float* drop, float* minutes) const;
    bool ring_rise(float* rise) const;
    bool ring_change(float* change) const;
    void detect(float dt_s, float t);
    bool learning_allowed() const;
    void learn(float dt_s, float t);
    void seg_reset();
    void seg_close();
    void seg_add(float dt_s, float t, uint8_t type, uint8_t virt);
    void events_on_command_change(uint8_t cmd);
    void events_step(float dt_s, float t);
    void ev_step(float dt_s, float t);
    void ev_radiators_step(float dt_s, float u, float t);
    void ev_finish();
    void profile_step();
    void sensor_step(float dt_s);
    void sensor_reset();
    void apply_param(float* val, float* w_acc, float est, float w, float w_max, float lo, float hi,
                     float step_abs);
    float conf_of(float w, float w_conf) const;
    float conf_total() const;
    void abort_learning();

    /* ---- members ---- */
    SMART_THERMAL_Config   _cfg;
    smart_thermal_schedule _sched;

    /* learned model */
    float  _k, _p, _tau, _l_mean, _l_dev, _tev;
    float  _w_k, _w_p, _w_tau, _w_l, _w_tev;
    float  _hcut, _w_hcut;  /* radiator charge meaning "radiators warm" */
    float  _tf_reg, _tr_reg; /* flow / return at steady state, learned with the probes (design §18.1) */
    int8_t _profile[SMART_THERMAL_PROFILE_SLOTS];

    /* observer [T, h, q] and covariance */
    bool  _kf_ok;
    float _xt, _xh, _xq;
    float _c00, _c01, _c02, _c11, _c12, _c22;
    float _q_slow;
    float _q_avg;           /* 10 min mean of q, used by the predictions only (design §4.5) */

    /* time */
    bool     _have_mono;
    uint32_t _last_mono;
    bool     _local_ok;
    uint8_t  _dow;
    uint16_t _mod;          /* minute of day */
    bool     _disc;         /* this step follows a time discontinuity */

    /* inputs */
    float    _t_ext;
    bool     _ext_seen;
    uint32_t _ext_age_s;
    uint32_t _tev_age_s;
    uint32_t _room_bad_s;
    float    _t_flow_live;
    float    _t_ret;
    float    _power_w;

    /* command and output */
    uint8_t  _out;
    uint8_t  _cmd;
    uint32_t _cmd_on_s;     /* seconds since the heating went on (0 when off) */
    uint32_t _cmd_off_s;    /* seconds since the heating went off (0 when on) */
    uint32_t _out_s;        /* seconds in the current output state */
    uint8_t  _state;
    uint8_t  _mode;
    float    _setpoint;
    float    _last_sched_sp;
    bool     _af_latched;

    /* overrides, vacation, force */
    uint8_t  _ovr_type;
    sp_link  _ovr_sp;
    uint32_t _ovr_rem_s;
    bool     _ovr_pending;  /* remaining time still to be computed from the local time */
    uint16_t _ovr_away_mod;
    sp_link  _ovr_ret;      /* day out: temperature from the return time, NAN = program */
    bool     _vac_on;
    uint32_t _vac_end;
    sp_link  _vac_sp;
    sp_link  _vac_ret;      /* temperature from the end of the vacation, NAN = program */
    uint32_t _force_rem_s;
    uint32_t _fault_s;

    /* radiator pulse and flow/return calibration */
    bool     _pulse_on;
    bool     _pulse_new;    /* first step after the request: its dt elapsed before it */
    uint32_t _pulse_s;
    float    _pulse_est_s;
    /* flow since the heating went on, for the end without a return regime (design §9.6) */
    float    _fr_min, _fr_max;  /* lowest flow, highest one after it */
    bool     _fr_armed;     /* the boiler heated the flow well above the return */
    bool     _fr_on;
    float    _fr_ret0;      /* return at the start of the calibration */
    float    _pulse_ret0;   /* return at the start of the pulse */
    /* probes (design §18) */
    float    _flow_ema, _ret_ema;  /* ~5 min means, steadiness test */
    float    _rg_flow;      /* candidate for a new steady flow (boiler set differently) */
    bool     _rg_seen;      /* _tf_reg confirmed by a measure, not only configured */
    float    _rg_s;         /* its steady time so far, over more heating cycles */
    bool     _lm_on;        /* boiler delay measured from the flow temperature */
    float    _lm_flow0;
    /* heat source blocked (input heat_blocked): learning hold during the block and after it */
    bool     _blk_hold;
    uint32_t _blk_after_s;  /* seconds since the end of the block */

    /* preheat latch and cached predictions */
    bool     _pre_latched;
    bool     _sp_reached;     /* the room reached setpoint - hyst_low with the current setpoint */
    float    _sp_reached_for; /* setpoint _sp_reached refers to */
    float    _pre_target;
    uint32_t _pre_rem_s;
    int16_t  _pre_in_min;
    float    _arrival;
    float    _peak;
    uint32_t _pred_age_s;

    /* sample ring (slope estimation) */
    static const uint8_t RING = 12;
    uint32_t _ring_m[RING];
    float    _ring_t[RING];
    uint8_t  _ring_n;
    uint8_t  _ring_head;

    /* window and anomaly detection */
    bool     _win_on;
    uint32_t _win_s, _win_cond_s, _win_rec_s, _win_block_s;
    /* end of a window (design §9.5): recovery, then a trial period in which a new fall reopens it */
    float    _win_ref, _win_min;   /* temperature before the window, lowest one since */
    float    _win_top;             /* trial: highest temperature, less the normal cooling */
    uint32_t _win_trial_s;         /* trial time left */
    bool     _win_again;           /* reopened during the trial: no quick end any more */
    bool     _anom_on;
    uint32_t _anom_cond_s, _anom_quiet_s, _hold_s;
    float    _anom_int;

    /* learning state */
    segment  _seg;
    cold_event _ev;
    float    _evh[EV_N];    /* virtual radiators: charge for each tau_rad candidate, always simulated */
    uint32_t _evh_s;        /* seconds of continuous simulation (initial charge forgotten after ~5 h) */
    bool     _l_on;
    bool     _l_empty;
    float    _l_ts, _l_hs, _l_h0;
    uint32_t _l_s;
    uint8_t  _l_hits;
    float    _prof_acc;
    uint16_t _prof_n;
    uint8_t  _prof_hour;

    /* room sensor check (design §11.1) */
    uint8_t  _sc_phase;     /* 0 waiting, 1 early window, 2 between, 3 late window, 4 done or refused */
    uint8_t  _sc_n;         /* nights in the mean */
    float    _sc_t0, _sc_int;   /* start temperature and ∫(T - Te) dt of the window */
    float    _sc_early;     /* loss rate of the early window, 1/h */
    float    _sc_ratio;
};

#endif /* SMART_THERMAL_ROOM_H */
