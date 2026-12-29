/**
 * @file smart_thermal_types.h
 * @brief Shared types, enums and constants of the SmartThermal library.
 *
 * Framework-agnostic: only C headers, no Arduino or ESP-IDF API.
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#ifndef SMART_THERMAL_TYPES_H
#define SMART_THERMAL_TYPES_H

#include <stdint.h>
#include <stddef.h>
#include <math.h>

#if !defined(ARDUINO) && !defined(ESP_PLATFORM) && !defined(SMART_THERMAL_NATIVE)
  #error "SmartThermal core: unsupported platform (expected ARDUINO, ESP_PLATFORM or SMART_THERMAL_NATIVE)"
#endif

/* ------------------------------------------------------------------------- */
/* Limits                                                                     */
/* ------------------------------------------------------------------------- */

#define SMART_THERMAL_MAX_LEVELS        8     /**< named temperature levels */
#define SMART_THERMAL_MAX_POINTS        10    /**< switch points per day */
#define SMART_THERMAL_NAME_LEN          12    /**< level name buffer, 11 chars + '\0' */
#define SMART_THERMAL_LEVEL_OFF         0xFF  /**< reserved level: off (antifreeze only) */
#define SMART_THERMAL_TEMP_MIN_C        5.0f  /**< lowest level temperature */
#define SMART_THERMAL_TEMP_MAX_C        30.0f /**< highest level temperature */
#define SMART_THERMAL_MINUTES_PER_DAY   1440U
#define SMART_THERMAL_MINUTES_PER_WEEK  static_cast<uint32_t>(10080)
#define SMART_THERMAL_PROFILE_SLOTS     24    /**< hourly internal-gain profile */
#define SMART_THERMAL_HOUSE_TAU_MIN_H   2.0f  /**< lowest house time constant 1/k that can be learned (h) */
#define SMART_THERMAL_HOUSE_TAU_LOW_H   8.0f  /**< a learned 1/k below this is not plausible: check the sensor (h) */
#define SMART_THERMAL_POWER_MAX_C_H     20.0f /**< largest plausible radiator power P (°C/h): a fast room needs a large P */

#define SMART_THERMAL_PROGRAM_MAGIC     0x5350U /* "SP" */
#define SMART_THERMAL_PROGRAM_VERSION   2U    /**< 2: level flags */

/* Portable binary exports (little endian, field by field, same bytes on every MCU):
 * "ST" + format + type ('M' model / 'P' program) + payload + CRC-16. */
#define SMART_THERMAL_BIN_FORMAT        2U    /**< written; format 1 (development builds before 0.1.0) is still read */
#define SMART_THERMAL_MODEL_BIN_SIZE    90U   /**< exact size of a model export (format 1: 82) */
#define SMART_THERMAL_PROGRAM_BIN_MAX   344U  /**< largest program export (format 1: 336) */

/* Day-of-week convention: 0 = Monday ... 6 = Sunday. */
enum SMART_THERMAL_Dow {
    SMART_THERMAL_MON = 0,
    SMART_THERMAL_TUE = 1,
    SMART_THERMAL_WED = 2,
    SMART_THERMAL_THU = 3,
    SMART_THERMAL_FRI = 4,
    SMART_THERMAL_SAT = 5,
    SMART_THERMAL_SUN = 6
};

/* Day masks: bit n = day n (bit 0 = Monday). */
#define SMART_THERMAL_DAY_BIT(d)   (static_cast<uint8_t>(1U << (d)))
#define SMART_THERMAL_WEEKDAYS     0x1FU   /**< Monday..Friday */
#define SMART_THERMAL_WEEKEND      0x60U   /**< Saturday, Sunday */
#define SMART_THERMAL_ALL_DAYS     0x7FU

/* ------------------------------------------------------------------------- */
/* Time                                                                       */
/* ------------------------------------------------------------------------- */

#define SMART_THERMAL_TIME_MONO_OK   0x01U  /**< mono_s is meaningful */
#define SMART_THERMAL_TIME_LOCAL_OK  0x02U  /**< dow / minute_of_day are meaningful */

/**
 * Time as seen by the library. Only differences of mono_s are used, so any epoch
 * works (Arduino 1970/2000, ESP-IDF 1970, 32 or 64 bit time_t truncated to 32 bit).
 * Prefer UTC seconds: a DST change then is not a discontinuity.
 */
typedef struct {
    uint32_t mono_s;         /**< seconds advancing continuously (UTC from NTP, TimeLib now()) */
    uint16_t minute_of_day;  /**< local time 0..1439 (time zone and DST applied) */
    uint8_t  dow;            /**< local day 0 = Monday ... 6 = Sunday */
    uint8_t  flags;          /**< SMART_THERMAL_TIME_MONO_OK | SMART_THERMAL_TIME_LOCAL_OK */
} SMART_THERMAL_Time;

/* ------------------------------------------------------------------------- */
/* Inputs                                                                     */
/* ------------------------------------------------------------------------- */

#define SMART_THERMAL_HEAT_UNKNOWN  (-1)

/** Inputs of one control step (one call per minute is the reference rate). */
typedef struct {
    SMART_THERMAL_Time time;
    float  t_room;        /**< room temperature °C, NAN when not valid */
    float  t_ext;         /**< outdoor temperature °C, NAN when not available */
    int8_t heat_actual;   /**< real heating state 1/0 during the last interval, -1 = unknown */
    float  t_flow;        /**< measured flow temperature °C, NAN = use config t_flow_c */
    float  heat_power_w;  /**< measured hydraulic power W (flow, return, flow rate), NAN = n/a */
    float  t_return;      /**< measured return temperature °C, NAN = n/a */
    int8_t heat_blocked;  /**< 1 = the boiler gives no heat to the radiators this minute (DHW
                               priority, lockout...), 0 = no, -1 = unknown. Learning only. */
} SMART_THERMAL_Inputs;

/* ------------------------------------------------------------------------- */
/* Enums                                                                      */
/* ------------------------------------------------------------------------- */

enum SMART_THERMAL_State {
    SMART_THERMAL_STATE_IDLE = 0,      /**< off, nothing to do */
    SMART_THERMAL_STATE_PREHEAT,       /**< on, reaching the next period in time */
    SMART_THERMAL_STATE_HEATING,       /**< on, regulating the current setpoint */
    SMART_THERMAL_STATE_COASTING,      /**< off, using the residual heat of the radiators */
    SMART_THERMAL_STATE_WINDOW,        /**< off, open window detected */
    SMART_THERMAL_STATE_ANTIFREEZE,    /**< on, below the antifreeze threshold */
    SMART_THERMAL_STATE_FORCED,        /**< on, forced by force_on_for() */
    SMART_THERMAL_STATE_FAULT,         /**< room sensor fault, fault_mode applied */
    SMART_THERMAL_STATE_PULSE          /**< on, short pulse to warm the radiators up */
};

enum SMART_THERMAL_Mode {
    SMART_THERMAL_MODE_FULL = 0,       /**< room + outdoor temperature, model trusted */
    SMART_THERMAL_MODE_INDOOR_ONLY,    /**< no outdoor temperature: virtual outdoor estimate */
    SMART_THERMAL_MODE_BASIC,          /**< model not trusted yet: thermostat + fixed preheat */
    SMART_THERMAL_MODE_NO_SCHEDULE,    /**< local time unknown: regulate the last setpoint */
    SMART_THERMAL_MODE_FAULT           /**< room temperature missing */
};

enum SMART_THERMAL_Err {
    SMART_THERMAL_OK = 0,
    SMART_THERMAL_ERR_LEVEL,           /**< unknown or invalid level */
    SMART_THERMAL_ERR_TEMP_RANGE,      /**< temperature outside 5..30 °C */
    SMART_THERMAL_ERR_ORDER,           /**< duplicated minute in a day */
    SMART_THERMAL_ERR_COUNT,           /**< too many levels or points */
    SMART_THERMAL_ERR_CRC,             /**< checksum mismatch */
    SMART_THERMAL_ERR_VERSION,         /**< wrong magic or version */
    SMART_THERMAL_ERR_SYNTAX,          /**< text line not understood */
    SMART_THERMAL_ERR_ARG              /**< invalid argument */
};

enum SMART_THERMAL_FaultMode {
    SMART_THERMAL_FAULT_OFF = 0,       /**< output off while the room sensor is missing */
    SMART_THERMAL_FAULT_DUTY           /**< fixed duty cycle (blind antifreeze) */
};

/** Room sensor check from the night cooling curves (get_sensor_check(), design §11.1). */
enum SMART_THERMAL_SensorCheck {
    SMART_THERMAL_SENSOR_UNKNOWN = 0,  /**< not enough nights yet */
    SMART_THERMAL_SENSOR_OK,           /**< the reading follows the whole room */
    SMART_THERMAL_SENSOR_SUSPECT       /**< it follows the air or a light part of the room: check
                                            its position (or the room really is very light) */
};

/** When a preheat ends before the change time (config preheat_end_mode, design §6.2, §9.1). */
enum SMART_THERMAL_PreheatEnd {
    SMART_THERMAL_PREHEAT_END_CONTINUOUS = 0, /**< residual heat also enough for the new setpoint:
                                                   no boiler pause at the start of the period */
    SMART_THERMAL_PREHEAT_END_EARLY           /**< residual heat enough for setpoint - arrival margin:
                                                   earliest stop, the boiler may restart at the change */
};

enum SMART_THERMAL_OverrideType {
    SMART_THERMAL_OVERRIDE_NONE = 0,
    SMART_THERMAL_OVERRIDE_UNTIL_NEXT, /**< until the next switch point of the program */
    SMART_THERMAL_OVERRIDE_FOR,        /**< for N minutes */
    SMART_THERMAL_OVERRIDE_MANUAL,     /**< until cleared */
    SMART_THERMAL_OVERRIDE_AWAY        /**< day out, program resumes at the return time */
};

/* ------------------------------------------------------------------------- */
/* Weekly program                                                             */
/* ------------------------------------------------------------------------- */

typedef struct {
    char    name[SMART_THERMAL_NAME_LEN];  /**< no spaces, '\0' terminated */
    int16_t temp_dc;                        /**< tenths of °C */
    uint8_t flags;                          /**< SMART_THERMAL_LEVEL_NOPRE ... */
} SMART_THERMAL_Level;

/** Level flag: a change toward this level is never preheated (design §18.6). */
#define SMART_THERMAL_LEVEL_NOPRE 0x01U

typedef struct {
    uint16_t minute;   /**< 0..1439 local */
    uint8_t  level;    /**< level index or SMART_THERMAL_LEVEL_OFF */
} SMART_THERMAL_Switch;

typedef struct {
    uint8_t              count;
    SMART_THERMAL_Switch pts[SMART_THERMAL_MAX_POINTS];  /**< sorted by minute */
} SMART_THERMAL_Day;

/** Whole program: levels + 7 days, with magic, version and a field-wise CRC. */
typedef struct {
    uint16_t            magic;
    uint16_t            version;
    uint8_t             level_count;
    SMART_THERMAL_Level levels[SMART_THERMAL_MAX_LEVELS];
    SMART_THERMAL_Day   days[7];
    uint16_t            crc;
} SMART_THERMAL_Program;

/** Next change of the effective setpoint. */
typedef struct {
    uint16_t in_min;     /**< minutes from the last update */
    float    temp_c;     /**< setpoint after the change */
    uint8_t  level;      /**< program level after the change (SMART_THERMAL_LEVEL_OFF if none) */
} SMART_THERMAL_Change;

/** Active override, as reported by get_override_info(). */
typedef struct {
    uint8_t  type;          /**< SMART_THERMAL_OverrideType */
    float    temp_c;        /**< override temperature (NAN = antifreeze only) */
    uint16_t remaining_min; /**< 0xFFFF = until cleared or until the next switch point */
    float    return_temp_c; /**< day out: temperature from the return time, NAN = program */
    uint8_t  level;         /**< program level of temp_c, SMART_THERMAL_LEVEL_OFF = a temperature */
    uint8_t  return_level;  /**< program level of return_temp_c, SMART_THERMAL_LEVEL_OFF = none */
} SMART_THERMAL_OverrideInfo;

/**
 * Temperature or program level for overrides, day out and vacation (design §8). Built
 * implicitly from a temperature in °C (NAN = antifreeze; for a return temperature NAN =
 * the program) or from a level name ("OFF" = antifreeze). A level stays linked: if its
 * temperature changes, the override follows. The name is read during the call only.
 */
struct SMART_THERMAL_Setpoint {
    float       temp_c;
    const char* level;
    SMART_THERMAL_Setpoint(float t) : temp_c(t), level(NULL) {}
    SMART_THERMAL_Setpoint(const char* name) : temp_c(NAN), level(name) {}
};

/* ------------------------------------------------------------------------- */
/* Configuration                                                              */
/* ------------------------------------------------------------------------- */

typedef struct {
    float    arrival_margin_c;     /**< target at the start of a period: setpoint - margin */
    uint16_t max_preheat_min;      /**< preheat horizon, 0 = disabled (24 h safety cap) */
    float    hyst_low_c;           /**< ON below setpoint - hyst_low */
    float    hyst_high_c;          /**< OFF when the predicted peak reaches setpoint + hyst_high */
    uint16_t min_on_s;             /**< minimum ON time, 0 = disabled */
    uint16_t min_off_s;            /**< minimum OFF time, 0 = disabled */
    float    antifreeze_c;         /**< global floor */
    uint8_t  end_coast_enable;     /**< stop early before a downward change */
    float    end_margin_c;         /**< allowed drop at the end of a period */
    uint16_t short_guard_min;      /**< no short ON before a downward change, 0 = auto (L + tau) */
    float    short_tol_c;          /**< ... while the room is within setpoint - tol */
    uint8_t  window_enable;
    float    window_slope_c_h;     /**< slope below the model that means "window open" */
    float    window_drop_c;        /**< minimum absolute drop */
    uint16_t window_timeout_min;
    uint16_t anomaly_hold_min_min; /**< learning hold after an anomaly, mild event */
    uint16_t anomaly_hold_max_min; /**< learning hold after an anomaly, severe event */
    uint8_t  workday_mask;         /**< days whose internal-gain profile is learned and used */
    uint16_t ext_stale_min;        /**< outdoor value older than this -> INDOOR_ONLY */
    uint16_t room_fault_min;       /**< room value missing longer than this -> FAULT */
    uint8_t  fault_mode;           /**< SMART_THERMAL_FaultMode */
    uint16_t fault_on_min;
    uint16_t fault_period_min;
    float    fallback_setpoint_c;  /**< NO_SCHEDULE before any valid local time */
    uint16_t basic_preheat_min;    /**< fixed preheat in BASIC mode */
    float    t_flow_c;             /**< nominal flow temperature, 0 = unknown (optional) */
    float    gain_profile_weight;  /**< weight of the learned internal gains in predictions */
    uint8_t  learning_enable;
    uint8_t  conf_min;             /**< model confidence (%) required to leave BASIC */
    float    force_max_c;          /**< forced ON stops above this, 0 = disabled */
    uint16_t return_hold_min;      /**< override at the return temperature after a vacation or day out (1..240) */
    float    heat_power_on_w;      /**< measured power above this means "heating active" */
    uint16_t night_start_min;      /**< empty-house night window start (no sun, no people) */
    uint16_t night_end_min;        /**< empty-house night window end */
    float    pulse_dt_c;           /**< radiator pulse ends when flow - return drops below this */
    uint16_t pulse_timeout_min;    /**< radiator pulse safety timeout */
    float    init_pulse_hcut;      /**< initial radiator charge that means "radiators warm" */
    float    init_house_tau_h;     /**< initial 1/k */
    float    init_power_c_h;       /**< initial P */
    float    init_tau_rad_min;     /**< initial radiator time constant */
    float    init_delay_min;       /**< initial boiler delay */
    uint8_t  preheat_end_mode;     /**< SMART_THERMAL_PreheatEnd (not used in BASIC mode) */
} SMART_THERMAL_Config;

/** Callback used by print_program(): receives one '\0' terminated line, no newline. */
typedef void (*SMART_THERMAL_WriteFn)(const char* line);

/* ------------------------------------------------------------------------- */
/* Free helpers                                                               */
/* ------------------------------------------------------------------------- */

/**
 * Build a SMART_THERMAL_Time.
 * @param wday_sunday0 day of week with 0 = Sunday (tm_wday). TimeLib users pass weekday() - 1.
 */
SMART_THERMAL_Time smart_thermal_make_time(uint32_t mono_s, uint8_t wday_sunday0,
                                           uint8_t hour, uint8_t minute);

/** Fill a configuration with the library defaults. */
void smart_thermal_default_config(SMART_THERMAL_Config* cfg);

/** Zero a program and set magic and version: fill it, then seal it. */
void smart_thermal_program_init(SMART_THERMAL_Program* p);

/** Compute and store the CRC of a program filled by hand. */
void smart_thermal_program_seal(SMART_THERMAL_Program* p);

/** Inputs with every optional field set to "not available". */
SMART_THERMAL_Inputs smart_thermal_make_inputs(const SMART_THERMAL_Time& time,
                                               float t_room, float t_ext);

#endif /* SMART_THERMAL_TYPES_H */
