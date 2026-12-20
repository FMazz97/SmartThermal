/**
 * @file smart_thermal_schedule.h
 * @brief Weekly program: named levels and up to 10 switch points per day.
 *
 * A switch point "from hh:mm level X" is valid until the next point, also across
 * midnight and across the end of the week (Sunday -> Monday).
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#ifndef SMART_THERMAL_SCHEDULE_H
#define SMART_THERMAL_SCHEDULE_H

#include "smart_thermal_types.h"

class smart_thermal_schedule {
  public:
    smart_thermal_schedule();

    /** Remove every level and every switch point. */
    void clear();

    /* ---- levels ---- */

    /** Add a level. @return its index, or -1 (bad name, duplicate, range, full). */
    int8_t add_level(const char* name, float temp_c);
    /** Rename and/or change a level. Passing name NULL keeps the current name. */
    bool set_level(uint8_t idx, const char* name, float temp_c);
    bool get_level(uint8_t idx, char* name_out, float* temp_out) const;
    /** Level flags (SMART_THERMAL_LEVEL_NOPRE). @return false on a bad index. */
    bool set_level_flags(uint8_t idx, uint8_t flags);
    /** Flags of a level, 0 for OFF or an invalid index. */
    uint8_t get_level_flags(uint8_t idx) const;
    uint8_t get_level_count() const;
    /** Index of a level by name (case insensitive), -1 if missing. */
    int8_t find_level(const char* name) const;
    /** Name of a level, "OFF" for SMART_THERMAL_LEVEL_OFF, "" for an invalid index. */
    const char* get_level_name(uint8_t idx) const;
    /** Temperature of a level; SMART_THERMAL_LEVEL_OFF returns NAN (antifreeze only). */
    float get_level_temp(uint8_t idx) const;

    /* ---- days ---- */

    /** Replace a day. Points are sorted; duplicated minutes or unknown levels fail. */
    bool set_day(uint8_t dow, const SMART_THERMAL_Switch* pts, uint8_t n);
    /** Copy a day into pts_out (up to max). @return number of points of the day. */
    uint8_t get_day(uint8_t dow, SMART_THERMAL_Switch* pts_out, uint8_t max) const;
    /** Copy one day onto every day of a mask (bit 0 = Monday). */
    bool copy_day(uint8_t from_dow, uint8_t to_mask);
    bool clear_day(uint8_t dow);

    /* ---- whole program ---- */

    SMART_THERMAL_Err set_program(const SMART_THERMAL_Program* p);
    void get_program(SMART_THERMAL_Program* p) const;

    /** Portable bytes (little endian, same on every MCU), at most SMART_THERMAL_PROGRAM_BIN_MAX. */
    size_t export_bin(uint8_t* buf, size_t size) const;
    SMART_THERMAL_Err import_bin(const uint8_t* buf, size_t len);

    /* ---- queries ---- */

    /** Level active at a minute of the week (dow * 1440 + minute). OFF when empty. */
    uint8_t get_level_at(uint16_t minute_of_week) const;
    /**
     * Minutes from minute_of_week to the next switch point (strictly after it),
     * 1..10080. @return false when the program has no switch point.
     */
    bool get_next_point(uint16_t minute_of_week, uint16_t* delta_min) const;

#ifndef SMART_THERMAL_NO_TEXT
    /* ---- text format (see docs/design.md §7.3) ---- */

    /**
     * Apply one text line: "L <name> <temp>" or "D <days> hh:mm=<level> ..." or
     * "D <days> -". Empty lines and lines starting with '#' are accepted and ignored.
     * The line is atomic: on error nothing changes and err_pos (optional) receives the
     * column of the offending character.
     */
    SMART_THERMAL_Err parse_line(const char* line, uint8_t* err_pos);
    /** Print the whole program in the same format, one line per call of write. */
    void print_program(SMART_THERMAL_WriteFn write) const;
#endif

  private:
    bool valid_name(const char* name, int8_t ignore_idx) const;
    bool validate_day(SMART_THERMAL_Day* day, uint8_t level_count) const;

    SMART_THERMAL_Level _levels[SMART_THERMAL_MAX_LEVELS];
    uint8_t             _level_count;
    SMART_THERMAL_Day   _days[7];
};

#endif /* SMART_THERMAL_SCHEDULE_H */
