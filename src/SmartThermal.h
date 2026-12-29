/**
 * @file SmartThermal.h
 * @brief Arduino facade (camelCase) of the SmartThermal core. Forwarding only.
 *
 * Predictive room heating controller for on/off radiator systems: weekly schedule,
 * self-learning thermal model, optimal preheat start and early stop against radiator
 * overshoot. See docs/design.md.
 *
 * Copyright (c) 2026 FMazz97 - MIT License
 */
#ifndef SMART_THERMAL_H
#define SMART_THERMAL_H

#include "core/smart_thermal_room.h"

class SmartThermal {
  private:
    smart_thermal_room _core;

  public:
    SmartThermal() {}

    void begin(const SMART_THERMAL_Config* cfg = NULL) { _core.begin(cfg); }
    void setConfig(const SMART_THERMAL_Config& cfg) { _core.set_config(cfg); }
    void getConfig(SMART_THERMAL_Config* cfg) const { _core.get_config(cfg); }

    uint8_t update(const SMART_THERMAL_Inputs& in) { return _core.update(in); }
    uint8_t update(const SMART_THERMAL_Time& time, float tRoom, float tExt) {
        return _core.update(time, tRoom, tExt);
    }

    /* weekly program */
    int8_t addLevel(const char* name, float tempC) { return _core.add_level(name, tempC); }
    bool setLevel(uint8_t idx, const char* name, float tempC) { return _core.set_level(idx, name, tempC); }
    bool getLevel(uint8_t idx, char* nameOut, float* tempOut) const {
        return _core.get_level(idx, nameOut, tempOut);
    }
    uint8_t getLevelCount() const { return _core.get_level_count(); }
    bool setLevelFlags(uint8_t idx, uint8_t flags) { return _core.set_level_flags(idx, flags); }
    uint8_t getLevelFlags(uint8_t idx) const { return _core.get_level_flags(idx); }
    int8_t findLevel(const char* name) const { return _core.find_level(name); }
    bool setDay(uint8_t dow, const SMART_THERMAL_Switch* pts, uint8_t n) { return _core.set_day(dow, pts, n); }
    uint8_t getDay(uint8_t dow, SMART_THERMAL_Switch* ptsOut, uint8_t max) const {
        return _core.get_day(dow, ptsOut, max);
    }
    bool copyDay(uint8_t fromDow, uint8_t toMask) { return _core.copy_day(fromDow, toMask); }
    bool clearDay(uint8_t dow) { return _core.clear_day(dow); }
    SMART_THERMAL_Err setProgram(const SMART_THERMAL_Program* p) { return _core.set_program(p); }
    void getProgram(SMART_THERMAL_Program* p) const { _core.get_program(p); }
    float getSetpointAt(uint8_t dow, uint16_t minute) const { return _core.get_setpoint_at(dow, minute); }
    size_t exportProgramBin(uint8_t* buf, size_t size) const { return _core.export_program_bin(buf, size); }
    SMART_THERMAL_Err importProgramBin(const uint8_t* buf, size_t len) {
        return _core.import_program_bin(buf, len);
    }
#ifndef SMART_THERMAL_NO_TEXT
    SMART_THERMAL_Err parseLine(const char* line, uint8_t* errPos = NULL) {
        return _core.parse_line(line, errPos);
    }
    void printProgram(SMART_THERMAL_WriteFn write) const { _core.print_program(write); }
    void printModel(SMART_THERMAL_WriteFn write) const { _core.print_model(write); }
#endif

    /* overrides, vacation, force */
    bool setOverrideUntilNext(SMART_THERMAL_Setpoint sp) { return _core.set_override_until_next(sp); }
    bool setOverrideFor(SMART_THERMAL_Setpoint sp, uint16_t minutes) { return _core.set_override_for(sp, minutes); }
    bool setOverrideManual(SMART_THERMAL_Setpoint sp) { return _core.set_override_manual(sp); }
    bool setAwayUntil(uint8_t hour, uint8_t minute, SMART_THERMAL_Setpoint sp,
                      SMART_THERMAL_Setpoint returnSp = SMART_THERMAL_Setpoint(NAN)) {
        return _core.set_away_until(hour, minute, sp, returnSp);
    }
    void clearOverride() { _core.clear_override(); }
    void getOverrideInfo(SMART_THERMAL_OverrideInfo* info) const { _core.get_override_info(info); }
    bool setVacation(uint32_t endMonoS, SMART_THERMAL_Setpoint sp,
                     SMART_THERMAL_Setpoint returnSp = SMART_THERMAL_Setpoint(NAN)) {
        return _core.set_vacation(endMonoS, sp, returnSp);
    }
    void clearVacation() { _core.clear_vacation(); }
    bool getVacation(uint32_t* endMonoS, float* tempC, float* returnTempC = NULL, uint8_t* level = NULL,
                     uint8_t* returnLevel = NULL) const {
        return _core.get_vacation(endMonoS, tempC, returnTempC, level, returnLevel);
    }
    void forceOnFor(uint16_t minutes) { _core.force_on_for(minutes); }
    void clearForce() { _core.clear_force(); }
    uint16_t getForceRemainingMin() const { return _core.get_force_remaining_min(); }
    void heatRadiators() { _core.heat_radiators(); }
    void clearHeatRadiators() { _core.clear_heat_radiators(); }
    bool isHeatingRadiators() const { return _core.is_heating_radiators(); }
    uint16_t getPulseRemainingMin() const { return _core.get_pulse_remaining_min(); }

    /* persistence */
    size_t exportModelBin(uint8_t* buf, size_t size) const { return _core.export_model_bin(buf, size); }
    SMART_THERMAL_Err importModelBin(const uint8_t* buf, size_t len) { return _core.import_model_bin(buf, len); }
    void resetLearning() { _core.reset_learning(); }

    /* diagnostics */
    uint8_t getOutput() const { return _core.get_output(); }
    uint8_t getState() const { return _core.get_state(); }
    uint8_t getMode() const { return _core.get_mode(); }
    float getSetpoint() const { return _core.get_setpoint(); }
    float getRoomTemp() const { return _core.get_room_temp(); }
    const char* getActiveLevelName() const { return _core.get_active_level_name(); }
    bool getNextChange(SMART_THERMAL_Change* out) const { return _core.get_next_change(out); }
    int16_t getPreheatStartInMin() const { return _core.get_preheat_start_in_min(); }
    float getPredictedArrivalTemp() const { return _core.get_predicted_arrival_temp(); }
    float getPredictedPeak() const { return _core.get_predicted_peak(); }
    float getPredictedOvershoot() const { return _core.get_predicted_overshoot(); }
    float getVirtualTExt() const { return _core.get_virtual_t_ext(); }
    float getHouseTimeConstantH() const { return _core.get_house_time_constant_h(); }
    float getHeatingPower() const { return _core.get_heating_power(); }
    float getRadiatorTimeConstantMin() const { return _core.get_radiator_time_constant_min(); }
    float getBoilerDelayMin() const { return _core.get_boiler_delay_min(); }
    float getRadiatorCharge() const { return _core.get_radiator_charge(); }
    float getInternalGain() const { return _core.get_internal_gain(); }
    uint8_t getModelConfidence() const { return _core.get_model_confidence(); }
    bool isWindowOpen() const { return _core.is_window_open(); }
    bool isAnomaly() const { return _core.is_anomaly(); }
    float getHeatPowerW() const { return _core.get_heat_power_w(); }
    float getRadiatorWarmCharge() const { return _core.get_radiator_warm_charge(); }
    float getFlowRegime() const { return _core.get_flow_regime_c(); }
    float getReturnRegime() const { return _core.get_return_regime_c(); }
    uint8_t getSensorCheck() const { return _core.get_sensor_check(); }
    float getSensorRatio() const { return _core.get_sensor_ratio(); }
    bool isHouseEmpty() const { return _core.is_house_empty(); }

    /* helpers (camelCase wrappers of the free functions) */
    static SMART_THERMAL_Time makeTime(uint32_t monoS, uint8_t wdaySunday0, uint8_t hour, uint8_t minute) {
        return smart_thermal_make_time(monoS, wdaySunday0, hour, minute);
    }
    static SMART_THERMAL_Inputs makeInputs(const SMART_THERMAL_Time& time, float tRoom, float tExt) {
        return smart_thermal_make_inputs(time, tRoom, tExt);
    }
    static void defaultConfig(SMART_THERMAL_Config* cfg) { smart_thermal_default_config(cfg); }
    static void programInit(SMART_THERMAL_Program* p) { smart_thermal_program_init(p); }
    static void programSeal(SMART_THERMAL_Program* p) { smart_thermal_program_seal(p); }
};

#endif /* SMART_THERMAL_H */
