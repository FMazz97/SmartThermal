/*
 * SmartThermal - SimulatedRoom
 *
 * Runs the controller against a simulated room, with accelerated time (one simulated
 * minute per loop), so it works on any board without sensors. The simulated house has
 * parameters different from the library defaults: watch the model learn them
 * (house time constant, radiator power and inertia, boiler delay) and the preheat
 * reaching the comfort periods on time.
 *
 * In a real project: replace the simulation with the DS18B20 readings, the NTP clock
 * and a relay driven by the value returned by update().
 */
#include <Arduino.h>
#include <SmartThermal.h>

#ifndef SIM_MS_PER_MINUTE
#define SIM_MS_PER_MINUTE 20   // real milliseconds per simulated minute
#endif

SmartThermal room;

/* ---- simulated house (unknown to the controller) ---- */
static float simT = 18.0f;          // room temperature
static float simH = 0.0f;           // radiator charge
static float simOnMin = 0.0f;       // minutes since heating ON
static const float SIM_K = 1.0f / 18.0f, SIM_P = 3.2f, SIM_TAU = 35.0f, SIM_DELAY = 4.0f;

static float outdoorTemp(uint32_t minuteAbs) {
  float hour = static_cast<float>(minuteAbs % 1440UL) / 60.0f;
  return 5.0f + 4.0f * sin(2.0f * PI * (hour - 12.0f) / 24.0f);
}

static void simStep(uint8_t heat, float te) {
  simOnMin = heat ? simOnMin + 1.0f : 0.0f;
  float u = (heat && simOnMin >= SIM_DELAY) ? 1.0f : 0.0f;
  float a = exp(-1.0f / SIM_TAU);
  float h1 = u + (simH - u) * a;
  simT += (1.0f / 60.0f) * (-SIM_K * (simT - te) + SIM_P * 0.5f * (simH + h1));
  simH = h1;
}

static void printLine(const char* line) {
  Serial.println(line);
}

static const char* const PROGRAM[] = {
  "L Comfort 21.0",
  "L Eco 17.0",
  "L Night 18.0",
  "D Mon-Fri 06:30=Comfort 08:30=Eco 17:30=Comfort 22:30=Night",
  "D Sat-Sun 08:00=Comfort 23:00=Night",
};

static uint32_t minuteAbs = 0;   // simulated minutes since Monday 00:00
static uint8_t heat = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial) {
  }
  room.begin();
  for (uint8_t i = 0; i < sizeof(PROGRAM) / sizeof(PROGRAM[0]); i++) {
    uint8_t col = 0;
    if (room.parseLine(PROGRAM[i], &col) != SMART_THERMAL_OK) {
      Serial.print(F("program error at column "));
      Serial.println(col);
    }
  }
  Serial.println(F("SmartThermal simulated room. Program:"));
  room.printProgram(printLine);
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last < SIM_MS_PER_MINUTE) return;
  last = millis();

  float te = outdoorTemp(minuteAbs);
  simStep(heat, te);
  float meas = floor(simT / 0.0625f + 0.5f) * 0.0625f;   // DS18B20 resolution

  SMART_THERMAL_Time t;
  t.mono_s = 1000000UL + minuteAbs * 60UL;
  t.dow = static_cast<uint8_t>((minuteAbs / 1440UL) % 7UL);   // 0 = Monday
  t.minute_of_day = static_cast<uint16_t>(minuteAbs % 1440UL);
  t.flags = SMART_THERMAL_TIME_MONO_OK | SMART_THERMAL_TIME_LOCAL_OK;
  heat = room.update(t, meas, te);

  if (minuteAbs % 30UL == 0UL) {
    char hhmm[20];
    snprintf(hhmm, sizeof(hhmm), "d%lu %02u:%02u", static_cast<unsigned long>(minuteAbs / 1440UL),
             static_cast<unsigned>(t.minute_of_day / 60U), static_cast<unsigned>(t.minute_of_day % 60U));
    Serial.print(hhmm);
    Serial.print(F(" T "));
    Serial.print(meas, 2);
    Serial.print(F(" Te "));
    Serial.print(te, 1);
    Serial.print(F(" SP "));
    Serial.print(room.getSetpoint(), 1);
    Serial.print(F(" "));
    Serial.print(room.getActiveLevelName());
    Serial.print(F(" out "));
    Serial.print(heat);
    Serial.print(F(" state "));
    Serial.print(room.getState());
    Serial.print(F(" preheat in "));
    Serial.print(room.getPreheatStartInMin());
    Serial.print(F(" | 1/k "));
    Serial.print(room.getHouseTimeConstantH(), 1);
    Serial.print(F("h P "));
    Serial.print(room.getHeatingPower(), 2);
    Serial.print(F(" tau "));
    Serial.print(room.getRadiatorTimeConstantMin(), 1);
    Serial.print(F(" L "));
    Serial.print(room.getBoilerDelayMin(), 1);
    Serial.print(F(" conf "));
    Serial.print(room.getModelConfidence());
    Serial.println(F("%"));
  }
  minuteAbs++;
}
