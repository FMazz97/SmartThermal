/*
 * SmartThermal - Benchmark
 *
 * Runs the library on this board against a simulated house at full speed (no sensors
 * needed) and reports, once per simulated hour, the CPU time of update() and the lowest
 * free memory, together with the room and the learned model. The run lasts 28 + 2
 * simulated days: about 30-60 minutes on an Arduino Mega, a few minutes on an ESP32.
 *
 * Output at 115200 baud: CSV rows, plus comment lines starting with '#' ("#cols:" names
 * the columns). Record it with scripts/serial_csv_logger.py (options "columns from the
 * device" and "record on connect"), or copy it from the Serial Monitor.
 * The same scenario runs on the PC (test/native/bench_main.cpp) to compare the results.
 *
 * Free memory: AVR = lowest free RAM between heap and stack (stack painting),
 * ESP32 = lowest free stack of the loop task, ESP8266 = free stack of the continuation.
 */
#include <Arduino.h>
#include <SmartThermal.h>

#include "bench_sim.h"

static smart_thermal_room room;  // core class: the benchmark uses the native API
static bench_ctx bench;

static uint32_t nowUs() {
  return micros();
}

#if defined(__AVR__)
extern uint8_t __heap_start;
extern void* __brkval;
#endif

// The .ino preprocessor declares every function of the sketch: keep the platform
// #if inside the bodies, not around whole functions.

// AVR: fill the free RAM (between heap and the current stack) with a known pattern.
static void paintStack() {
#if defined(__AVR__)
  uint8_t* p = (__brkval != NULL) ? static_cast<uint8_t*>(__brkval) : &__heap_start;
  uint8_t* sp = reinterpret_cast<uint8_t*>(SP);
  while (p < sp - 32) *p++ = 0xA5;  // keep a margin under this function's frame
#endif
}

// Lowest free memory so far (bytes), -1 when unknown.
static int32_t freeMem() {
#if defined(__AVR__)
  // bytes never touched by the stack since paintStack()
  uint8_t* p = (__brkval != NULL) ? static_cast<uint8_t*>(__brkval) : &__heap_start;
  uint8_t* sp = reinterpret_cast<uint8_t*>(SP);
  int32_t n = 0;
  while (p < sp && *p == 0xA5) {
    p++;
    n++;
  }
  return n;
#elif defined(ARDUINO_ARCH_ESP32)
  return static_cast<int32_t>(uxTaskGetStackHighWaterMark(NULL));
#elif defined(ESP8266)
  return static_cast<int32_t>(ESP.getFreeContStack());
#else
  return -1;
#endif
}

static void writeLine(const char* line) {
  Serial.println(line);
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {
  }
  delay(3000);  // let the PC logger open the port and settle after the reset
  paintStack();
  bench_begin(&bench, &room, writeLine);
}

void loop() {
  // one simulated minute per loop(): ESP8266/ESP32 keep their background tasks alive
  if (!bench_step(&bench, nowUs, freeMem)) {
    while (true) {
      delay(1000);
    }
  }
}
