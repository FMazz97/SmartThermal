# SmartThermal

Predictive room heating controller for **on/off radiator systems**, native for both
**Arduino** and **ESP-IDF** (and PlatformIO) from a single repository.

You give it, once a minute, the time, the room temperature and (optionally) the outdoor
temperature; it returns `1` (heat) or `0` (no heat). It owns a weekly program and a
self-learning thermal model of the room, and uses it to:

- **start heating early** so that at the start of each comfort period the room is at
  `setpoint - 0.5 °C` (configurable), taking into account how fast the room cools, the
  temperature gap and the outdoor temperature;
- **hand over smoothly** at the start of the period: the preheat ends early only when the
  heat left in the radiators is also enough for the setpoint, so the boiler does not stop and
  start again (selectable, see [Preheat end](#preheat-end));
- **stop heating early** before the residual heat of the radiators pushes the room over
  the setpoint, and **not start** while that heat is still enough: switch-on and switch-off
  read the same prediction, so there are no short heating bursts;
- **stop before a lower period** when the stored heat is enough, and avoid short
  heating bursts just before it;
- **learn continuously** with reliability weights: a smooth night cooling counts fully,
  an open window or cooking counts little or nothing.

The goal is a warm house at the time you set, not a room held to a tenth of a degree: it
works with the room sensor alone (outdoor and flow/return probes are optional helps).

No hardware access, no HAL: sensors, clock, relay and storage stay in your sketch.

## Features

- Weekly program: up to 8 named levels and 10 switch points per day, minute resolution,
  points valid across midnight and across the week. Antifreeze floor (5 °C default).
- Text format for the program (`L Comfort 21.0`, `D Mon-Fri 06:30=Comfort 22:30=Eco`),
  same format for printing and parsing: ideal for a Telegram bot or a serial console.
  Levels can be marked `nopre` (`L Back 19.0 nopre`): a change to them is never
  preheated, handy for a short "coming home" period.
- Thermal model without radiator sensors: house losses `k`, radiator power `P`, radiator
  inertia `tau`, boiler delay `L`, internal gains `q` (cooking, people, sun) with an
  hourly workday profile. A 3-state Kalman filter tracks room temperature, radiator
  charge and internal gains, so close restarts with warm radiators are handled.
- `k`, `P` and `tau` are also identified **together** at every heating cycle, against seven
  virtual radiators simulated in the background: fast rooms (internal insulation, attics)
  are learned too. Supported range: house time constant from 10 h, with or without
  flow/return probes; with probes the learned model is more accurate in faster rooms
  (details in the design document).
- Open-window detection (heating off, automatic resume): about 2 minutes for a window wide
  open, longer for one ajar. Heating resumes after at least 5 minutes, on a clear rebound of
  the temperature; for the next 10 minutes a new fall stops it again at once. The room must lose heat at least
  twice as fast as usual, so a late boiler start is not taken for a window. Anomaly
  detection with a learning hold of 60-120 min depending on severity.
- Overrides (API only): until the next switch point, for N minutes, manual, day out with
  return time; vacation; both with an optional **return temperature** that holds for an
  hour from the return (`return_hold_min`) and is preheated for. Every temperature may also
  be a **level of the program**, kept linked if its temperature changes:
  `setOverrideFor("Comfort", 60)`, `setAwayUntil(18, 30, 16.0f, "Comfort")`; forced ON for N minutes; a short **radiator pulse** that only
  warms the radiators up (with flow/return probes: when the return has made 90 % of its
  rise to its learned steady value; without: when the model says the radiators are warm,
  about 15 min; 30 min cap).
- Empty-house learning: during a vacation or a day out, the night window (22:00-05:00,
  configurable) has no people, cooking or sun, so its data count more for the model.
- Degraded modes: indoor-only (virtual outdoor temperature), basic thermostat while the
  model is not trusted yet, no-schedule before the clock is set, sensor fault.
- Persistence through two separate exports, program and learned model, both as text
  lines and as portable bytes with CRC: identical on AVR and ESP32, so a room can be
  copied from one board to another. You choose where to store them (EEPROM, NVS, file).
  Overrides, day out and vacation are not saved: after a reboot your sketch sets them again.
- Optional inputs: real heating state (another thermostat may turn the boiler on),
  flow and return temperatures, measured hydraulic power. With flow and return probes the
  library learns their steady values, measures the boiler delay and the radiator charge
  from the water (also when domestic hot water interrupts the heating).

## How it works

```text
u_eff(t) = u(t - L)                     boiler delay on switch-on
dh/dt    = (u_eff - h) / tau            virtual radiator charge, 0..1
dT/dt    = -k (T - Text) + P h phi(T) + q
```

Every minute the controller simulates the future from the current state: "if I start
now, when do I reach the target?" and "if I stop now, what peak will the room reach?".
The design, the formulas and every default are in [docs/design.md](docs/design.md)
(Italian).

## Quick start (Arduino)

```cpp
#include <SmartThermal.h>

SmartThermal room;

void setup() {
  room.begin();
  room.parseLine("L Comfort 21.0");
  room.parseLine("L Eco 17.0");
  room.parseLine("D Mon-Fri 06:30=Comfort 08:30=Eco 17:30=Comfort 22:30=Eco");
  room.parseLine("D Sat-Sun 08:00=Comfort 23:00=Eco");
}

void loop() {
  // once a minute, with your sensors and an NTP-synchronised clock (e.g. TimeLib):
  SMART_THERMAL_Time t = SmartThermal::makeTime(now(), weekday() - 1, hour(), minute());
  uint8_t heat = room.update(t, readRoomTemp(), readOutdoorTemp());  // NAN if missing
  digitalWrite(RELAY_PIN, heat);
}
```

## Quick start (ESP-IDF)

```cpp
#include "smart_thermal_room.h"

static smart_thermal_room room;

extern "C" void app_main(void) {
    room.begin(NULL);
    room.parse_line("L Comfort 21.0", NULL);
    room.parse_line("D All 07:00=Comfort 22:30=OFF", NULL);
    while (true) {
        time_t now = time(NULL);
        struct tm lt;
        localtime_r(&now, &lt);
        SMART_THERMAL_Time t = smart_thermal_make_time(static_cast<uint32_t>(now), lt.tm_wday,
                                                       lt.tm_hour, lt.tm_min);
        uint8_t heat = room.update(t, read_room_temp(), read_outdoor_temp());
        gpio_set_level(RELAY_GPIO, heat);
        vTaskDelay(pdMS_TO_TICKS(60000));
    }
}
```

The Arduino facade (`SmartThermal`, camelCase) and the native core
(`smart_thermal_room`, snake_case) expose the same API.

## Time

`SMART_THERMAL_Time` carries seconds that advance continuously (`mono_s`: only
differences are used, so any epoch works, 32 or 64 bit `time_t` truncated) plus the local
day of week (0 = Monday) and minute of day. Prefer UTC for `mono_s`: a DST change then is
not a discontinuity. Steps backwards or longer than 15 minutes are treated as
discontinuities (no learning across them). `millis()` is not needed.

## Inputs

```cpp
SMART_THERMAL_Inputs in = smart_thermal_make_inputs(t, t_room, t_ext);
in.heat_actual  = 1;      // optional: real heating state during the last minute (-1 unknown)
in.t_flow       = 58.5f;  // optional: flow temperature at the manifold
in.t_return     = 41.0f;  // optional: return temperature at the manifold
in.heat_power_w = 4200;   // optional: measured hydraulic power (W), diagnostics only
in.heat_blocked = 0;      // optional: 1 = boiler busy (hot water priority, lockout), -1 unknown
heat = room.update(in);
```

**Room temperature**: pass the reading of the minute, not a long average. The observer
inside the library already filters the noise; an extra average adds delay, which the
library learns as boiler delay and radiator power, and the house arrives cold (a 5-minute
average: delay learned 7.5 min instead of about 4, power +23 %, arrival error 0.42 °C
instead of 0.11). Just drop wrong values (DS18B20: 85 °C at power-up, -127 °C when
disconnected, impossible jumps) and pass `NAN` when the minute has no valid reading, rather
than repeating the last one. An isolated `NAN` has no effect; the sensor fault mode starts
after 3 minutes.

**Heat source blocked** (`heat_blocked`, optional): when you know the boiler gives no heat
to the radiators although the heating is on (hot water priority, lockout), at the start or
in the middle of a heating cycle, set it to 1. Those minutes are then not taken for an
anomaly or an open window. Learning and prediction are not changed. Leave it unknown
(-1, the default) unless your sketch already knows it: in normal rooms the results are the
same with or without it; it helps fast rooms without flow/return probes, where a hot-water
pause would otherwise look like an anomaly and pause learning. No extra hardware is worth
adding just for it.

With probes `t_flow_c` is only a first estimate: the first steady flow measured replaces it. When
the boiler is set to a different flow (more than 5 °C), the library recognises it after 15 steady
minutes and rescales the learned radiator power.

Without probes, set the nominal flow temperature with `SMART_THERMAL_Config::t_flow_c` if
you know it (0 = unknown): the radiator output then depends on the room temperature
(EN 442). With probes the library learns the water temperature at steady state by itself
(`getFlowRegime()`, `getReturnRegime()`). The pump is assumed to run whenever the heating is
really on. Keep thermostatic valves in the controlled room open (or above the setpoint):
when they close, the water temperature overrates the heat given to the room.

## Preheat end

The preheat aims at `setpoint - arrival_margin_c` at the start of the period.
`SMART_THERMAL_Config::preheat_end_mode` chooses when the boiler may stop before that time:

| | `SMART_THERMAL_PREHEAT_END_CONTINUOUS` (default) | `SMART_THERMAL_PREHEAT_END_EARLY` |
| :--- | :--- | :--- |
| Stops when the residual heat is enough for | the setpoint of the new period | setpoint - margin at the start |
| At the start of the period | usually still heating, then regulation takes over | usually already off, then on again |
| Room in the first half hour | keeps rising to the setpoint | stays near setpoint - margin for 20-30 min |
| Boiler starts | one per period | often two |

The start time of the preheat is the same, and `EARLY` (the behaviour of 0.2.0) does not save
boiler hours: use it only if you want the boiler off as soon as possible before the period.
Until the model is trusted (basic mode) the setting has no effect.

```cpp
SMART_THERMAL_Config cfg;
SmartThermal::defaultConfig(&cfg);
cfg.preheat_end_mode = SMART_THERMAL_PREHEAT_END_EARLY;
room.begin(&cfg);
```

## Sensor position

Put the room sensor on an **internal wall**, about 1.5 m high, away from radiators, sun,
draughts and external walls. A sensor hanging in the air follows the air, which cools to the
temperature of the walls within a few hours, and the model has a single speed.

`getSensorCheck()` tells whether the reading follows the whole room. On nights with the heating
off it compares the cooling just after the stop with the cooling some hours later:

| Result | Meaning |
| :--- | :--- |
| `SMART_THERMAL_SENSOR_UNKNOWN` | fewer than 4 useful nights (at least about 4.5 h off, outdoor temperature needed) |
| `SMART_THERMAL_SENSOR_OK` | the room cools at one speed |
| `SMART_THERMAL_SENSOR_SUSPECT` | two speeds, or a learned time constant below 8 h: check the position (or the room really is very light) |

`getSensorRatio()` is the measured ratio (about 1 = good, 1.4 or more = suspect). It is
information only: regulation and learning do not change. It restarts after a reboot.

## Text format

```text
L <name> <temp> [nopre]             create or modify a level (5..30 °C, name without spaces);
                                    nopre = never preheated (a line without it clears it)
D <days> hh:mm=<level> ...          replace days: Mon..Sun, 1..7, ranges, lists, All
D <days> -                          clear days
# comment
```

Each line is atomic; on error nothing changes and `errPos` points at the wrong column.
Exclude the text code with `-D SMART_THERMAL_NO_TEXT`.

## Exporting and copying a room

```text
L Comfort 21.0                                   program (print_program)
D Mon-Fri 06:30=Comfort 08:30=Eco 17:30=Comfort 22:30=Eco
M Th=18.45 P=3.181 tau=33.85 L=4.35 Ld=2.63 Tev=nan hc=0.330 Tf=60.0 Tr=49.5   learned model
W k=75.5 P=37.1 tau=16.6 L=100.0 Tev=0.0 hc=0.0
Q 0.00 0.00 ... 1.00 0.70 0.00 -0.05 0.00
```

All these lines go back through the same `parse_line()`. Model lines are tolerant and
carry no version: unknown keys are ignored, missing keys keep their value, values
outside the plausibility limits are brought inside them. `Th` is the house time constant
(h), `P` the radiator power (°C/h), `tau` the radiator time constant (min), `L`/`Ld` the
boiler delay (min), `Tev` the virtual outdoor temperature, `hc` the radiator charge that
means "warm", `Tf`/`Tr` the flow and return at steady state (`nan` = unknown), `W` the
reliability of each value, `Q` the hourly internal gains (°C/h).

The binary exports (`export_program_bin`, `export_model_bin`) write the same fields as
little-endian bytes with a format byte and a CRC-16: 90 bytes for the model, at most
344 for the program (format 2). Format 1, written by development builds before 0.1.0, is
still read.

## Examples

| Arduino | ESP-IDF | What |
| :--- | :--- | :--- |
| `SimulatedRoom` | `simulated_room` | controller against a simulated house, accelerated time |
| `ScheduleText` | `schedule_text` | edit/print the program as text, binary save and restore |
| `Benchmark` | `benchmark_idf` | 30 simulated days at full speed (about 30 min on a Mega; `-DBENCH_DAYS=10 -DBENCH_STRESS_DAYS=1` for a 12 min run): CPU time of `update()`, lowest free memory, learned model, as CSV |

The benchmark prints CSV rows plus `#` comment lines (`#cols:` names the columns).
`scripts/serial_csv_logger.py` (needs `pip install pyserial`) records it: the columns come
from the board, comments go to a `_info.txt` file next to the CSV, recording can start
as soon as the port opens. `test\native\build_msvc.bat` also writes the PC reference of
the same scenario to `test/native/out/bench_pc.csv`.

## Resources

Measured with PlatformIO on an Arduino Mega 2560: one room object is 1.3 KB of RAM;
`SimulatedRoom` uses 1.8 KB of RAM and 50 KB of flash for the whole sketch. Unused
functions are not linked: on the Mega the binary model export/import adds about 3 KB of
flash, the binary program 2 KB, the text model print 4 KB, only when called. They use no
RAM of their own (buffers are yours). The core is plain C++ (no dynamic allocation, no
virtual, no exceptions) and builds warning-free with `-Wall -Wextra -Wconversion
-Wsign-conversion` on AVR and on 64-bit Linux (CI).

`Benchmark` on a Mega 2560: `update()` takes about 50 ms on average, up to 0.6 s
(1 s with a 24 h preheat horizon) while it searches the preheat start. The call blocks for
that time: size your serial receive buffers accordingly.

## Tests

`test/native` simulates weeks of operation of a house whose parameters the library does
not know (cold nights, cooking, domestic-hot-water delays also in the middle of a heating
cycle, an open window, indoor-only operation, a reboot, flow/return probes, slow and fast
rooms, rooms with a light and a heavy part, 15 to 20 °C program steps) and checks learning,
arrival temperature, overshoot and false windows. The cases inside the supported range
run with 8 random sequences and are checked on the median, plus a bound on the worst run:
a single trajectory depends on the platform's math library. The GitHub workflow
`native-tests.yml` builds the core with `-Werror` on Linux and runs the tests.

```bat
test\native\build_msvc.bat
```

or with gcc:
`g++ -std=c++11 -O2 -DSMART_THERMAL_NATIVE -I src/core src/core/*.cpp test/native/test_main.cpp`

## License

MIT, Copyright (c) 2026 FMazz97. `scripts/check_versions.py`, `.githooks/pre-push` and
`.github/workflows/check-versions.yml` come from
[DualBlinkCpp](https://github.com/FMazz97/DualBlinkCpp) (MIT).
