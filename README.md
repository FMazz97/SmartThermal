# SmartThermal

Predictive room heating controller for **on/off radiator systems**, native for both
**Arduino** and **ESP-IDF** (and PlatformIO) from a single repository.

You give it, once a minute, the time, the room temperature and (optionally) the outdoor
temperature; it returns `1` (heat) or `0` (no heat). It owns a weekly program and a
self-learning thermal model of the room, and uses it to:

- **start heating early** so that at the start of each comfort period the room is at
  `setpoint - 0.5 °C` (configurable), taking into account how fast the room cools, the
  temperature gap and the outdoor temperature;
- **stop heating early** before the residual heat of the radiators pushes the room over
  the setpoint;
- **stop before a lower period** when the stored heat is enough, and avoid short
  heating bursts just before it;
- **learn continuously** with reliability weights: a smooth night cooling counts fully,
  an open window or cooking counts little or nothing.

No hardware access, no HAL: sensors, clock, relay and storage stay in your sketch.

## Features

- Weekly program: up to 8 named levels and 10 switch points per day, minute resolution,
  points valid across midnight and across the week. Antifreeze floor (5 °C default).
- Text format for the program (`L Comfort 21.0`, `D Mon-Fri 06:30=Comfort 22:30=Eco`),
  same format for printing and parsing: ideal for a Telegram bot or a serial console.
- Thermal model without radiator sensors: house losses `k`, radiator power `P`, radiator
  inertia `tau`, boiler delay `L`, internal gains `q` (cooking, people, sun) with an
  hourly workday profile. A 3-state Kalman filter tracks room temperature, radiator
  charge and internal gains, so close restarts with warm radiators are handled.
- Open-window detection (heating off, automatic resume), anomaly detection with a
  learning hold of 60-120 min depending on severity.
- Overrides: until the next switch point, for N minutes, manual, day out with return
  time; vacation; forced ON for N minutes.
- Degraded modes: indoor-only (virtual outdoor temperature), basic thermostat while the
  model is not trusted yet, no-schedule before the clock is set, sensor fault.
- Persistence through export/import of the learned model and of the program (with CRC);
  you choose where to store them (EEPROM, NVS, file).
- Optional inputs: real heating state (another thermostat may turn the boiler on),
  measured flow temperature, measured hydraulic power.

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
in.t_flow       = 58.5f;  // optional: measured flow temperature
in.heat_power_w = 4200;   // optional: measured hydraulic power (W)
heat = room.update(in);
```

Set the nominal flow temperature with `SMART_THERMAL_Config::t_flow_c` if you know it
(0 = unknown): the radiator output then depends on the room temperature (EN 442).

## Text format

```text
L <name> <temp>                     create or modify a level (5..30 °C, name without spaces)
D <days> hh:mm=<level> ...          replace days: Mon..Sun, 1..7, ranges, lists, All
D <days> -                          clear days
# comment
```

Each line is atomic; on error nothing changes and `errPos` points at the wrong column.
Exclude the text code with `-D SMART_THERMAL_NO_TEXT`.

## Examples

| Arduino | ESP-IDF | What |
| :--- | :--- | :--- |
| `SimulatedRoom` | `simulated_room` | controller against a simulated house, accelerated time |
| `ScheduleText` | `schedule_text` | edit/print the program as text, binary save and restore |

## Resources

Measured with PlatformIO, `SimulatedRoom` on an Arduino Mega 2560: 1.3 KB RAM and 38 KB
flash for the whole sketch. The core is plain C++ (no dynamic allocation, no virtual,
no exceptions) and builds warning-free with `-Wall -Wextra -Wconversion` on AVR.

## Tests

`test/native` simulates weeks of operation of a house whose parameters the library does
not know (cold nights, cooking, domestic-hot-water delays, an open window, indoor-only
operation) and checks learning, arrival temperature and overshoot.

```bat
test\native\build_msvc.bat
```

or with gcc:
`g++ -std=c++11 -O2 -DSMART_THERMAL_NATIVE -I src/core src/core/*.cpp test/native/test_main.cpp`

## License

MIT, Copyright (c) 2026 FMazz97. `scripts/check_versions.py`, `.githooks/pre-push` and
`.github/workflows/check-versions.yml` come from
[DualBlinkCpp](https://github.com/FMazz97/DualBlinkCpp) (MIT).
