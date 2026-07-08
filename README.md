# weather-balloon-firmware

Arduino firmware for a hobby weather balloon logging and cutdown system.

## Overview

This project runs on an ESP32 and combines:

- GPS telemetry
- BME280 environmental sensing
- DS3231 RTC timekeeping
- OpenLog CSV logging
- Relay-driven cutdown control
- Flight-state tracking
- Landing prediction

The main sketch lives in `weather-balloon-esp32.ino`.

## Hardware

- ESP32
- GPS module
- BME280
- DS3231 RTC
- OpenLog
- Relay / cutdown system

## Repository layout

```text
weather-balloon-esp32.ino  Thin sketch entry point (forwards to src/wb_main)
src/                       Firmware logic, split into host-testable modules
  wb_state.*                 Shared constants, enums, globals, state helpers
  wb_geo.*                   Great-circle math (haversine, bearing, projection)
  wb_gps.*                   GPS freshness checks + fix-quality classification
  wb_logging.*               Event logging + CSV field formatting
  wb_wind.*                  Ascent wind profiling + recovery prediction
  wb_cutdown.*               Cutdown controller state machine
  wb_flight.*                Flight-state selection and transitions
  wb_main.*                  setup()/loop() orchestration (wbSetup/wbLoop)
test/                      Host unit tests (GoogleTest) + Arduino/sensor fakes
tools/run-coverage.ps1     Local build + test + coverage runner
.github/workflows/         CI: host tests + 80% coverage gate
AGENTS.md                  Contributor and agent guidance
CLAUDE.md                  Symlink to AGENTS.md
LICENSE                    MIT license
```

## Build

The deployed firmware is flashed from the Arduino IDE with the **Arduino Nano
ESP32** board selected (no extra flags). On that board `D2` (the cutdown relay
pin) resolves to GPIO5.

The command below is a sanity compile-check only. The `-DD2=2` flag exists just
so the `D2` symbol resolves against the generic `esp32:esp32:esp32` target; it is
not the deployment build. From the repository root:

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 --build-property compiler.cpp.extra_flags='-DD2=2' .
```

If `arduino-cli` is not on `PATH`, this Windows setup can use the bundled
Arduino IDE CLI:

```powershell
& 'C:\Users\Kyle Bastien\AppData\Local\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe' compile --fqbn esp32:esp32:esp32 --build-property compiler.cpp.extra_flags='-DD2=2' .
```

## Upload

Use your board's COM port:

```powershell
arduino-cli upload -p COM3 --fqbn esp32:esp32:esp32 --build-property compiler.cpp.extra_flags='-DD2=2' .
```

## Tests and coverage

The firmware logic lives in `src/` modules that compile both on-device and on a
host machine, where the Arduino core and sensor libraries are replaced by fakes
in `test/fakes/`. Host unit tests use GoogleTest and coverage is measured with
gcov via `gcovr`. The suite targets **80% line coverage of the firmware**
(including the `setup()`/`loop()` glue) and CI enforces that gate.

Host requirements: `g++`, `cmake`, a CMake generator (`ninja` or make), and
`gcovr`. On this Windows setup they come from `scoop` (`gcc`, `cmake`, `ninja`)
and `uv`-installed `gcovr`.

Run everything (build, test, coverage report, and the 80% gate) from the
repository root:

```powershell
tools\run-coverage.ps1
```

The HTML report is written to `test/build/coverage/index.html`. To build and run
the tests without coverage:

```powershell
cmake -S test -B test/build -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++
cmake --build test/build
test\build\wb_tests.exe
```

CI runs the same suite on Ubuntu (see `.github/workflows/firmware-tests.yml`) and
fails the build if line coverage drops below 80%.

## Runtime behavior

- Uses GPS-derived altitude for flight decisions once airborne.
- Treats barometric altitude as less trustworthy at high altitude.
- Logs machine-readable CSV rows to OpenLog.
- Emits human-readable event lines over Serial.
- Tracks flight states such as prelaunch, ascent, descent, and landed.
- Includes cutdown arming/firing logic and recovery prediction.

## Logging

The CSV log includes core telemetry plus:

- flight-state metadata
- GPS quality fields
- freshness and age flags
- milestone timestamps
- predicted landing coordinates

## Notes

- The RTC is intentionally reset to firmware build time on boot until fresh
  GPS time is available.
- Telemetry schema changes should be treated carefully so downstream log
  analysis stays compatible.

## License

MIT. See [LICENSE](LICENSE).
