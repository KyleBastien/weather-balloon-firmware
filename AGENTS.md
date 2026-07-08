# AGENTS.md

## Purpose

An Arduino firmware project for a weather balloon logging system, done as a
hobby project.

## Project shape

- Repository root is the Arduino sketch root.
- `weather-balloon-esp32.ino` is a thin entry point: its `setup()`/`loop()`
  forward to `wbSetup()`/`wbLoop()` in `src/wb_main.cpp`.
- The firmware logic is split into focused, host-testable modules under `src/`:
  - `wb_state` — shared constants, enums, structs, globals, and state helpers
  - `wb_geo` — great-circle math (haversine, bearing, destination projection)
  - `wb_gps` — GPS freshness checks and fix-quality classification
  - `wb_logging` — event logging and CSV field formatting
  - `wb_wind` — ascent wind profiling and recovery prediction
  - `wb_cutdown` — cutdown controller state machine
  - `wb_flight` — flight-state selection and transitions
  - `wb_main` — `setup()`/`loop()` orchestration
- `test/` holds the GoogleTest host suite plus Arduino/sensor fakes in
  `test/fakes/`. `tools/run-coverage.ps1` builds, tests, and reports coverage.
- Together the modules provide:
  - ESP32 board support
  - GPS telemetry
  - BME280 environmental sensing
  - DS3231 RTC timekeeping
  - OpenLog CSV logging
  - Relay/cutdown control
  - Flight-state tracking and landing prediction

## Hardware to call out

- ESP32
- GPS module
- BME280
- DS3231 RTC
- OpenLog
- Relay / cutdown system

## Agent priorities

Keep a balanced focus across:

1. Contributor onboarding and workflow
2. Repository architecture and technical context
3. Rules and instructions for coding agents

## Validation commands

Run validation from the repository root.

### Compile

This is a sanity compile-check only. The deployed firmware is flashed from the
Arduino IDE with the **Arduino Nano ESP32** board selected (no extra flags); on
that board `D2` resolves to GPIO5. The `-DD2=2` flag below only exists to let the
symbol resolve when compile-checking against the generic `esp32:esp32:esp32`
target.

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 --build-property compiler.cpp.extra_flags='-DD2=2' .
```

If `arduino-cli` is not on `PATH` in this Windows environment, use the bundled
Arduino IDE executable:

```powershell
& 'C:\Users\Kyle Bastien\AppData\Local\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe' compile --fqbn esp32:esp32:esp32 --build-property compiler.cpp.extra_flags='-DD2=2' .
```

### Upload

Use a user-supplied COM port:

```powershell
arduino-cli upload -p COM3 --fqbn esp32:esp32:esp32 --build-property compiler.cpp.extra_flags='-DD2=2' .
```

### Host unit tests and coverage

The `src/` modules also compile on a host, where the Arduino core and sensor
libraries are replaced by fakes in `test/fakes/`. Host tests use GoogleTest and
coverage is measured with `gcovr` (a gcov front-end). The suite must keep **>=80%
line coverage of the firmware** (`src/`, including the `setup()`/`loop()` glue);
CI enforces this gate.

Host tooling on this machine: `g++`, `cmake`, `ninja` (via `scoop`), and `gcovr`
(via `uv`). If they are not on `PATH`, prepend the scoop/uv locations:

```powershell
$env:PATH = "$env:USERPROFILE\scoop\shims;$env:USERPROFILE\scoop\apps\gcc\current\bin;$env:USERPROFILE\.local\bin;$env:PATH"
```

Build, run tests, and enforce the coverage gate in one step:

```powershell
tools\run-coverage.ps1
```

Or run just the tests:

```powershell
cmake -S test -B test/build -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++
cmake --build test/build
test\build\wb_tests.exe
```

When changing firmware behavior, add or update the corresponding module tests and
re-run the coverage gate before concluding.

## Architecture notes

- Flight decisions should prefer GPS-derived altitude once airborne, especially
  at higher altitude where barometric readings become less trustworthy.
- The firmware maintains explicit flight states such as prelaunch, ascent,
  descent, and landed.
- OpenLog output is intended to stay machine-readable CSV.
- Human-readable event lines are intentionally serial-side signals and should
  not be mixed back into the OpenLog CSV stream without a deliberate schema
  decision.

## Code conventions and safety rules

- Preserve the current RTC boot behavior unless Kyle explicitly asks for a
  change. The RTC is intentionally reset to firmware build time on boot until
  fresh GPS time is available.
- Prefer GPS-based flight decisions over barometric ones at altitude.
- Treat telemetry schema changes as compatibility-sensitive. If you add, remove,
  or reorder logged fields, update the header and keep the row format coherent.
- Be careful with relay and cutdown changes. They affect real hardware behavior,
  not just logged output.
- Keep logging and state transitions explicit. Avoid silent behavior changes.
- Prefer small, verifiable firmware changes over broad refactors.

## Working guidance for coding agents

- Read enough of the sketch to understand the affected subsystem before editing.
- Reuse existing helpers and state machinery when extending behavior.
- Keep new fields and events named clearly for downstream flight-log analysis.
- After firmware edits, re-run the compile command above before concluding the
  work.
