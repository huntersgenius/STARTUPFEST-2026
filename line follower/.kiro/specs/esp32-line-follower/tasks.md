# Implementation Plan: ESP32 Line Follower

## Overview

This plan builds the single-file ESP32 sketch `line_follower.ino` (placed in the spec's project root, `c:\Users\Admin\Desktop\robotics\line follower\`) section by section in the design's fixed order: wiring-guide header → PINS → TUNING → WIFI & SERVER → SENSOR → PID → MOTOR → WEB UI → SETUP & LOOP → calibration-guide footer.

The firmware's pure logic core (config validation, sensor detection mapping, PID math, PWM clamping, telemetry serialization, NVS key/value round-trip) is written as parameter-driven functions with no hardware/global access, so it can be exercised on a host. Because the deliverable is a single `.ino`, the pure logic is **mirrored** into a host-side C++ test target (`test/logic_core.hpp`) that is kept byte-for-byte equivalent to the `.ino` logic. The 16 correctness properties from the design are each implemented as one property-based test (RapidCheck, 100+ iterations) against that mirrored core. The full sketch is gated by `arduino-cli compile` where available.

Language: **C++ (Arduino / ESP32 core)** for the firmware; **C++ (RapidCheck)** for the host property tests.

## Tasks

- [x] 1. Scaffold the sketch skeleton and host test target
  - [x] 1.1 Create `line_follower.ino` skeleton with header, section banners, and footer
    - Create `line_follower.ino` in the project root
    - Add the opening wiring-guide comment block: ESP32 pin → component pin → function for every motor/sensor pin, plus the L298N default and L293D / TB6612FNG swap notes, plus the `arduinoWebSockets` and `ArduinoJson` Library Manager install note
    - Add the eight banner comments in exact order using the form `//══════ SECTIONNAME ══════`: PINS, TUNING, WIFI & SERVER, SENSOR, PID, MOTOR, WEB UI, SETUP & LOOP
    - Add the closing calibration-guide comment block: set sensor threshold, tune Kp then Ki then Kd in order, lfMm field meaning, testing lost-line behavior
    - Leave no TODO markers or placeholder stubs in committed banners (sections filled in later tasks)
    - _Requirements: 1.1, 1.2, 1.3, 1.4, 1.5_

  - [x] 1.2 Implement the PINS section constants
    - Define `constexpr uint8_t` motor pins (IN1=27, IN2=26, ENA=14, IN3=25, IN4=33, ENB=32) and sensor pins (S1=36, S2=39, S3=34, S4=35) under the PINS banner
    - Add comments confirming no constant falls in GPIO 6–11 and that the analog (ADC1) pins 32–39 are used for sensors
    - _Requirements: 1.6, 1.7_

  - [x] 1.3 Set up the host-side C++ property-test target
    - Create `test/` with a build file (CMake or a `g++` build script) that compiles a native test runner and links RapidCheck
    - Create `test/logic_core.hpp` scaffold that will hold the mirrored pure-logic functions and the plain structs (`Config`, `SensorRead`, `PidResult`) with no Arduino/hardware dependencies
    - Add a short `test/README.md` noting that `logic_core.hpp` mirrors the `.ino` pure logic and must be kept in sync
    - _Requirements: (test infrastructure for Properties 1–16)_

- [x] 2. Implement TUNING: Config struct, defaults, and validation
  - [x] 2.1 Implement the Config struct, defaults, flags, and config-update logic
    - In the TUNING section define the `Config` struct (baseSpeed, maxSpeed, Kp, Ki, Kd, threshold, blackLine, lfMm, turnMult, lostBehavior) and a defaults initializer matching the design table
    - Add the commented `#define ANALOG_SENSORS` and `#define DEBUG` flags and the per-field validation range table
    - Implement pure functions `bool validateField(...)` and `applyConfigUpdate(Config&, const JsonDocument&)` that apply only present, in-range fields (including the `baseSpeed ≤ maxSpeed` cross-check), retain prior values otherwise, and DEBUG-log rejections
    - Mirror `Config`, defaults, `validateField`, and `applyConfigUpdate` into `test/logic_core.hpp`
    - _Requirements: 2.1, 2.2, 2.3, 2.4, 7.1, 7.3, 7.4_

  - [ ]* 2.2 Write unit test for Config defaults
    - Assert a freshly initialized Config equals the specified defaults
    - _Requirements: 2.2_

  - [ ]* 2.3 Write property test for config update of present fields
    - **Property 12: Config update applies present fields and leaves others unchanged**
    - **Validates: Requirements 7.1**
    - 100+ iterations; generators produce JSON objects of arbitrary in-range field subsets
    - Tag: `// Feature: esp32-line-follower, Property 12: Config update applies present fields and leaves others unchanged`

  - [ ]* 2.4 Write property test for invalid JSON handling
    - **Property 13: Invalid JSON leaves config unchanged**
    - **Validates: Requirements 7.3**
    - 100+ iterations; generators include empty and garbage JSON strings
    - Tag: `// Feature: esp32-line-follower, Property 13: Invalid JSON leaves config unchanged`

  - [ ]* 2.5 Write property test for out-of-range rejection
    - **Property 14: Out-of-range values are rejected**
    - **Validates: Requirements 7.4**
    - 100+ iterations; generators produce values below/above each field's valid range
    - Tag: `// Feature: esp32-line-follower, Property 14: Out-of-range values are rejected`

- [x] 3. Implement SENSOR reading
  - [x] 3.1 Implement sensor detection mapping and hardware wrapper
    - Define `SensorRead { bool active[4]; uint16_t raw[4]; }`
    - Implement a pure `mapSensors(const uint16_t raw[4], uint16_t threshold, bool analog, bool blackLine) -> SensorRead` that does digital/analog detection and applies `blackLine == false` inversion
    - Implement the thin `readSensors()` wrapper that fills `raw[]` via `digitalRead`/`analogRead` (gated by `ANALOG_SENSORS`) then calls `mapSensors`, executing one full 4-sensor read per loop cycle
    - Mirror `SensorRead` and `mapSensors` into `test/logic_core.hpp`
    - _Requirements: 3.1, 3.2, 3.3, 3.4, 3.5_

  - [ ]* 3.2 Write property test for sensor detection mapping and polarity
    - **Property 2: Sensor detection mapping and polarity inversion**
    - **Validates: Requirements 3.1, 3.3, 3.4**
    - 100+ iterations; generators must include the `raw == threshold` boundary
    - Tag: `// Feature: esp32-line-follower, Property 2: Sensor detection mapping and polarity inversion`

- [x] 4. Implement PID steering control
  - [x] 4.1 Implement the PID computation core
    - Define `PidResult { float error; float output; uint8_t leftPWM; uint8_t rightPWM; bool lineFound; }`
    - Implement a pure `computePID(const SensorRead&, const Config&, float& integral, float& lastError) -> PidResult`: weights {−3,−1,+1,+3}; error = Σ(active weights)/count in −3.0…+3.0; correction = Kp·e + Ki·integral + Kd·(e − lastError); integral clamped −50…+50; store lastError; leftPWM = clamp(base + corr·turnMult, 0, maxSpeed), rightPWM = clamp(base − corr·turnMult, 0, maxSpeed)
    - Implement lost-line handling (count == 0): behavior 0 stop both; behavior 1 steer using lastError; behavior 2 pivot to sign(lastError) (right when lastError == 0.0) driving outer motor, inner = 0
    - Mirror `PidResult` and `computePID` into `test/logic_core.hpp`
    - _Requirements: 4.1, 4.2, 4.3, 4.4, 4.5, 4.6, 4.7, 4.8, 4.9, 4.10, 4.11_

  - [ ]* 4.2 Write property test for error as weighted mean
    - **Property 3: Error is the weighted mean of active sensors within range**
    - **Validates: Requirements 4.1, 4.2**
    - 100+ iterations over all non-empty active masks
    - Tag: `// Feature: esp32-line-follower, Property 3: Error is the weighted mean of active sensors within range`

  - [ ]* 4.3 Write property test for the correction formula
    - **Property 4: Correction follows the PID formula**
    - **Validates: Requirements 4.3**
    - 100+ iterations; assert within floating-point tolerance
    - Tag: `// Feature: esp32-line-follower, Property 4: Correction follows the PID formula`

  - [ ]* 4.4 Write property test for integral clamping
    - **Property 5: Integral term stays clamped**
    - **Validates: Requirements 4.4**
    - 100+ iterations over sequences of error values
    - Tag: `// Feature: esp32-line-follower, Property 5: Integral term stays clamped`

  - [ ]* 4.5 Write property test for lastError update
    - **Property 6: lastError is updated to the current error**
    - **Validates: Requirements 4.5**
    - 100+ iterations
    - Tag: `// Feature: esp32-line-follower, Property 6: lastError is updated to the current error`

  - [ ]* 4.6 Write property test for differential PWM formula and clamping
    - **Property 7: Differential PWM formula and clamping**
    - **Validates: Requirements 4.6, 4.7**
    - 100+ iterations; generators include corrections that push values below 0 and above maxSpeed
    - Tag: `// Feature: esp32-line-follower, Property 7: Differential PWM formula and clamping`

  - [ ]* 4.7 Write property test for lost-line behavior 0
    - **Property 8: Lost-line behavior 0 stops both motors**
    - **Validates: Requirements 4.8**
    - 100+ iterations over prior controller state
    - Tag: `// Feature: esp32-line-follower, Property 8: Lost-line behavior 0 stops both motors`

  - [ ]* 4.8 Write property test for lost-line behavior 1
    - **Property 9: Lost-line behavior 1 steers on last error**
    - **Validates: Requirements 4.9**
    - 100+ iterations; compare against a normal computation using lastError as current error
    - Tag: `// Feature: esp32-line-follower, Property 9: Lost-line behavior 1 steers on last error`

  - [ ]* 4.9 Write property test for lost-line behavior 2
    - **Property 10: Lost-line behavior 2 pivots toward last error**
    - **Validates: Requirements 4.10**
    - 100+ iterations over non-zero lastError; assert outer driven, inner == 0, side from sign(lastError)
    - Tag: `// Feature: esp32-line-follower, Property 10: Lost-line behavior 2 pivots toward last error`

  - [ ]* 4.10 Write property test for lfMm having no control effect
    - **Property 1: lfMm has no control effect**
    - **Validates: Requirements 2.4**
    - 100+ iterations; vary lfMm with all else equal and assert identical error/output/leftPWM/rightPWM
    - Tag: `// Feature: esp32-line-follower, Property 1: lfMm has no control effect`

  - [ ]* 4.11 Write unit test for lost-line behavior 2 with lastError == 0.0
    - Assert pivot right: rightPWM > 0 and leftPWM == 0
    - _Requirements: 4.11_

- [x] 5. Checkpoint - pure control logic
  - Ensure all tests pass, ask the user if questions arise.

- [x] 6. Implement MOTOR control
  - [x] 6.1 Implement LEDC setup and motor driver functions
    - Implement `motorSetup()` using `ledcSetup`/`ledcAttachPin` (channel 0 → ENA, channel 1 → ENB, 8-bit, 20 kHz), never `analogWrite()`
    - Implement a pure `clampDuty(int) -> uint8_t` constraining to 0–255, used by `setMotor(Side, Direction, uint8_t)` before `ledcWrite`; implement `stopAll()` writing 0 to both channels (forward-only: REV defined but unused)
    - Mirror `clampDuty` into `test/logic_core.hpp`
    - _Requirements: 5.1, 5.2, 5.3, 5.4, 5.5_

  - [ ]* 6.2 Write property test for motor duty clamping
    - **Property 11: Motor duty is constrained to the LEDC resolution range**
    - **Validates: Requirements 5.5**
    - 100+ iterations; generators include values below 0 and above 255
    - Tag: `// Feature: esp32-line-follower, Property 11: Motor duty is constrained to the LEDC resolution range`

  - [ ]* 6.3 Write unit test for stopAll
    - Assert `stopAll()` results in 0 duty on both channels
    - _Requirements: 5.4_

- [x] 7. Implement configuration persistence (NVS)
  - [x] 7.1 Implement NVS save/load and the pure round-trip core
    - Implement `saveConfig()`/`loadConfig()` using `Preferences` namespace `"lf"`, one key per field plus a `"saved"` sentinel
    - Factor a pure `configToKV(const Config&)` / `kvToConfig(...)` pair (the in-memory equivalent of the NVS layout) so the round-trip is host-testable, and have `saveConfig`/`loadConfig` delegate to it
    - Mirror `configToKV`/`kvToConfig` into `test/logic_core.hpp`
    - _Requirements: 9.1, 9.2, 9.3, 9.4_

  - [ ]* 7.2 Write property test for the config NVS round-trip
    - **Property 16: Config NVS save/load round-trip**
    - **Validates: Requirements 9.1, 9.2**
    - 100+ iterations over valid Config values
    - Tag: `// Feature: esp32-line-follower, Property 16: Config NVS save/load round-trip`

  - [ ]* 7.3 Write unit test for startup load behavior
    - Sentinel present → persisted values loaded (9.3); sentinel absent → defaults retained (9.4)
    - _Requirements: 9.3, 9.4_

- [x] 8. Implement telemetry serialization
  - [x] 8.1 Implement telemetry build and broadcast
    - Implement a pure `buildTelemetryJson(state) -> String` emitting keys `sensors`, `raw`, `error`, `output`, `leftPWM`, `rightPWM`, `hz`, `line` with values from the source state
    - Implement `broadcastTelemetry()` that serializes via the pure builder and calls `webSocket.broadcastTXT`; compute `hz` from `micros()` loop deltas
    - Mirror `buildTelemetryJson` into `test/logic_core.hpp`
    - _Requirements: 8.1, 8.2, 8.3_

  - [ ]* 8.2 Write property test for telemetry serialization
    - **Property 15: Telemetry serialization is complete and faithful**
    - **Validates: Requirements 8.1**
    - 100+ iterations; assert output parses as JSON, has all required keys, and values match source state
    - Tag: `// Feature: esp32-line-follower, Property 15: Telemetry serialization is complete and faithful`

- [x] 9. Implement WIFI & SERVER
  - [x] 9.1 Implement SoftAP, HTTP/WebSocket servers, and event handling
    - Implement `startNetwork()`: SoftAP `LineFollower` / `12345678` at `192.168.4.1`, register `handleRoot()` on `/`, start `WebServer(80)` and `WebSocketsServer(81)`; if HTTP port == WS port, abort startup and DEBUG-log the port conflict while the control loop continues offline
    - Implement `onWsEvent()` for inbound text frames: route config JSON to `applyConfigUpdate`, `{"cmd":"save"}` to `saveConfig`, `{"cmd":"load"}` to `loadConfig`; apply live with no reboot
    - Ensure servicing is a bounded non-blocking poll (`server.handleClient()`, `webSocket.loop()`)
    - _Requirements: 6.1, 6.2, 6.3, 6.4, 6.5, 7.1, 7.2, 9.1, 9.2_

  - [ ]* 9.2 Write unit test for the port-conflict abort path
    - Assert equal HTTP/WS ports abort network startup and emit a DEBUG message (skip network start)
    - _Requirements: 6.4_

- [x] 10. Implement WEB UI dashboard
  - [x] 10.1 Implement the embedded dashboard HTML literal
    - Add `const char DASHBOARD[] PROGMEM = R"rawliteral(...)rawliteral";` with no external files, CDN, or frameworks; dark background `#0f1117` and monospace font
    - Left panel: one labeled input per Config field, an Apply button sending all values as JSON over WS, and Save/Load buttons sending `{"cmd":...}`
    - Right panel: S1–S4 bars with raw values, color-coded Error indicator (−3.0…+3.0), PID output, left/right PWM, loop Hz, and ON LINE / LOST LINE badge
    - WebSocket JS: connect to `ws://192.168.4.1:81`, update right-panel readouts on each message, auto-reconnect with backoff on close
    - Serve it verbatim from `handleRoot()`
    - _Requirements: 10.1, 10.2, 10.3, 10.4, 10.5, 10.6, 6.6_

- [x] 11. Wire SETUP & LOOP together
  - [x] 11.1 Implement setup() and the non-blocking control loop
    - Implement `setup()`: init `Serial` (DEBUG-gated), sensor pins, `motorSetup()`, load Config from NVS (defaults if none), `startNetwork()`
    - Implement `loop()` in strict order with no `delay()`: `loopStart = micros()` → `readSensors()` → `computePID()` → `setMotor()` ×2 → `server.handleClient()` + `webSocket.loop()` → compute loop Hz → broadcast telemetry only when the 40 ms `millis()` gate elapses
    - Ensure no WiFi/WS/telemetry call blocks the sensor/PID/motor stages and no Serial output is emitted from the hot path when DEBUG is undefined; target 1000 Hz
    - _Requirements: 11.1, 11.2, 11.3, 11.4, 11.5, 11.6, 11.7_

- [x] 12. Final verification
  - [x] 12.1 Compile-verify the sketch with arduino-cli
    - If `arduino-cli` is available, run `arduino-cli compile --fqbn esp32:esp32:esp32` with `arduinoWebSockets` and `ArduinoJson` installed; compile the default (digital) build, the `ANALOG_SENSORS` build, and with/without `DEBUG`
    - If `arduino-cli` is unavailable, document the manual Arduino IDE compile steps
    - _Requirements: 1.1, 5.1, 11.4, 11.5_

  - [ ]* 12.2 Build and run the host property-test suite
    - Build the `test/` target and run all 16 property tests plus unit tests, confirming 100+ iterations each pass
    - _Requirements: (Properties 1–16)_

- [x] 13. Final checkpoint - Ensure all tests pass
  - Ensure all tests pass, ask the user if questions arise.

## Notes

- Tasks marked with `*` are optional (unit/property/integration tests) and can be skipped for a faster MVP.
- The deliverable is the single `line_follower.ino`; `test/` holds the mirrored pure-logic core (`logic_core.hpp`) and host PBTs only — it is not part of the firmware build.
- Whenever a pure function changes in the `.ino`, mirror the change into `test/logic_core.hpp` to keep the property tests faithful.
- Each property test is a single test running 100+ generated iterations, tagged with its design property number, covering the prework edge cases: `raw == threshold`, `lastError == 0.0`, out-of-range config values, garbage JSON, and clamp boundaries.
- Hardware/network/timing/UI criteria (Section order, SoftAP connectivity, live tuning, telemetry interval, dashboard updates, on-track calibration) are validated by compile verification, the listed unit tests, and the design's manual integration/smoke steps rather than property tests.

## Task Dependency Graph

```json
{
  "waves": [
    { "id": 0, "tasks": ["1.1", "1.3"] },
    { "id": 1, "tasks": ["1.2"] },
    { "id": 2, "tasks": ["2.1"] },
    { "id": 3, "tasks": ["3.1", "2.2", "2.3", "2.4", "2.5"] },
    { "id": 4, "tasks": ["4.1", "3.2"] },
    { "id": 5, "tasks": ["6.1", "4.2", "4.3", "4.4", "4.5", "4.6", "4.7", "4.8", "4.9", "4.10", "4.11"] },
    { "id": 6, "tasks": ["7.1", "6.2", "6.3"] },
    { "id": 7, "tasks": ["8.1", "7.2", "7.3"] },
    { "id": 8, "tasks": ["9.1", "8.2"] },
    { "id": 9, "tasks": ["10.1", "9.2"] },
    { "id": 10, "tasks": ["11.1"] },
    { "id": 11, "tasks": ["12.1", "12.2"] }
  ]
}
```
