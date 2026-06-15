# Design Document

## Overview

This design specifies a single-file ESP32 Arduino sketch (`line_follower.ino`) implementing a competitive 4-sensor differential-drive line follower. The firmware is built around one overriding priority: **control-loop timing**. The sense-compute-actuate cycle targets 1000 Hz and must never be stalled by WiFi, WebSocket, telemetry, or UI work.

The design achieves this with a strictly ordered, fully non-blocking `loop()`:

```
read sensors → run PID → drive motors → service WiFi/WS → (gated) broadcast telemetry
```

All network and UI services are polled cooperatively each cycle. Telemetry is rate-limited by a `millis()` gate so the hot path runs free. Motor PWM uses the hardware LEDC peripheral (never `analogWrite()` or `delay()`), so actuation never busy-waits.

The deliverable is a single `.ino` file organized into a fixed section order, opening with a wiring-guide comment block and closing with a calibration-guide comment block, with no TODOs or placeholder stubs.

### Key Design Decisions

| Decision | Choice | Rationale |
| --- | --- | --- |
| Motor driver | L298N default; L293D / TB6612FNG documented as swaps | Most common hobby driver; alternatives need only pin/enable comments |
| Sensor mode | Digital default; `#define ANALOG_SENSORS` opt-in | Digital comparators are simplest; analog gives threshold tuning |
| PWM | ESP32 LEDC, 8-bit (0–255) @ 20 kHz | Hardware-timed, inaudible, non-blocking, matches 0–255 speed config |
| Drive | Forward-only differential | Competitive line following needs no reverse; simplifies lost-line logic |
| Error scale | Fixed −3.0 … +3.0 | Matches sensor weights {−3,−1,+1,+3} |
| Persistence | NVS via `Preferences.h` | Built-in flash key/value store, survives power cycle |
| Network | SoftAP + HTTP:80 + WebSocket:81 | Self-hosted tuning with no external infrastructure |

### External Library Dependencies

The user must install these libraries (the rest ship with the ESP32 Arduino core):

| Library | Source | Purpose |
| --- | --- | --- |
| `WiFi.h` | ESP32 core (bundled) | SoftAP |
| `WebServer.h` | ESP32 core (bundled) | HTTP server on port 80 |
| `Preferences.h` | ESP32 core (bundled) | NVS flash persistence |
| `WebSocketsServer` | **arduinoWebSockets by Links2004** (Library Manager) | WebSocket server on port 81 |
| `ArduinoJson` | **ArduinoJson by Benoit Blanchon** (Library Manager) | Parse inbound config JSON, serialize telemetry |

Both external libraries are installed via the Arduino IDE Library Manager. This dependency note is reproduced at the top of the wiring-guide comment block in the `.ino` file.

## Architecture

The firmware is a single translation unit, but it is logically partitioned into the modules below. Each maps to a banner-delimited section of the `.ino` file.

```mermaid
graph TD
    subgraph HotPath["Hot Path (every loop, ~1000 Hz)"]
        SENS[Sensor Module<br/>read 4 IR sensors]
        PID[PID Controller<br/>error → correction → L/R PWM]
        MOT[Motor Controller<br/>LEDC PWM out]
        SENS --> PID --> MOT
    end

    subgraph Services["Cooperative Services (every loop, non-blocking)"]
        WS[WiFi / WebServer / WebSocketsServer<br/>.handleClient / .loop]
        TEL[Telemetry Service<br/>40ms millis-gated broadcast]
    end

    CFG[(Config Store<br/>Config struct + NVS)]
    UI[Dashboard<br/>HTML string literal]

    MOT --> WS
    WS --> TEL
    WS -- inbound JSON --> CFG
    CFG -- live values --> PID
    CFG -- live values --> SENS
    TEL -- state JSON --> UI
    UI -- config / save / load --> WS
    CFG <--> NVS[(NVS Flash)]
```

### Loop Execution Model

```mermaid
sequenceDiagram
    participant L as loop()
    participant S as Sensor
    participant P as PID
    participant M as Motor
    participant N as WiFi/WS
    participant T as Telemetry

    loop every cycle (no delay)
        L->>L: loopStart = micros()
        L->>S: readSensors()
        L->>P: computePID(sensors)
        L->>M: setMotor(L), setMotor(R)
        L->>N: server.handleClient(); webSocket.loop()
        L->>L: loopHz from micros() delta
        alt millis() - lastTx >= 40
            L->>T: broadcastTelemetry()
        end
    end
```

The hot path (Sensor → PID → Motor) runs unconditionally and contains no I/O waits. Network servicing is a bounded poll. Telemetry is the only rate-limited stage and never runs more than ~25 times/second.

### File Section Order

The `.ino` is organized into these banner-delimited sections, in this exact order, each separated by `//══════ SECTIONNAME ══════`:

1. **PINS** — GPIO named constants for motors and sensors
2. **TUNING** — `Config` struct, defaults, validation ranges, `#define ANALOG_SENSORS` / `#define DEBUG`
3. **WIFI & SERVER** — SoftAP, `WebServer`, `WebSocketsServer`, event handlers
4. **SENSOR** — `readSensors()`
5. **PID** — `computePID()`, lost-line behaviors
6. **MOTOR** — LEDC setup, `setMotor()`, `stopAll()`
7. **WEB UI** — Dashboard HTML string literal
8. **SETUP & LOOP** — `setup()`, `loop()`, telemetry broadcast

The file begins with a **wiring-guide** comment block (ESP32 pin → component pin → function, plus library install notes) and ends with a **calibration-guide** comment block.

## Components and Interfaces

### PINS Section

Named `constexpr` / `#define` pin constants. Default L298N mapping avoids flash pins GPIO 6–11; analog sensors use ADC1 pins (GPIO 32–39) to avoid the ADC2/WiFi conflict.

```cpp
// ---- Motor driver: L298N (default) ----
constexpr uint8_t IN1 = 27;   // Left motor direction A
constexpr uint8_t IN2 = 26;   // Left motor direction B
constexpr uint8_t ENA = 14;   // Left motor enable / PWM
constexpr uint8_t IN3 = 25;   // Right motor direction A
constexpr uint8_t IN4 = 33;   // Right motor direction B
constexpr uint8_t ENB = 32;   // Right motor enable / PWM

// ---- Sensors S1..S4 (left → right) ----
// Digital default: any GPIO. Analog: must be ADC1 (32-39).
constexpr uint8_t S1 = 36;    // ADC1_CH0 (VP)
constexpr uint8_t S2 = 39;    // ADC1_CH3 (VN)
constexpr uint8_t S3 = 34;    // ADC1_CH6 (input-only)
constexpr uint8_t S4 = 35;    // ADC1_CH7 (input-only)
```

Comment block documents the swap-in alternatives:
- **L293D**: same IN1–IN4/EN wiring as L298N (drop-in).
- **TB6612FNG**: IN1/IN2→AIN1/AIN2, IN3/IN4→BIN1/BIN2, ENA/ENB→PWMA/PWMB, plus a `STBY` pin tied HIGH.

> Note: ENA/ENB share pins (32) with S2-region ADC in some layouts; the default table above keeps motor-enable pins and ADC1 sensor pins disjoint (ENB=32 conflicts with S-pins only if reused — documented constants keep them separate: sensors use 36/39/34/35, motors use 27/26/14/25/33/32).

### TUNING Section

Holds `Config`, defaults, validation ranges, and compile-time flags:

```cpp
// #define ANALOG_SENSORS   // uncomment for analog IR sensors
// #define DEBUG            // uncomment to enable Serial output
```

### WIFI & SERVER Section

```cpp
WebServer        server(80);
WebSocketsServer webSocket(81);

void startNetwork();                       // SoftAP + servers; port-conflict guard
void handleRoot();                         // serves Dashboard HTML
void onWsEvent(uint8_t num, WStype_t type, // inbound config/save/load
               uint8_t* payload, size_t len);
```

- `startNetwork()` brings up SoftAP `LineFollower` / `12345678` at `192.168.4.1`, registers `handleRoot()` on `/`, starts both servers. If HTTP port == WS port it aborts startup and emits a DEBUG port-conflict message.
- `onWsEvent()` handles inbound text frames: JSON config updates, `"save"`, and `"load"` commands.

### SENSOR Section

```cpp
struct SensorRead {
  bool     active[4];   // true = line detected (after blackLine inversion)
  uint16_t raw[4];      // digital 0/1 or analog 0..4095, for telemetry
};

SensorRead readSensors();
```

- Digital mode (default): `raw = digitalRead(pin)`, detection = `raw == LOW`-style comparator result.
- Analog mode (`ANALOG_SENSORS`): `raw = analogRead(pin)`, detection = `raw > Config.threshold`.
- `Config.blackLine == false` inverts the detection result.
- Called once per loop cycle.

### PID Section

```cpp
struct PidResult {
  float    error;       // -3.0 .. +3.0
  float    output;      // raw correction (Kp*e + Ki*i + Kd*d)
  uint8_t  leftPWM;     // 0 .. maxSpeed
  uint8_t  rightPWM;    // 0 .. maxSpeed
  bool     lineFound;   // false = Lost_Line
};

PidResult computePID(const SensorRead& s);
```

Carries static state `integral` and `lastError` across calls.

### MOTOR Section

```cpp
enum Side      : uint8_t { LEFT, RIGHT };
enum Direction : uint8_t { FWD, REV };   // REV defined but unused (forward-only)

void motorSetup();                              // ledcSetup + ledcAttachPin
void setMotor(Side side, Direction dir, uint8_t pwm);
void stopAll();                                 // both motors → 0
```

LEDC configuration:

| Channel | Output | Resolution | Frequency |
| --- | --- | --- | --- |
| 0 | ENA (left) | 8-bit (0–255) | 20 kHz |
| 1 | ENB (right) | 8-bit (0–255) | 20 kHz |

`setMotor()` sets the IN pins for direction and writes the clamped duty via `ledcWrite()`. Duty is constrained to 0–255 (the LEDC resolution range).

### WEB UI Section

A single `const char DASHBOARD[] PROGMEM = R"rawliteral( ... )rawliteral";` raw string literal. Served verbatim by `handleRoot()`. Detailed contents in Data Models below.

### SETUP & LOOP Section

```cpp
void setup();   // Serial(DEBUG), pins, motorSetup, Config load from NVS, startNetwork
void loop();    // ordered hot path + services + gated telemetry
void broadcastTelemetry();  // serialize state JSON, webSocket.broadcastTXT
```

## Data Models

### Config Struct

```cpp
struct Config {
  uint8_t baseSpeed;    // default 160
  uint8_t maxSpeed;     // default 220
  float   Kp;           // default 2.0
  float   Ki;           // default 0.0
  float   Kd;           // default 1.2
  uint16_t threshold;   // default 2048  (analog ADC compare point)
  bool    blackLine;    // default true  (line darker than surface)
  uint16_t lfMm;        // default 155   (display only, no control effect)
  float   turnMult;     // default 1.0   (steering aggressiveness)
  uint8_t lostBehavior; // default 0     (0 stop, 1 continue, 2 pivot)
};
```

### Field Validation Ranges

Each inbound value is range-checked. Out-of-range values are rejected; the field keeps its prior value and a DEBUG message is emitted.

| Field | Type | Default | Valid Range | Notes |
| --- | --- | --- | --- | --- |
| baseSpeed | uint8 | 160 | 0–255 | must be ≤ maxSpeed |
| maxSpeed | uint8 | 220 | 0–255 | PWM ceiling |
| Kp | float | 2.0 | 0.0–50.0 | proportional gain |
| Ki | float | 0.0 | 0.0–10.0 | integral gain |
| Kd | float | 1.2 | 0.0–50.0 | derivative gain |
| threshold | uint16 | 2048 | 0–4095 | 12-bit ADC range |
| blackLine | bool | true | 0/1 | line polarity |
| lfMm | uint16 | 155 | 50–500 | display only |
| turnMult | float | 1.0 | 0.0–5.0 | steering scale |
| lostBehavior | uint8 | 0 | 0/1/2 | enum |

### Sensor Weights and Error

Fixed weights map sensor index → position weight:

| Sensor | S1 | S2 | S3 | S4 |
| --- | --- | --- | --- | --- |
| Weight | −3 | −1 | +1 | +3 |

When ≥1 sensor active: `error = Σ(weight of active sensors) / (count of active sensors)`, bounded by construction to −3.0 … +3.0. When 0 active → Lost_Line.

### Inbound WebSocket Messages (Dashboard → Firmware)

| Message | Shape | Effect |
| --- | --- | --- |
| Config update | `{"baseSpeed":160,"Kp":2.0, ...}` (any subset of fields) | Parse, validate, apply live |
| Save | `{"cmd":"save"}` | Persist Config to NVS |
| Load | `{"cmd":"load"}` | Read Config from NVS, apply |

Invalid JSON → entire Config retained unchanged.

### Outbound Telemetry Message (Firmware → Dashboard)

Broadcast every ~40 ms:

```json
{
  "sensors":[true,false,false,true],
  "raw":[120,3800,3950,118],
  "error":-1.0,
  "output":-2.0,
  "leftPWM":158,
  "rightPWM":162,
  "hz":987,
  "line":true
}
```

`hz` is computed from `micros()` deltas of the control loop. `line` is `false` during Lost_Line.

### NVS Persistence Layout

`Preferences` namespace `"lf"`, one key per Config field (e.g. `baseSpeed`, `Kp`, `threshold`, …). `setup()` opens the namespace and, if a sentinel key (`"saved"`) exists, loads all fields; otherwise defaults remain.

### Dashboard UI Model

Single dark-themed (`#0f1117`, monospace) HTML page, no external assets/CDN/frameworks:

- **Left panel** — one labeled input per Config field, an **Apply** button (sends all field values as JSON over WS), and **Save** / **Load** buttons (send `{"cmd":...}`).
- **Right panel** — S1–S4 vertical bars with raw numeric values, a color-coded Error indicator across −3.0…+3.0 (green center → red extremes), PID output, leftPWM / rightPWM, loop Hz, and an `ON LINE` / `LOST LINE` status badge.
- **WebSocket JS** — connects to `ws://192.168.4.1:81`, updates right-panel readouts on each inbound message, and auto-reconnects on close with a backoff timer.

## Correctness Properties

*A property is a characteristic or behavior that should hold true across all valid executions of a system — essentially, a formal statement about what the system should do. Properties serve as the bridge between human-readable specifications and machine-verifiable correctness guarantees.*

The properties below apply to the **pure logic core** of this firmware: PID error/correction math, clamping, lost-line behavior, sensor detection mapping, config validation, and the JSON/NVS round-trips. These functions have clear input/output behavior and a large input space, so they benefit from 100+ generated inputs. The hardware, network, timing, and UI criteria are validated by smoke/integration/manual tests instead (see Testing Strategy). To enable host testing, the pure functions (`readSensors` mapping, `computePID`, validation, serialization, NVS access) are written to take their inputs as parameters/structs rather than reading globals or hardware directly, with thin hardware wrappers around them.

### Property 1: lfMm has no control effect

*For any* `Config` and any `SensorRead`, computing the PID result with `lfMm` set to one value produces identical `error`, `output`, `leftPWM`, and `rightPWM` as computing it with `lfMm` set to any other value (all other fields and state held equal).

**Validates: Requirements 2.4**

### Property 2: Sensor detection mapping and polarity inversion

*For any* array of 4 raw sensor values and any threshold, `readSensors` returns exactly 4 active flags where, in analog mode, each flag reflects the comparison of its raw value to the threshold; and the active flags produced with `blackLine = false` are the elementwise logical negation of those produced with `blackLine = true` for the same raw inputs.

**Validates: Requirements 3.1, 3.3, 3.4**

### Property 3: Error is the weighted mean of active sensors within range

*For any* sensor-active mask with at least one active sensor, the computed `Error` equals the sum of the weights {−3,−1,+1,+3} of the active sensors divided by the count of active sensors, and the result always lies within −3.0 to +3.0.

**Validates: Requirements 4.1, 4.2**

### Property 4: Correction follows the PID formula

*For any* `Error`, `integral`, `lastError`, and gains `Kp`, `Ki`, `Kd`, the computed correction equals `Kp×Error + Ki×integral + Kd×(Error − lastError)` within floating-point tolerance.

**Validates: Requirements 4.3**

### Property 5: Integral term stays clamped

*For any* sequence of error values fed to the controller, the accumulated integral term always remains within the range −50 to +50.

**Validates: Requirements 4.4**

### Property 6: lastError is updated to the current error

*For any* computed `Error`, after a PID computation completes the controller's stored `lastError` equals that `Error`.

**Validates: Requirements 4.5**

### Property 7: Differential PWM formula and clamping

*For any* `baseSpeed`, `maxSpeed`, correction, and `turnMult`, the `leftPWM` equals `clamp(baseSpeed + correction×turnMult, 0, maxSpeed)` and `rightPWM` equals `clamp(baseSpeed − correction×turnMult, 0, maxSpeed)`, and both outputs always lie within 0 to `maxSpeed`.

**Validates: Requirements 4.6, 4.7**

### Property 8: Lost-line behavior 0 stops both motors

*For any* prior controller state, when a Lost_Line condition occurs with `lostBehavior = 0`, both `leftPWM` and `rightPWM` are 0.

**Validates: Requirements 4.8**

### Property 9: Lost-line behavior 1 steers on last error

*For any* prior controller state, when a Lost_Line condition occurs with `lostBehavior = 1`, the resulting `leftPWM` and `rightPWM` equal those produced by a normal computation using `lastError` as the current `Error`.

**Validates: Requirements 4.9**

### Property 10: Lost-line behavior 2 pivots toward last error

*For any* non-zero `lastError`, when a Lost_Line condition occurs with `lostBehavior = 2`, the controller drives the outer motor and sets the inner motor to 0, with the driven side determined by the sign of `lastError`.

**Validates: Requirements 4.10**

### Property 11: Motor duty is constrained to the LEDC resolution range

*For any* requested PWM value, including values outside the valid range, the duty actually written to the LEDC channel is clamped to 0 to 255.

**Validates: Requirements 5.5**

### Property 12: Config update applies present fields and leaves others unchanged

*For any* valid JSON object containing a subset of `Config` fields with in-range values, after applying it each present field equals the sent value and every absent field retains its prior value.

**Validates: Requirements 7.1**

### Property 13: Invalid JSON leaves config unchanged

*For any* malformed JSON input, the `Config` after attempting to parse it is identical to the `Config` before.

**Validates: Requirements 7.3**

### Property 14: Out-of-range values are rejected

*For any* `Config` field assigned a value outside its valid range, after applying the update that field retains its prior value, while in-range values for the same field are accepted.

**Validates: Requirements 7.4**

### Property 15: Telemetry serialization is complete and faithful

*For any* firmware state, the serialized telemetry message parses as valid JSON and contains the keys `sensors`, `raw`, `error`, `output`, `leftPWM`, `rightPWM`, `hz`, and `line`, with values matching the source state.

**Validates: Requirements 8.1**

### Property 16: Config NVS save/load round-trip

*For any* valid `Config`, saving it to NVS and then loading it back yields a `Config` equal to the original across all fields.

**Validates: Requirements 9.1, 9.2**

## Error Handling

| Condition | Detection | Handling |
| --- | --- | --- |
| Lost line (0 sensors active) | `count == 0` in PID | Apply `lostBehavior`: 0 stop, 1 continue on lastError, 2 pivot toward sign(lastError) (right if 0) |
| Invalid inbound JSON | `deserializeJson` returns error | Discard message; retain current Config; DEBUG-log parse error |
| Config value out of range | Per-field range check | Reject that field, keep prior value, DEBUG-log rejection; other valid fields in same message still apply |
| `baseSpeed > maxSpeed` | Cross-field check on apply | Reject baseSpeed update (or clamp to maxSpeed); DEBUG-log |
| HTTP port == WS port | Compared in `startNetwork()` | Abort network startup; DEBUG-log port-conflict; firmware continues control loop offline |
| No saved config in NVS | Sentinel key absent at boot | Fall back to compiled defaults |
| PWM out of LEDC range | Clamp in `setMotor()` | Constrain duty to 0–255 before `ledcWrite` |
| WebSocket disconnect | WS event `DISCONNECTED` | Server drops client; Dashboard JS auto-reconnects with backoff |
| Motor command during lost line | Handled by lost-line logic | `stopAll()` for behavior 0 prevents runaway |

Principles:
- The control loop never aborts on a network/UI error; services fail soft and the hot path keeps running.
- All diagnostics are DEBUG-gated and never emitted from the hot path when `DEBUG` is undefined.
- Validation is defensive at the Config boundary so bad over-the-air input can never push the controller into an unsafe state.

## Testing Strategy

Hardware firmware cannot be fully unit-tested on the target, so testing is layered and pragmatic. The pure logic is factored out of the hardware/network shells so it can be exercised on a host.

### 1. Compile Verification

- Verify the sketch compiles for an ESP32 board using `arduino-cli compile --fqbn esp32:esp32:esp32` if `arduino-cli` is available, with the required libraries (`arduinoWebSockets`, `ArduinoJson`) installed.
- Compile both configurations: default (digital) and with `ANALOG_SENSORS` defined, and with/without `DEBUG`.
- This is the primary automated gate for the full `.ino`; if `arduino-cli` is unavailable, document the manual IDE-compile step.

### 2. Property-Based Tests (pure logic core)

- Use a host-side property-based testing harness for the extracted pure functions. Recommended: compile the logic functions into a small native test target and use a C++ PBT library (e.g. **RapidCheck**), or mirror the logic in a host language with an established PBT library (e.g. **fast-check** for a JS/TS port, **Hypothesis** for a Python port) when a native C++ toolchain is not set up.
- Implement each of Properties 1–16 as a **single** property-based test.
- Run a **minimum of 100 iterations** per property.
- Tag each test with a comment referencing its design property:
  `// Feature: esp32-line-follower, Property 7: Differential PWM formula and clamping`
- Generators must cover edge cases called out in prework: `raw == threshold` boundary, `lastError == 0.0`, out-of-range config values, empty/garbage JSON strings, and clamp boundaries (values below 0 and above maxSpeed/255).

### 3. Example / Edge-Case Unit Tests

- Config defaults equal the specified values (2.2).
- `stopAll()` writes 0 duty to both channels (5.4).
- Port-conflict abort path emits DEBUG and skips network start (6.4).
- Startup with a saved sentinel loads persisted values (9.3); without it, defaults are used (9.4).
- Lost-line behavior 2 with `lastError == 0.0` pivots right: rightPWM > 0, leftPWM == 0 (4.11).

### 4. Integration Tests (on-device or with running firmware)

- Connect to SoftAP and confirm IP `192.168.4.1` (6.1).
- HTTP GET `/` returns the dashboard HTML (6.2); WebSocket client connects on port 81 (6.3).
- Send a config frame and confirm live application without reboot (7.2); Save/Load round-trip through the UI (10.4).
- Confirm telemetry broadcasts are spaced at roughly the 40 ms interval and that reported `hz` tracks the real loop rate (8.2, 8.3).
- Confirm the dashboard updates readouts on telemetry and auto-reconnects after a server restart (10.6, 6.6).

### 5. Smoke / Static Review Checks

- Single `.ino`, correct banner section order, wiring/calibration comment blocks present, no TODOs (1.1–1.5).
- No pin constant in GPIO 6–11; analog pins are ADC1-capable (1.6, 1.7).
- No `analogWrite()`, no `delay()`; all `Serial` calls are inside `DEBUG` guards (5.1, 11.4, 11.5).
- Dashboard HTML has no CDN/external/framework references (10.1, 10.2).
- `loop()` body executes in the order sensors → PID → motors → service → gated telemetry (11.2).

### 6. On-Device Calibration Verification

- Set the analog threshold against the actual track (per the closing calibration guide).
- Tune `Kp`, then `Ki`, then `Kd` in order and observe behavior on the live dashboard.
- Verify each lost-line behavior (0/1/2) by lifting the robot off the line.
- Confirm the loop frequency readout is near the 1000 Hz target under live network load (11.6, 11.7).
