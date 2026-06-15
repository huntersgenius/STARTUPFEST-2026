# Building & Flashing `line_follower.ino`

This document covers how to compile and upload the ESP32 line-follower firmware.
The sketch has been **verified to compile** with `arduino-cli` 1.3.1 against the
ESP32 Arduino core 3.3.10 (see Section 6 for the full result). The manual
Arduino IDE steps, the `arduino-cli` commands, the compatibility fixes applied
for the modern toolchain, and a static-review summary of the hard constraints
are all documented below.

> The deliverable is the single sketch `line_follower.ino`. The `test/` folder is
> NOT part of the firmware build — it holds the mirrored pure-logic core
> (`logic_core.hpp`) and the host property tests (see `test/README.md`).

---

## 1. Prerequisites

### 1.1 ESP32 board package (Arduino IDE Boards Manager)

1. Open **File → Preferences**.
2. In **Additional Boards Manager URLs**, add the ESP32 package index URL:
   - Classic / 2.x core:
     `https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json`
   - Modern / official equivalent (3.x core):
     `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. Open **Tools → Board → Boards Manager…**, search for **esp32** (by Espressif
   Systems), and install it.
4. Select an ESP32 board under **Tools → Board → ESP32 Arduino** (e.g.
   *ESP32 Dev Module*).

### 1.2 Required libraries (Arduino IDE Library Manager)

Open **Tools → Manage Libraries…** and install:

| Library | Author | Purpose |
| --- | --- | --- |
| **arduinoWebSockets** | **Markus Sattler (Links2004)** | WebSocket server on port 81 |
| **ArduinoJson** | **Benoit Blanchon** | Inbound config parsing + telemetry serialization |

The remaining headers ship with the ESP32 Arduino core and need no separate
install: `WiFi.h`, `WebServer.h`, `Preferences.h`.

---

## 2. Manual compile / upload with the Arduino IDE

1. Open `line_follower.ino` in the Arduino IDE.
2. Install the ESP32 board package and the two libraries above (Section 1).
3. Select your ESP32 board under **Tools → Board** and the correct serial
   **Port**.
4. Click **Verify** (✓) to compile.
5. Connect the ESP32 over USB and click **Upload** (→) to flash.
6. After boot, connect to the WiFi AP **`LineFollower`** (password `12345678`)
   and browse to **http://192.168.4.1** for the dashboard.

---

## 3. Compile with `arduino-cli`

One-time setup:

```sh
# Add the ESP32 board index and install the core
arduino-cli config init
arduino-cli config add board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
arduino-cli core update-index
arduino-cli core install esp32:esp32

# Install the two external libraries (one command)
arduino-cli lib install "ArduinoJson" "WebSockets"   # WebSockets = arduinoWebSockets by Links2004
```

> **Sketch-folder requirement:** `arduino-cli` (like the Arduino IDE) requires
> the main `.ino` file to live inside a folder of the **same name**. The
> canonical deliverable is the single `line_follower.ino` at the project root;
> to build it, copy it into a matching-named folder (`line_follower/`) or open
> it in the Arduino IDE.
>
> ```sh
> # copy the sketch into a matching-named folder, then compile that folder
> mkdir line_follower
> copy line_follower.ino line_follower\line_follower.ino
> ```

Default build (digital sensors, no debug):

```sh
arduino-cli compile --fqbn esp32:esp32:esp32 path\to\line_follower
```

Upload (replace the port):

```sh
arduino-cli upload -p COM3 --fqbn esp32:esp32:esp32 path\to\line_follower
```

### 3.1 Compiling the build variants

The two compile-time flags live near the top of the **TUNING** section of
`line_follower.ino`, both commented out by default:

```cpp
// #define ANALOG_SENSORS   // uncomment for analog IR sensors
// #define DEBUG            // uncomment to enable Serial output
```

There are three variants worth gating (Requirements 1.1, 5.1, 11.4, 11.5):

| Variant | How to enable | What it exercises |
| --- | --- | --- |
| **Default (digital, release)** | both `#define`s left commented | `digitalRead` sensor path; no Serial emitted |
| **`ANALOG_SENSORS`** | uncomment `#define ANALOG_SENSORS` | `analogRead` + threshold compare path |
| **`DEBUG`** | uncomment `#define DEBUG` | `LF_LOG`/`Serial` diagnostics compiled in |

Toggle the relevant `#define`(s) and re-run the `arduino-cli compile` command
above (against the `line_follower/` folder) for each variant. (`arduino-cli` has
no clean per-sketch `-D` macro flag across all core versions, so toggling the
in-file `#define`s is the portable way to gate the variants.)

---

## 4. ESP32 core LEDC API note (2.x vs 3.x)

The **MOTOR** section supports **both** LEDC APIs and selects between them at
compile time using an `ESP_ARDUINO_VERSION` guard, so no manual edits are needed
on either core.

Legacy **2.x** channel-based API:

```cpp
ledcSetup(channel, freq, resolution_bits);   // configure a channel timer
ledcAttachPin(gpio, channel);                 // route a GPIO to that channel
ledcWrite(channel, duty);                      // set the duty
```

Modern **3.x** pin-based API:

```cpp
ledcAttach(gpio, freq, resolution_bits);      // combines setup + attach
ledcWrite(gpio, duty);                          // duty is keyed by GPIO, not channel
```

Both paths are already present in `motorSetup()` / `setMotor()` / `stopAll()`,
guarded by `ESP_ARDUINO_VERSION`, so the sketch builds unchanged on cores 2.x
and 3.x.

---

## 5. Host property tests

The pure logic of the sketch (config validation, sensor mapping, PID math, PWM
clamping, telemetry serialization, NVS round-trip) is mirrored into
`test/logic_core.hpp` and exercised by host-side property tests. These are
independent of the firmware build. See **`test/README.md`** for how to build and
run them (and the note that `logic_core.hpp` must be kept in sync with the
`.ino` pure functions).

---

## 6. Compile result & static-review summary

### 6.1 Verified compile (`arduino-cli`)

The sketch **compiles successfully** with `arduino-cli` 1.3.1 against the ESP32
Arduino core 3.3.10, ArduinoJson 7.4.3, and WebSockets (arduinoWebSockets by
Links2004) 2.7.2, for the `esp32:esp32:esp32` board (ESP32 Dev Module):

| Variant | Result | Usage |
| --- | --- | --- |
| **Default** (digital sensors, no debug) | **SUCCESS** | Sketch uses 979730 bytes (74%) of program storage; global variables use 48728 bytes (14%) of dynamic memory. |
| **`DEBUG` + `ANALOG_SENSORS`** | **SUCCESS** | Sketch uses 1001738 bytes (76%) of program storage; 48840 bytes (14%) of RAM. |

### 6.2 Compatibility notes / fixes applied

Three adjustments let the sketch compile cleanly against the modern toolchain
while staying dual-path for older cores (so a reader on a 2.x core understands
the structure):

- **Includes at the top.** The library `#include` directives are placed at the
  **top** of the file (before all use), so ArduinoJson's `JsonDocument` type is
  defined before `applyConfigUpdate` references it.
- **Forward-declaration block near the top.** A block of forward declarations
  (`struct SensorRead` / `PidResult` / `TelemetryState` / `ConfigKV`; `enum
  Side` / `Direction`) sits near the top so the Arduino auto-generated function
  prototypes — which the build inserts before the first function — can see those
  types. This is required because the deliverable keeps the fixed section order,
  with the types defined later in the file.
- **Dual LEDC API in the MOTOR section.** The MOTOR code supports **both** the
  ESP32 core 3.x LEDC API (`ledcAttach` / `ledcWrite`-by-pin) and the legacy 2.x
  API (`ledcSetup` / `ledcAttachPin` / `ledcWrite`-by-channel), selected via an
  `ESP_ARDUINO_VERSION` guard — no manual edits are needed on either core.
- **ArduinoJson 7 idioms.** The file uses v7 idioms (the elastic `JsonDocument`,
  `doc["x"].to<JsonArray>()`), which also work conceptually with v6-era code but
  target v7 as installed.

### 6.3 Static-review summary

The compile is complemented by a static review against the hard constraints
(IDE diagnostics were clean — no errors/warnings reported). Findings:

| Constraint | Requirement | Result |
| --- | --- | --- |
| Single `.ino`, no TODO/placeholder markers | 1.1 | PASS — no `TODO`/`FIXME`/`PLACEHOLDER`/`TBD` found |
| 8 banner sections in order (PINS → TUNING → WIFI & SERVER → SENSOR → PID → MOTOR → WEB UI → SETUP & LOOP) | 1.2, 1.3 | PASS — exact order confirmed |
| Wiring-guide header + calibration-guide footer present | 1.4, 1.5 | PASS |
| No pin constant in GPIO 6–11; analog sensors on ADC1 (32–39) | 1.6, 1.7 | PASS — motors 27/26/14/25/33/32, sensors 36/39/34/35 |
| No `analogWrite()`; all motor PWM via LEDC | 5.1 | PASS — only mentioned in comments; uses the LEDC API (dual-path `ledcSetup`/`ledcAttachPin`/`ledcWrite` and `ledcAttach`/`ledcWrite` via `ESP_ARDUINO_VERSION`) |
| No `delay()` anywhere | 11.4 | PASS — only mentioned in comments |
| All `Serial` output DEBUG-gated | 11.5 | PASS — `Serial.printf` only inside `#ifdef DEBUG` (`LF_LOG` macro); `Serial.begin` inside `#ifdef DEBUG` in `setup()` |
| Dashboard has no CDN/external/framework loads | 10.1 | PASS — no `src=`/`cdn`/`bootstrap`/`jquery`; only local `ws://<host>:81` and a docs-only `http://192.168.4.1` in the footer comment |
| Includes present and consistent | — | PASS — `WiFi.h`, `WebServer.h`, `ArduinoJson.h`, `WebSocketsServer.h`, `Preferences.h` |
| `DASHBOARD` forward decl matches definition | — | PASS — `extern const char DASHBOARD[] PROGMEM;` ↔ `const char DASHBOARD[] PROGMEM = R"rawliteral(...`  |
| Function signatures match call sites (`computePID`, `setMotor`, `applyConfigUpdate`) | — | PASS |
| `ANALOG_SENSORS` branches consistent (`readSensors` raw fill + `setup` pinMode) | 3.2, 3.3 | PASS — both gated by the same flag, no dangling reference |
| No duplicate symbol definitions | — | PASS |

No compile-blocking issues were found, and the sketch compiles successfully (see
Section 6.1), so `line_follower.ino` was left functionally unchanged.
