/*
  ═══════════════════════════════════════════════════════════════════════════
  ESP32 4-SENSOR DIFFERENTIAL-DRIVE LINE FOLLOWER  —  WIRING GUIDE
  ═══════════════════════════════════════════════════════════════════════════

  Competitive PID line follower for the ESP32. Single-file Arduino sketch with a
  1000 Hz non-blocking control loop, a WiFi SoftAP tuning dashboard (HTTP :80 +
  WebSocket :81), and flash-backed (NVS) configuration persistence.

  ---------------------------------------------------------------------------
  REQUIRED LIBRARIES (install via Arduino IDE → Tools → Manage Libraries…)
  ---------------------------------------------------------------------------
    • arduinoWebSockets  by Markus Sattler (Links2004)   — WebSocket server :81
    • ArduinoJson        by Benoit Blanchon                — config/telemetry JSON
  The rest ship with the ESP32 Arduino core: WiFi.h, WebServer.h, Preferences.h.

  ---------------------------------------------------------------------------
  WIRING  —  ESP32 pin  →  component pin  →  function
  ---------------------------------------------------------------------------
  Motor driver: L298N (DEFAULT TARGET)
    GPIO 27  →  IN1   →  Left motor direction A
    GPIO 26  →  IN2   →  Left motor direction B
    GPIO 14  →  ENA   →  Left motor enable / PWM (LEDC ch 0)
    GPIO 25  →  IN3   →  Right motor direction A
    GPIO 33  →  IN4   →  Right motor direction B
    GPIO 32  →  ENB   →  Right motor enable / PWM (LEDC ch 1)
    5V/VIN   →  +5V logic   (motor supply to L298N VS; common GND with ESP32)
    GND      →  GND   →  Common ground (battery − , ESP32 GND, driver GND)

  IR sensors S1..S4 (physical left → right). ADC1 pins so analog mode never
  collides with WiFi (which uses ADC2):
    GPIO 36 (VP, ADC1_CH0)  →  S1 OUT  →  Leftmost sensor
    GPIO 39 (VN, ADC1_CH3)  →  S2 OUT  →  Left-center sensor
    GPIO 34 (ADC1_CH6)      →  S3 OUT  →  Right-center sensor
    GPIO 35 (ADC1_CH7)      →  S4 OUT  →  Rightmost sensor
    3V3      →  VCC   →  Sensor power
    GND      →  GND   →  Sensor ground

  ---------------------------------------------------------------------------
  MOTOR DRIVER SWAP NOTES
  ---------------------------------------------------------------------------
  • L293D       : drop-in. Same IN1–IN4 / ENA / ENB wiring as the L298N above.
  • TB6612FNG   : remap pins — IN1/IN2 → AIN1/AIN2, IN3/IN4 → BIN1/BIN2,
                  ENA/ENB → PWMA/PWMB, and tie the STBY pin HIGH to enable.

  Note: all GPIOs above avoid the flash pins GPIO 6–11, and motor pins and the
  ADC1 sensor pins are kept on disjoint GPIOs.
  ═══════════════════════════════════════════════════════════════════════════
*/

// ---------------------------------------------------------------------------
// LIBRARY INCLUDES (moved to the top of the file so they precede ALL use).
// These must come before the TUNING section, which uses JsonDocument in
// applyConfigUpdate(); placing them later left JsonDocument undefined there.
//   • WiFi.h / WebServer.h / Preferences.h — ship with the ESP32 Arduino core
//   • ArduinoJson      — config parsing + telemetry serialization
//   • arduinoWebSockets — WebSocket server (:81)
// ---------------------------------------------------------------------------
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <WebSocketsServer.h>
#include <Preferences.h>

// ---------------------------------------------------------------------------
// FORWARD TYPE DECLARATIONS
// The Arduino build auto-generates function prototypes and inserts them before
// the first function definition (defaultConfig() in TUNING). Several functions
// have signatures using types defined later in the file (SENSOR/PID/MOTOR/
// WIFI & SERVER sections). Forward-declaring those types here makes the
// generated prototypes valid without disturbing the section order below.
// ---------------------------------------------------------------------------
struct Config;
struct SensorRead;
struct PidResult;
struct TelemetryState;
struct ConfigKV;
enum Side : uint8_t;
enum Direction : uint8_t;

//══════ PINS ══════

// GPIO assignment notes:
//  • None of the constants below fall in the flash-reserved range GPIO 6–11.
//  • Motor pins (27, 26, 14, 25, 33, 32) and sensor pins (36, 39, 34, 35) are
//    kept on disjoint GPIOs so motor enable lines never collide with sensors.
//  • Sensors use only ADC1 pins (GPIO 32–39); ADC1 stays usable while WiFi is
//    active (WiFi reserves ADC2), so analog sensor reads never conflict.

// ---- Motor driver: L298N (default) ----
constexpr uint8_t IN1 = 27;   // Left motor  direction A  → L298N IN1
constexpr uint8_t IN2 = 26;   // Left motor  direction B  → L298N IN2
constexpr uint8_t ENA = 14;   // Left motor  enable / PWM → L298N ENA (LEDC ch 0)
constexpr uint8_t IN3 = 25;   // Right motor direction A  → L298N IN3
constexpr uint8_t IN4 = 33;   // Right motor direction B  → L298N IN4
constexpr uint8_t ENB = 32;   // Right motor enable / PWM → L298N ENB (LEDC ch 1)

// ---- IR sensors S1..S4 (physical left → right) ----
// Analog mode requires ADC1 pins; all four below are ADC1-capable (GPIO 32–39).
constexpr uint8_t S1 = 36;    // Leftmost      sensor OUT → ESP32 GPIO36 (VP, ADC1_CH0)
constexpr uint8_t S2 = 39;    // Left-center   sensor OUT → ESP32 GPIO39 (VN, ADC1_CH3)
constexpr uint8_t S3 = 34;    // Right-center  sensor OUT → ESP32 GPIO34 (ADC1_CH6, input-only)
constexpr uint8_t S4 = 35;    // Rightmost     sensor OUT → ESP32 GPIO35 (ADC1_CH7, input-only)

//══════ TUNING ══════

// ---------------------------------------------------------------------------
// COMPILE-TIME FLAGS
// ---------------------------------------------------------------------------
// Digital sensors and non-debug builds are the DEFAULTS (both left commented).
//   • Uncomment ANALOG_SENSORS to read the IR sensors as analog ADC values and
//     compare each raw reading to Config.threshold (see SENSOR section).
//   • Uncomment DEBUG to enable all Serial diagnostics (config rejections, port
//     conflicts, …). When DEBUG is undefined NO Serial output is emitted — the
//     hot path stays silent.
// #define ANALOG_SENSORS   // uncomment for analog IR sensors
// #define DEBUG            // uncomment to enable Serial output

// DEBUG-gated logging. Expands to nothing (and emits no code) when DEBUG is
// undefined, so the hot path never touches Serial in a release build.
#ifdef DEBUG
  #define LF_LOG(...)  Serial.printf(__VA_ARGS__)
#else
  #define LF_LOG(...)  ((void)0)
#endif

// ---------------------------------------------------------------------------
// Config — the single tuning struct holding every adjustable parameter.
// ---------------------------------------------------------------------------
struct Config {
  uint8_t  baseSpeed;     // default 160   cruising PWM
  uint8_t  maxSpeed;      // default 220   PWM ceiling
  float    Kp;            // default 2.0   proportional gain
  float    Ki;            // default 0.0   integral gain
  float    Kd;            // default 1.2   derivative gain
  uint16_t threshold;     // default 2048  analog ADC compare point
  bool     blackLine;     // default true  line darker than surface
  uint16_t lfMm;          // default 155   sensor-array width (display only)
  float    turnMult;      // default 1.0   steering aggressiveness
  uint8_t  lostBehavior;  // default 0     0 stop, 1 continue, 2 pivot
};

// Built-in defaults, used at boot when NVS holds no saved configuration.
inline Config defaultConfig() {
  Config c;
  c.baseSpeed    = 160;
  c.maxSpeed     = 220;
  c.Kp           = 2.0f;
  c.Ki           = 0.0f;
  c.Kd           = 1.2f;
  c.threshold    = 2048;
  c.blackLine    = true;
  c.lfMm         = 155;
  c.turnMult     = 1.0f;
  c.lostBehavior = 0;
  return c;
}

// ---------------------------------------------------------------------------
// FIELD VALIDATION RANGES   (inbound over-the-air values are range-checked;
// out-of-range values are rejected, the field keeps its prior value, and a
// DEBUG message is emitted.)
// ---------------------------------------------------------------------------
//   Field        | Type    | Default | Valid Range          | Notes
//   -------------+---------+---------+----------------------+-----------------
//   baseSpeed    | uint8   | 160     | 0–255 (≤ maxSpeed)   | cruising PWM
//   maxSpeed     | uint8   | 220     | 0–255                | PWM ceiling
//   Kp           | float   | 2.0     | 0.0–50.0             | proportional gain
//   Ki           | float   | 0.0     | 0.0–10.0             | integral gain
//   Kd           | float   | 1.2     | 0.0–50.0             | derivative gain
//   threshold    | uint16  | 2048    | 0–4095               | 12-bit ADC range
//   blackLine    | bool    | true    | 0/1                  | line polarity
//   lfMm         | uint16  | 155     | 50–500               | display only
//   turnMult     | float   | 1.0     | 0.0–5.0              | steering scale
//   lostBehavior | uint8   | 0       | 0/1/2                | enum
// ---------------------------------------------------------------------------

// Pure per-field range check. Returns true when `value` lies within the static
// valid range for the field named `name`. The baseSpeed ≤ maxSpeed cross-field
// rule is NOT checked here (it depends on other fields) — see applyConfigUpdate.
// Unknown field names return false. Behaviour is mirrored in test/logic_core.hpp.
inline bool validateField(const char* name, float value) {
  if (strcmp(name, "baseSpeed")    == 0) return value >= 0.0f   && value <= 255.0f;
  if (strcmp(name, "maxSpeed")     == 0) return value >= 0.0f   && value <= 255.0f;
  if (strcmp(name, "Kp")           == 0) return value >= 0.0f   && value <= 50.0f;
  if (strcmp(name, "Ki")           == 0) return value >= 0.0f   && value <= 10.0f;
  if (strcmp(name, "Kd")           == 0) return value >= 0.0f   && value <= 50.0f;
  if (strcmp(name, "threshold")    == 0) return value >= 0.0f   && value <= 4095.0f;
  if (strcmp(name, "blackLine")    == 0) return value == 0.0f   || value == 1.0f;
  if (strcmp(name, "lfMm")         == 0) return value >= 50.0f  && value <= 500.0f;
  if (strcmp(name, "turnMult")     == 0) return value >= 0.0f   && value <= 5.0f;
  if (strcmp(name, "lostBehavior") == 0) return value == 0.0f   || value == 1.0f || value == 2.0f;
  return false;
}

// Apply a parsed JSON config update onto `cfg`. Only fields that are present in
// the document AND pass validateField (plus the baseSpeed ≤ maxSpeed cross-check)
// are applied; every other field retains its prior value. Rejections are
// DEBUG-logged. maxSpeed is processed before baseSpeed so the cross-check uses
// the updated ceiling when both arrive together. Mirrored in test/logic_core.hpp.
// Uses ArduinoJson 7 idioms: an elastic JsonDocument, doc.containsKey(),
// and doc["x"].as<float>() (all current in v7).
inline void applyConfigUpdate(Config& cfg, const JsonDocument& doc) {
  // maxSpeed first — establishes the ceiling the baseSpeed cross-check uses.
  if (doc.containsKey("maxSpeed")) {
    float v = doc["maxSpeed"].as<float>();
    if (validateField("maxSpeed", v)) cfg.maxSpeed = (uint8_t)v;
    else LF_LOG("[cfg] reject maxSpeed=%.3f (range 0-255)\n", v);
  }
  if (doc.containsKey("baseSpeed")) {
    float v = doc["baseSpeed"].as<float>();
    if (validateField("baseSpeed", v) && v <= (float)cfg.maxSpeed) cfg.baseSpeed = (uint8_t)v;
    else LF_LOG("[cfg] reject baseSpeed=%.3f (range 0-255, must be <= maxSpeed %u)\n", v, cfg.maxSpeed);
  }
  if (doc.containsKey("Kp")) {
    float v = doc["Kp"].as<float>();
    if (validateField("Kp", v)) cfg.Kp = v;
    else LF_LOG("[cfg] reject Kp=%.3f (range 0.0-50.0)\n", v);
  }
  if (doc.containsKey("Ki")) {
    float v = doc["Ki"].as<float>();
    if (validateField("Ki", v)) cfg.Ki = v;
    else LF_LOG("[cfg] reject Ki=%.3f (range 0.0-10.0)\n", v);
  }
  if (doc.containsKey("Kd")) {
    float v = doc["Kd"].as<float>();
    if (validateField("Kd", v)) cfg.Kd = v;
    else LF_LOG("[cfg] reject Kd=%.3f (range 0.0-50.0)\n", v);
  }
  if (doc.containsKey("threshold")) {
    float v = doc["threshold"].as<float>();
    if (validateField("threshold", v)) cfg.threshold = (uint16_t)v;
    else LF_LOG("[cfg] reject threshold=%.3f (range 0-4095)\n", v);
  }
  if (doc.containsKey("blackLine")) {
    float v = doc["blackLine"].as<float>();
    if (validateField("blackLine", v)) cfg.blackLine = (v != 0.0f);
    else LF_LOG("[cfg] reject blackLine=%.3f (must be 0 or 1)\n", v);
  }
  if (doc.containsKey("lfMm")) {
    float v = doc["lfMm"].as<float>();
    if (validateField("lfMm", v)) cfg.lfMm = (uint16_t)v;
    else LF_LOG("[cfg] reject lfMm=%.3f (range 50-500)\n", v);
  }
  if (doc.containsKey("turnMult")) {
    float v = doc["turnMult"].as<float>();
    if (validateField("turnMult", v)) cfg.turnMult = v;
    else LF_LOG("[cfg] reject turnMult=%.3f (range 0.0-5.0)\n", v);
  }
  if (doc.containsKey("lostBehavior")) {
    float v = doc["lostBehavior"].as<float>();
    if (validateField("lostBehavior", v)) cfg.lostBehavior = (uint8_t)v;
    else LF_LOG("[cfg] reject lostBehavior=%.3f (must be 0, 1 or 2)\n", v);
  }
}

// Live runtime configuration shared across the firmware (sensor detection, PID,
// network handlers all read/update this single instance). Seeded with the
// built-in defaults; setup() overwrites it from NVS when a saved config exists.
Config cfg = defaultConfig();

//══════ WIFI & SERVER ══════

// External libraries (install via Arduino IDE Library Manager):
//   • ArduinoJson        — inbound config parsing (applyConfigUpdate, TUNING)
//                          AND outbound telemetry serialization (below).
//   • arduinoWebSockets  — the WebSocket server used to broadcast telemetry.
// ArduinoJson is included here because this section owns all JSON I/O; the
// TUNING-section applyConfigUpdate also depends on its JsonDocument type.
// WiFi.h (SoftAP) and WebServer.h (HTTP :80) ship with the ESP32 Arduino core.
// NOTE: the #include directives for these libraries were moved to the TOP of
// the file (see the LIBRARY INCLUDES block) so JsonDocument is defined before
// the TUNING-section applyConfigUpdate uses it.

// ---------------------------------------------------------------------------
// HTTP server on port 80 (Requirement 6.2) and WebSocket server on port 81
// (Requirement 6.3). Both are declared now so the handlers and the telemetry
// broadcaster below can reference them. The HTTP server serves the embedded
// dashboard from handleRoot(); the WebSocket server carries bidirectional
// config/telemetry traffic. Their lifecycle is driven by startNetwork() below
// (begin + route/event registration) and serviceNetwork() (per-cycle polling),
// which loop() (task 11.1) calls. broadcastTelemetry() (above) pushes frames
// out with webSocket.broadcastTXT().
// ---------------------------------------------------------------------------
WebServer        server(80);
WebSocketsServer webSocket(81);

// ---------------------------------------------------------------------------
// loopHz — most recent Control_Loop frequency in Hz, measured from micros()
// deltas (Requirement 8.3). It is WRITTEN by loop() (task 11.1) in the hot path
// and READ here for telemetry, so it is declared volatile. Telemetry reports
// whatever value loop() last published.
// ---------------------------------------------------------------------------
volatile uint32_t loopHz = 0;

// ---------------------------------------------------------------------------
// CONFIG PERSISTENCE (NVS)
//
// Flash-backed save/load of the runtime Config via the ESP32 Preferences
// library (NVS key/value store). The SoftAP / HTTP / WebSocket servers and the
// inbound save/load WebSocket commands that DRIVE these functions are added in
// a later task; this subsection implements only the persistence primitives and
// the pure round-trip core they delegate to.
//
// NVS LAYOUT (namespace "lf"): one key per Config field, written with the
// Preferences typed put*/get* call that matches the field's native type, plus a
// "saved" sentinel bool that marks a complete configuration as present:
//
//   key            | Preferences type | Config field
//   ---------------+------------------+--------------
//   "baseSpeed"    | UChar  (uint8)   | baseSpeed
//   "maxSpeed"     | UChar  (uint8)   | maxSpeed
//   "Kp"           | Float            | Kp
//   "Ki"           | Float            | Ki
//   "Kd"           | Float            | Kd
//   "threshold"    | UShort (uint16)  | threshold
//   "blackLine"    | Bool             | blackLine
//   "lfMm"         | UShort (uint16)  | lfMm
//   "turnMult"     | Float            | turnMult
//   "lostBehavior" | UChar  (uint8)   | lostBehavior
//   "saved"        | Bool             | sentinel (true once a save completes)
//
// All key names are ≤ 15 characters, within the NVS key-length limit.
// (The #include <Preferences.h> directive was moved to the LIBRARY INCLUDES
// block at the top of the file.)
// ---------------------------------------------------------------------------

// NVS namespace and sentinel key for a saved configuration.
constexpr char NVS_NAMESPACE[] = "lf";
constexpr char NVS_KEY_SAVED[] = "saved";

Preferences prefs;   // NVS handle for Config persistence

// ---------------------------------------------------------------------------
// ConfigKV — the in-memory equivalent of the NVS key/value layout above. Each
// member name matches the NVS key exactly and carries the field's NATIVE type,
// so the configToKV → kvToConfig round-trip is lossless (design Property 16).
// This pure struct (and the two functions below) is mirrored byte-for-byte into
// test/logic_core.hpp; the Preferences hardware calls have no host equivalent.
// ---------------------------------------------------------------------------
struct ConfigKV {
  uint8_t  baseSpeed;
  uint8_t  maxSpeed;
  float    Kp;
  float    Ki;
  float    Kd;
  uint16_t threshold;
  bool     blackLine;
  uint16_t lfMm;
  float    turnMult;
  uint8_t  lostBehavior;
};

// configToKV — PURE: flatten a Config into the NVS key/value layout. Each field
// is copied through with its native type (no narrowing/conversion), so it is
// the exact set of values written to NVS by saveConfig(). Mirrored in
// test/logic_core.hpp.
inline ConfigKV configToKV(const Config& c) {
  ConfigKV kv;
  kv.baseSpeed    = c.baseSpeed;
  kv.maxSpeed     = c.maxSpeed;
  kv.Kp           = c.Kp;
  kv.Ki           = c.Ki;
  kv.Kd           = c.Kd;
  kv.threshold    = c.threshold;
  kv.blackLine    = c.blackLine;
  kv.lfMm         = c.lfMm;
  kv.turnMult     = c.turnMult;
  kv.lostBehavior = c.lostBehavior;
  return kv;
}

// kvToConfig — PURE inverse of configToKV: rebuild a Config from the KV layout.
// Field-for-field copy with native types, so configToKV → kvToConfig reproduces
// the original Config exactly across every field (design Property 16). Mirrored
// in test/logic_core.hpp.
inline Config kvToConfig(const ConfigKV& kv) {
  Config c;
  c.baseSpeed    = kv.baseSpeed;
  c.maxSpeed     = kv.maxSpeed;
  c.Kp           = kv.Kp;
  c.Ki           = kv.Ki;
  c.Kd           = kv.Kd;
  c.threshold    = kv.threshold;
  c.blackLine    = kv.blackLine;
  c.lfMm         = kv.lfMm;
  c.turnMult     = kv.turnMult;
  c.lostBehavior = kv.lostBehavior;
  return c;
}

// ---------------------------------------------------------------------------
// saveConfig — persist the live `cfg` to NVS flash (Requirement 9.1).
//
// Flattens cfg through the pure configToKV(), opens the "lf" namespace
// read/write, writes every field with its typed Preferences put* call, then
// sets the "saved" sentinel LAST so a partially-written config is never treated
// as valid on the next boot. Closes the namespace before returning.
// ---------------------------------------------------------------------------
void saveConfig() {
  ConfigKV kv = configToKV(cfg);
  prefs.begin(NVS_NAMESPACE, false);   // read/write
  prefs.putUChar ("baseSpeed",    kv.baseSpeed);
  prefs.putUChar ("maxSpeed",     kv.maxSpeed);
  prefs.putFloat ("Kp",           kv.Kp);
  prefs.putFloat ("Ki",           kv.Ki);
  prefs.putFloat ("Kd",           kv.Kd);
  prefs.putUShort("threshold",    kv.threshold);
  prefs.putBool  ("blackLine",    kv.blackLine);
  prefs.putUShort("lfMm",         kv.lfMm);
  prefs.putFloat ("turnMult",     kv.turnMult);
  prefs.putUChar ("lostBehavior", kv.lostBehavior);
  prefs.putBool  (NVS_KEY_SAVED,  true);   // sentinel written last
  prefs.end();
  LF_LOG("[nvs] config saved\n");
}

// ---------------------------------------------------------------------------
// loadConfig — load a persisted Config from NVS into the live `cfg`.
//
// Opens the "lf" namespace read-only and checks the "saved" sentinel:
//   • sentinel ABSENT → no saved configuration exists; `cfg` is left untouched
//     (the built-in defaults already seeded at startup remain — Requirement
//     9.4) and the function returns false.
//   • sentinel PRESENT → every field is read back with its typed Preferences
//     get* call (defaulting to defaultConfig() per field for safety), rebuilt
//     into a Config via the pure kvToConfig(), applied to `cfg`, and the
//     function returns true (Requirements 9.2, 9.3).
//
// Returns whether a saved configuration was found and applied.
// ---------------------------------------------------------------------------
bool loadConfig() {
  prefs.begin(NVS_NAMESPACE, true);    // read-only
  if (!prefs.getBool(NVS_KEY_SAVED, false)) {
    prefs.end();
    LF_LOG("[nvs] no saved config; using defaults\n");
    return false;                      // fall back to defaults (Req 9.4)
  }

  Config d = defaultConfig();          // per-field fallbacks
  ConfigKV kv;
  kv.baseSpeed    = prefs.getUChar ("baseSpeed",    d.baseSpeed);
  kv.maxSpeed     = prefs.getUChar ("maxSpeed",     d.maxSpeed);
  kv.Kp           = prefs.getFloat ("Kp",           d.Kp);
  kv.Ki           = prefs.getFloat ("Ki",           d.Ki);
  kv.Kd           = prefs.getFloat ("Kd",           d.Kd);
  kv.threshold    = prefs.getUShort("threshold",    d.threshold);
  kv.blackLine    = prefs.getBool  ("blackLine",    d.blackLine);
  kv.lfMm         = prefs.getUShort("lfMm",         d.lfMm);
  kv.turnMult     = prefs.getFloat ("turnMult",     d.turnMult);
  kv.lostBehavior = prefs.getUChar ("lostBehavior", d.lostBehavior);
  prefs.end();

  cfg = kvToConfig(kv);                // apply persisted values (Req 9.2/9.3)
  LF_LOG("[nvs] config loaded\n");
  return true;
}

// ---------------------------------------------------------------------------
// TELEMETRY
//
// Outbound state broadcast (Firmware → Dashboard). The broadcast is split into
// a PURE serializer (buildTelemetryJson) and a thin hardware driver
// (broadcastTelemetry) so the JSON contract is host-testable (design Property
// 15) without ArduinoJson or a WebSocket server.
// ---------------------------------------------------------------------------

// TelemetryState — a pure snapshot of everything one telemetry frame reports.
// It carries plain values only (no hardware/global access) so buildTelemetryJson
// is a pure function of this struct and can be mirrored into test/logic_core.hpp.
//   sensors[4] : per-sensor line-detected flags (post blackLine inversion)
//   raw[4]     : raw sensor readings (digital 0/1 or analog 0..4095)
//   error      : PID error this cycle, −3.0 .. +3.0
//   output     : raw PID correction term
//   leftPWM    : left  motor duty 0..255
//   rightPWM   : right motor duty 0..255
//   hz         : measured Control_Loop frequency
//   line       : true = ON LINE, false = LOST LINE
struct TelemetryState {
  bool     sensors[4];
  uint16_t raw[4];
  float    error;
  float    output;
  uint8_t  leftPWM;
  uint8_t  rightPWM;
  uint32_t hz;
  bool     line;
};

// ---------------------------------------------------------------------------
// buildTelemetryJson — PURE: serialize a TelemetryState into the telemetry JSON
// contract (Requirement 8.1). Emits the keys in THIS fixed order:
//   sensors (array of 4 bools), raw (array of 4 ints), error (float),
//   output (float), leftPWM (int), rightPWM (int), hz (int), line (bool).
//
// Uses a fixed-capacity JsonDocument, adds the keys in the stated order, and
// serializes to a String. Pure function of its argument — no globals/hardware.
//
// The host mirror in test/logic_core.hpp reproduces this exact JSON contract
// (same key set and order, same values) without ArduinoJson via manual string
// building; exact float text may differ but values round-trip to the same
// numbers (design Property 15 parses the output and checks keys/values).
// ---------------------------------------------------------------------------
String buildTelemetryJson(const TelemetryState& t) {
  // ArduinoJson 7 idioms: elastic JsonDocument + .to<JsonArray>() for nested
  // arrays (StaticJsonDocument / createNestedArray were removed in v7).
  JsonDocument doc;

  JsonArray sensors = doc["sensors"].to<JsonArray>();
  for (uint8_t i = 0; i < 4; i++) sensors.add(t.sensors[i]);

  JsonArray raw = doc["raw"].to<JsonArray>();
  for (uint8_t i = 0; i < 4; i++) raw.add(t.raw[i]);

  doc["error"]    = t.error;
  doc["output"]   = t.output;
  doc["leftPWM"]  = t.leftPWM;
  doc["rightPWM"] = t.rightPWM;
  doc["hz"]       = t.hz;
  doc["line"]     = t.line;

  String out;
  serializeJson(doc, out);
  return out;
}

// ---------------------------------------------------------------------------
// Latest telemetry snapshot (the "relevant globals" a broadcast reports). It is
// declared here, in the WIFI & SERVER section, because TelemetryState is the
// network/JSON contract; the Control_Loop in SETUP & LOOP (task 11.1) populates
// its sensor/PID fields each cycle from the hot-path SensorRead and PidResult
// (those types live in the later SENSOR/PID sections and are not visible here),
// and publishes loopHz separately. broadcastTelemetry() below only reads this
// snapshot, so it never depends on the later-defined sensor/PID types.
// ---------------------------------------------------------------------------
TelemetryState telemetry;

// ---------------------------------------------------------------------------
// broadcastTelemetry — serialize the latest telemetry snapshot via the pure
// buildTelemetryJson and push it to all connected dashboards with
// webSocket.broadcastTXT (Requirement 8.1). It folds in the freshest measured
// loop frequency (loopHz, published by the hot path — Requirement 8.3) and is
// fully non-blocking: it reads globals, builds a String, and hands it to the
// WebSocket server. The millis()-gated 40 ms cadence (Requirement 8.2) is
// enforced by loop() (task 11.1), which calls this only when the gate elapses.
// ---------------------------------------------------------------------------
void broadcastTelemetry() {
  telemetry.hz = loopHz;                 // freshest measured Control_Loop rate
  String json = buildTelemetryJson(telemetry);
  webSocket.broadcastTXT(json);
}

// ---------------------------------------------------------------------------
// SOFTAP + SERVER LIFECYCLE
//
// SoftAP credentials and addressing (Requirement 6.1). The AP comes up at a
// fixed 192.168.4.1 so the dashboard's hard-coded ws://192.168.4.1:81 URL
// always resolves.
// ---------------------------------------------------------------------------
constexpr char     AP_SSID[] = "LineFollower";   // SoftAP network name (Req 6.1)
constexpr char     AP_PASS[] = "12345678";        // SoftAP password   (Req 6.1)
constexpr uint16_t HTTP_PORT = 80;                // HTTP server port  (Req 6.2)
constexpr uint16_t WS_PORT   = 81;                // WebSocket port    (Req 6.3)

// Static SoftAP IP configuration: address, gateway, and subnet mask. The robot
// always answers at 192.168.4.1 (Requirement 6.1).
static const IPAddress AP_LOCAL_IP(192, 168, 4, 1);
static const IPAddress AP_GATEWAY (192, 168, 4, 1);
static const IPAddress AP_SUBNET  (255, 255, 255, 0);

// ---------------------------------------------------------------------------
// DASHBOARD — the embedded dashboard page served verbatim by handleRoot().
//
// The actual HTML string literal is defined in the WEB UI section (task 10.1),
// which appears AFTER this section in the file. Because an Arduino .ino is a
// single translation unit compiled top-to-bottom, handleRoot() needs the symbol
// visible here, so we forward-declare it. It is stored in flash with PROGMEM,
// so handleRoot() streams it with server.send_P() (the _P overload reads from
// program memory) rather than the plain server.send(), which would assume a
// RAM pointer. Keep this declaration's storage qualifier (PROGMEM) in sync with
// the definition in the WEB UI section.
// ---------------------------------------------------------------------------
extern const char DASHBOARD[] PROGMEM;

// ---------------------------------------------------------------------------
// handleRoot — HTTP GET "/" handler. Streams the embedded dashboard straight
// from flash to the client (Requirement 6.2). send_P is the PROGMEM-aware send
// variant; it copies the literal out of program memory in chunks, so the large
// HTML page never needs a full RAM copy.
// ---------------------------------------------------------------------------
void handleRoot() {
  server.send_P(200, "text/html", DASHBOARD);
}

// ---------------------------------------------------------------------------
// onWsEvent — WebSocket event handler (Requirements 7.1, 7.2, 9.1, 9.2).
//
// Inbound TEXT frames carry either a command envelope or a config update:
//   • {"cmd":"save"} → persist the live cfg to NVS flash      (Req 9.1)
//   • {"cmd":"load"} → reload cfg from NVS flash              (Req 9.2)
//   • any other object → treat as a config update and apply it live, in place,
//     with no reboot via applyConfigUpdate(cfg, doc)          (Req 7.1, 7.2)
//
// The frame is parsed with ArduinoJson into a JsonDocument (the same type
// applyConfigUpdate expects). If deserialization fails the frame is dropped and
// cfg is left untouched (Req 7.3 — invalid JSON leaves config unchanged); the
// parse error is DEBUG-logged. CONNECTED / DISCONNECTED events are logged only.
//
// This handler runs inside webSocket.loop() (serviceNetwork), so it is part of
// the cooperative, non-blocking service poll and never stalls the hot path.
// ---------------------------------------------------------------------------
void onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t len) {
  switch (type) {
    case WStype_CONNECTED:
      LF_LOG("[ws] client %u connected\n", num);
      break;

    case WStype_DISCONNECTED:
      LF_LOG("[ws] client %u disconnected\n", num);
      break;

    case WStype_TEXT: {
      JsonDocument doc;   // ArduinoJson 7 elastic document
      DeserializationError err = deserializeJson(doc, payload, len);
      if (err) {
        // Invalid JSON → retain config unchanged (Req 7.3).
        LF_LOG("[ws] JSON parse error: %s — config unchanged\n", err.c_str());
        return;
      }

      // Command envelope routing (Req 9.1 / 9.2).
      const char* cmd = doc["cmd"];
      if (cmd) {
        if (strcmp(cmd, "save") == 0) {
          saveConfig();                 // persist live cfg to NVS (Req 9.1)
        } else if (strcmp(cmd, "load") == 0) {
          loadConfig();                 // reload cfg from NVS    (Req 9.2)
        } else {
          LF_LOG("[ws] unknown cmd \"%s\"\n", cmd);
        }
        return;
      }

      // Otherwise it is a live config update applied without reboot (Req 7.1/7.2).
      applyConfigUpdate(cfg, doc);
      break;
    }

    default:
      break;   // BIN / PING / PONG / ERROR frames are ignored
  }
}

// ---------------------------------------------------------------------------
// startNetwork — bring up the SoftAP, HTTP server, and WebSocket server.
//
// PORT-CONFLICT GUARD (Requirement 6.4): the HTTP and WebSocket servers must
// listen on distinct ports. If HTTP_PORT == WS_PORT the two servers would
// collide, so startup is ABORTED early — no SoftAP, no servers — and the
// conflict is reported through DEBUG output. The function returns without
// starting anything; the caller's control loop keeps running offline (the hot
// path never depends on the network).
//
// On a clean config it: starts the SoftAP with a static IP (Req 6.1), registers
// handleRoot() on "/" and starts the HTTP server (Req 6.2), then starts the
// WebSocket server and wires onWsEvent() (Req 6.3). The assigned AP IP is
// DEBUG-logged.
// ---------------------------------------------------------------------------
void startNetwork() {
  // Req 6.4 — abort on a port conflict and report it; do not start any server.
  if (HTTP_PORT == WS_PORT) {
    LF_LOG("[net] PORT CONFLICT: HTTP and WebSocket share port %u — network start aborted; running offline\n",
           HTTP_PORT);
    return;
  }

  // SoftAP with a fixed 192.168.4.1 address (Req 6.1).
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(AP_LOCAL_IP, AP_GATEWAY, AP_SUBNET);
  WiFi.softAP(AP_SSID, AP_PASS);

  // HTTP server: serve the dashboard on "/" (Req 6.2).
  server.on("/", handleRoot);
  server.begin();

  // WebSocket server for bidirectional config/telemetry traffic (Req 6.3).
  webSocket.begin();
  webSocket.onEvent(onWsEvent);

  LF_LOG("[net] SoftAP \"%s\" up at %s (HTTP :%u, WS :%u)\n",
         AP_SSID, WiFi.softAPIP().toString().c_str(), HTTP_PORT, WS_PORT);
}

// ---------------------------------------------------------------------------
// serviceNetwork — cooperative, non-blocking network poll (Requirement 6.5).
//
// Drains pending HTTP requests and WebSocket events once. Both calls are
// bounded, non-blocking polls (no waits), so they can run every Control_Loop
// cycle without stalling the sensor/PID/motor hot path. loop() (task 11.1)
// simply calls this once per cycle after actuation. inline keeps it free of
// call overhead in the hot path.
// ---------------------------------------------------------------------------
inline void serviceNetwork() {
  server.handleClient();   // dispatch any pending HTTP request → handleRoot()
  webSocket.loop();        // pump WebSocket events → onWsEvent()
}

//══════ SENSOR ══════

// ---------------------------------------------------------------------------
// SensorRead — result of one full 4-sensor read.
//   active[i] : true = line detected (AFTER blackLine inversion)
//   raw[i]    : the raw reading kept for telemetry —
//                 digital mode → 0 or 1 (digitalRead)
//                 analog  mode → 0..4095 (analogRead, 12-bit ADC)
// ---------------------------------------------------------------------------
struct SensorRead {
  bool     active[4];
  uint16_t raw[4];
};

// ---------------------------------------------------------------------------
// mapSensors — PURE detection mapping (no hardware / globals).
//
// Turns four raw sensor readings into four active flags. It is a pure function
// of its inputs so it can be mirrored verbatim into test/logic_core.hpp and
// exercised on a host (design Property 2).
//
// DETECTION CONVENTION (documented and fixed):
//   • analog  mode (analog == true):  a sensor "detects the line" when its raw
//     reading is strictly greater than `threshold`  →  detected = raw > threshold.
//     Note the strict comparison: a raw value exactly EQUAL to threshold is
//     NOT a detection.
//   • digital mode (analog == false): a digital IR comparator drives its output
//     to a defined logic level over the line; we take the baseline convention
//     that a HIGH reading means "line detected"  →  detected = raw != 0.
//
// POLARITY (blackLine):
//   • blackLine == true  (dark line on a light surface): active = detected.
//   • blackLine == false (light line on a dark surface): active = !detected,
//     i.e. the detection result is inverted. By construction the active[] array
//     for blackLine == false is the elementwise logical negation of the array
//     for blackLine == true given identical raw inputs (design Property 2).
//
// raw[] is copied through unchanged for telemetry.
// Behaviour is mirrored byte-for-byte in test/logic_core.hpp.
// ---------------------------------------------------------------------------
SensorRead mapSensors(const uint16_t raw[4], uint16_t threshold, bool analog, bool blackLine) {
  SensorRead s;
  for (uint8_t i = 0; i < 4; i++) {
    bool detected = analog ? (raw[i] > threshold) : (raw[i] != 0);
    s.active[i] = blackLine ? detected : !detected;
    s.raw[i]    = raw[i];
  }
  return s;
}

// ---------------------------------------------------------------------------
// readSensors — THIN hardware wrapper around the pure mapSensors().
//
// Performs one full 4-sensor read per call (one Control_Loop cycle): it fills
// raw[] from the S1..S4 pins — analogRead when ANALOG_SENSORS is defined,
// digitalRead otherwise — then delegates the detection logic to mapSensors(),
// passing the analog-mode flag and the live Config.blackLine / Config.threshold.
// ---------------------------------------------------------------------------
SensorRead readSensors() {
  static const uint8_t SENSOR_PINS[4] = { S1, S2, S3, S4 };
  uint16_t raw[4];
  for (uint8_t i = 0; i < 4; i++) {
#ifdef ANALOG_SENSORS
    raw[i] = (uint16_t)analogRead(SENSOR_PINS[i]);
#else
    raw[i] = (uint16_t)digitalRead(SENSOR_PINS[i]);
#endif
  }
#ifdef ANALOG_SENSORS
  constexpr bool analogMode = true;
#else
  constexpr bool analogMode = false;
#endif
  return mapSensors(raw, cfg.threshold, analogMode, cfg.blackLine);
}

//══════ PID ══════

// ---------------------------------------------------------------------------
// PidResult — output of one PID computation.
//   error     : the error value used this cycle, in −3.0 .. +3.0 (on a Lost_Line
//               the LAST computed error is reported here for telemetry).
//   output    : the raw correction term Kp*e + Ki*integral + Kd*(e − lastError)
//               (0.0 on a Lost_Line stop / pivot, where no correction is run).
//   leftPWM   : left  motor duty, clamped to 0 .. maxSpeed.
//   rightPWM  : right motor duty, clamped to 0 .. maxSpeed.
//   lineFound : true when ≥1 sensor was active; false on a Lost_Line.
// ---------------------------------------------------------------------------
struct PidResult {
  float    error;
  float    output;
  uint8_t  leftPWM;
  uint8_t  rightPWM;
  bool     lineFound;
};

// Fixed position weights for sensors {S1, S2, S3, S4} (physical left → right).
// S1 (leftmost) = −3 … S4 (rightmost) = +3, so a positive error means the line
// sits to the RIGHT of centre and a negative error means it sits to the LEFT.
static constexpr float PID_WEIGHTS[4] = { -3.0f, -1.0f, 1.0f, 3.0f };

// clampPwm — constrain a float duty to the integer range [0, maxSpeed] and
// narrow to uint8_t. Used for every motor command produced by the controller.
static inline uint8_t clampPwm(float v, uint8_t maxSpeed) {
  if (v < 0.0f) v = 0.0f;
  if (v > (float)maxSpeed) v = (float)maxSpeed;
  return (uint8_t)v;
}

// pidDrive — the shared "normal" control law for a GIVEN error value. It is the
// single code path used both when the line is found and by lost-line behavior 1
// (which simply feeds in `lastError` as the current error), guaranteeing the two
// produce identical outputs (design Property 9).
//   • integral accumulates the error and is CLAMPED to [−50, +50] (the integral
//     itself is clamped, not Ki*integral — Requirement 4.4 / Property 5).
//   • correction = Kp*error + Ki*integral + Kd*(error − lastError) using the
//     PRIOR lastError, then lastError is stored as the current error.
//   • leftPWM  = clamp(baseSpeed + correction*turnMult, 0, maxSpeed)
//     rightPWM = clamp(baseSpeed − correction*turnMult, 0, maxSpeed)
// `lineFound` is left true here; computePID overrides it to false on a Lost_Line.
// Pure: depends only on its parameters and the integral/lastError references.
static inline PidResult pidDrive(float error, const Config& c,
                                 float& integral, float& lastError) {
  integral += error;
  if (integral >  50.0f) integral =  50.0f;
  if (integral < -50.0f) integral = -50.0f;

  float correction = c.Kp * error + c.Ki * integral + c.Kd * (error - lastError);
  lastError = error;  // store current error as lastError after computing

  PidResult r;
  r.error     = error;
  r.output    = correction;
  r.leftPWM   = clampPwm((float)c.baseSpeed + correction * c.turnMult, c.maxSpeed);
  r.rightPWM  = clampPwm((float)c.baseSpeed - correction * c.turnMult, c.maxSpeed);
  r.lineFound = true;
  return r;
}

// ---------------------------------------------------------------------------
// computePID — PURE weighted-PID controller (no globals, no hardware).
//
// Carries its loop state through the `integral` and `lastError` references so
// it mirrors cleanly into test/logic_core.hpp.
//
// LINE FOUND (≥1 active sensor):
//   error = Σ(weights of active sensors) / (count of active sensors), which is
//   bounded by construction to −3.0 .. +3.0. The normal control law (pidDrive)
//   then produces the correction and the differential L/R PWM. lineFound = true.
//
// LOST_LINE (0 active sensors) — dispatched on Config.lostBehavior:
//   • 0 STOP     : both motors → 0. output = 0. error reported = lastError.
//   • 1 CONTINUE : keep steering by running the SAME control law with the
//                  current error set to `lastError` (pidDrive(lastError, …)), so
//                  the L/R PWM equal a normal computation on lastError. Because
//                  error == lastError the derivative term is 0 and lastError is
//                  re-stored unchanged. (Requirement 4.9 / Property 9.)
//   • 2 PIVOT    : pivot toward sign(lastError), driving the OUTER motor at
//                  baseSpeed and stopping the inner one. output = 0, error
//                  reported = lastError.
//
//                  PIVOT / SIGN CONVENTION (documented and fixed):
//                    lastError >= 0.0  → drive RIGHT motor, stop LEFT motor
//                    lastError <  0.0  → drive LEFT  motor, stop RIGHT motor
//                  The lastError == 0.0 case therefore drives the RIGHT motor
//                  and stops the LEFT motor, as mandated by Requirement 4.11.
//                  The driven duty is baseSpeed, clamped to [0, maxSpeed].
//
//   In every Lost_Line case lineFound = false.
// ---------------------------------------------------------------------------
PidResult computePID(const SensorRead& s, const Config& c,
                     float& integral, float& lastError) {
  float sum = 0.0f;
  uint8_t count = 0;
  for (uint8_t i = 0; i < 4; i++) {
    if (s.active[i]) {
      sum += PID_WEIGHTS[i];
      count++;
    }
  }

  if (count > 0) {
    // Line found: weighted-mean error in −3.0 .. +3.0, then normal control law.
    PidResult r = pidDrive(sum / (float)count, c, integral, lastError);
    r.lineFound = true;
    return r;
  }

  // ---- Lost_Line ----
  if (c.lostBehavior == 1) {
    // Continue steering on the last error via the same control law.
    PidResult r = pidDrive(lastError, c, integral, lastError);
    r.lineFound = false;
    return r;
  }

  PidResult r;
  r.error     = lastError;
  r.output    = 0.0f;
  r.lineFound = false;

  if (c.lostBehavior == 2) {
    // Pivot toward sign(lastError); >= 0 (incl. exactly 0.0) → drive RIGHT.
    if (lastError >= 0.0f) {
      r.leftPWM  = 0;
      r.rightPWM = clampPwm((float)c.baseSpeed, c.maxSpeed);
    } else {
      r.leftPWM  = clampPwm((float)c.baseSpeed, c.maxSpeed);
      r.rightPWM = 0;
    }
  } else {
    // Behavior 0 (and any unexpected value): stop both motors.
    r.leftPWM  = 0;
    r.rightPWM = 0;
  }
  return r;
}

//══════ MOTOR ══════

// ---------------------------------------------------------------------------
// LEDC (ESP32 hardware PWM) configuration.
//
// All motor PWM is generated by the LEDC peripheral — analogWrite() is NEVER
// used (Requirement 5.1). Each motor enable line gets its own distinct LEDC
// channel (Requirement 5.2) so the two never share a timer slot:
//
//   Channel | Output      | Resolution      | Frequency
//   --------+-------------+-----------------+-----------
//     0     | ENA (left)  | 8-bit (0–255)   | 20 kHz
//     1     | ENB (right) | 8-bit (0–255)   | 20 kHz
//
// 8-bit resolution makes the duty range 0–255, matching the 0–255 speed config;
// 20 kHz is above the audible band so the motors run silently.
// ---------------------------------------------------------------------------
constexpr uint8_t LEDC_CH_LEFT  = 0;       // LEDC channel driving ENA (left)
constexpr uint8_t LEDC_CH_RIGHT = 1;       // LEDC channel driving ENB (right)
constexpr uint32_t PWM_FREQ     = 20000;   // 20 kHz — inaudible, smooth PWM
constexpr uint8_t PWM_RES_BITS  = 8;       // 8-bit resolution → duty 0–255

// Motor identity and spin direction. REV is defined for completeness but is
// UNUSED: this is a forward-only differential drive (see design / Requirement
// notes), so setMotor is only ever called with FWD.
enum Side      : uint8_t { LEFT, RIGHT };
enum Direction : uint8_t { FWD, REV };

// ---------------------------------------------------------------------------
// motorSetup — configure the L298N direction pins and LEDC PWM channels.
//
// Supports BOTH ESP32 Arduino core APIs via a version guard on
// ESP_ARDUINO_VERSION, so no manual swap is needed:
//   • core 3.x (pin-based):    ledcAttach(gpio, freq, res_bits)
//                              + ledcWrite(gpio, duty)
//   • core 2.x (channel-based): ledcSetup(channel, freq, res_bits)
//                              + ledcAttachPin(gpio, channel)
//                              + ledcWrite(channel, duty)
// The LEDC_CH_LEFT/RIGHT constants remain in use by the 2.x branch.
//
// The four IN pins are plain digital OUTPUTs used to select spin direction.
// ---------------------------------------------------------------------------
void motorSetup() {
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3,0,0)
  ledcAttach(ENA, PWM_FREQ, PWM_RES_BITS);
  ledcAttach(ENB, PWM_FREQ, PWM_RES_BITS);
#else
  ledcSetup(LEDC_CH_LEFT,  PWM_FREQ, PWM_RES_BITS);
  ledcSetup(LEDC_CH_RIGHT, PWM_FREQ, PWM_RES_BITS);
  ledcAttachPin(ENA, LEDC_CH_LEFT);
  ledcAttachPin(ENB, LEDC_CH_RIGHT);
#endif

  stopAll();   // start with both motors coasting (0 duty)
}

// ---------------------------------------------------------------------------
// clampDuty — PURE clamp of a requested duty to the LEDC 8-bit range [0, 255].
//
// A clean pure function of its single int input: values below 0 clamp to 0 and
// values above 255 clamp to 255 (Requirement 5.5 / design Property 11). It is
// the single point through which every duty passes before ledcWrite, and is
// mirrored verbatim into test/logic_core.hpp.
// ---------------------------------------------------------------------------
uint8_t clampDuty(int duty) {
  if (duty < 0)   return 0;
  if (duty > 255) return 255;
  return (uint8_t)duty;
}

// ---------------------------------------------------------------------------
// setMotor — drive ONE motor at the given duty in the given direction.
//
// DIRECTION CONVENTION (documented and fixed), forward (FWD):
//   LEFT  FWD : IN1 HIGH, IN2 LOW
//   RIGHT FWD : IN3 HIGH, IN4 LOW
// REV swaps the two IN levels for that side. (REV is unused in this
// forward-only drive but implemented for completeness.)
//
// `pwm` is the requested duty; it is passed through clampDuty so the value
// actually written to the LEDC channel is always within 0–255 (Property 11),
// then written with ledcWrite to the channel mapped from `side`:
//   LEFT  → LEDC_CH_LEFT  (ENA)
//   RIGHT → LEDC_CH_RIGHT (ENB)
// ---------------------------------------------------------------------------
void setMotor(Side side, Direction dir, uint8_t pwm) {
  uint8_t duty = clampDuty((int)pwm);
  if (side == LEFT) {
    digitalWrite(IN1, dir == FWD ? HIGH : LOW);
    digitalWrite(IN2, dir == FWD ? LOW  : HIGH);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3,0,0)
    ledcWrite(ENA, duty);            // 3.x: duty keyed by GPIO pin
#else
    ledcWrite(LEDC_CH_LEFT, duty);   // 2.x: duty keyed by channel
#endif
  } else {  // RIGHT
    digitalWrite(IN3, dir == FWD ? HIGH : LOW);
    digitalWrite(IN4, dir == FWD ? LOW  : HIGH);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3,0,0)
    ledcWrite(ENB, duty);            // 3.x: duty keyed by GPIO pin
#else
    ledcWrite(LEDC_CH_RIGHT, duty);  // 2.x: duty keyed by channel
#endif
  }
}

// ---------------------------------------------------------------------------
// stopAll — set both motors to zero output (Requirement 5.4).
//
// Writes 0 duty to both LEDC channels. The IN direction pins are left in their
// current state, so with 0 PWM on the enable lines the motors COAST (free-spin)
// rather than actively brake. Coast is chosen over an active brake (both INx
// HIGH) because it is gentler on the gearbox and is the safe default for a
// forward-only follower; a hard brake is not needed for lost-line stop.
// ---------------------------------------------------------------------------
void stopAll() {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3,0,0)
  ledcWrite(ENA, 0);             // 3.x: duty keyed by GPIO pin
  ledcWrite(ENB, 0);
#else
  ledcWrite(LEDC_CH_LEFT,  0);   // 2.x: duty keyed by channel
  ledcWrite(LEDC_CH_RIGHT, 0);
#endif
}

//══════ WEB UI ══════

// ---------------------------------------------------------------------------
// DASHBOARD — the complete, self-contained tuning/monitoring web page served
// verbatim by handleRoot() (forward-declared in WIFI & SERVER). It is stored in
// flash with PROGMEM (qualifier MUST match the forward declaration) and streamed
// with server.send_P().
//
// The page is pure HTML/CSS/JS — no external files, no CDN, no frameworks
// (Req 10.1). Dark theme (#0f1117 background, monospace font — Req 10.2).
//
//   LEFT  PANEL : one input per Config field + Apply (sends all fields as JSON
//                 over WS — Req 10.3) and Save / Load buttons that send
//                 {"cmd":"save"} / {"cmd":"load"} (Req 10.4). Inputs are seeded
//                 with the Config defaults.
//   RIGHT PANEL : live readouts (Req 10.5) — S1..S4 bars (0–100%) with the raw
//                 numeric value, a color-coded Error indicator across −3.0..+3.0
//                 (red = left/negative, green = center, blue = right/positive),
//                 PID output, leftPWM, rightPWM, loop Hz, and an ON LINE / LOST
//                 LINE status badge.
//   WEBSOCKET   : connects to ws://<host>:81 (falls back to 192.168.4.1), parses
//                 each telemetry frame and updates the right panel (Req 10.6),
//                 and auto-reconnects on close/error with a backoff timer
//                 (Req 6.6).
//
// Raw-string delimiter is `rawliteral(` … `)rawliteral` so the embedded quotes
// and braces are preserved verbatim.
// ---------------------------------------------------------------------------
const char DASHBOARD[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Line Follower</title>
<style>
  :root {
    --bg: #0f1117;
    --panel: #171b24;
    --panel2: #1e2430;
    --edge: #2a3140;
    --fg: #d7dce5;
    --muted: #8a93a6;
    --accent: #4da3ff;
    --green: #2ecc71;
    --red: #ff5b5b;
    --blue: #4da3ff;
  }
  * { box-sizing: border-box; }
  html, body {
    margin: 0;
    background: var(--bg);
    color: var(--fg);
    font-family: "SF Mono", "Consolas", "Menlo", "DejaVu Sans Mono", monospace;
    font-size: 14px;
  }
  header {
    padding: 14px 20px;
    border-bottom: 1px solid var(--edge);
    display: flex;
    align-items: center;
    gap: 14px;
  }
  header h1 { font-size: 16px; margin: 0; letter-spacing: 1px; }
  #conn {
    font-size: 12px;
    padding: 3px 10px;
    border-radius: 10px;
    border: 1px solid var(--edge);
    color: var(--muted);
  }
  #conn.up   { color: var(--green); border-color: var(--green); }
  #conn.down { color: var(--red);   border-color: var(--red); }
  .wrap {
    display: flex;
    flex-wrap: wrap;
    gap: 18px;
    padding: 18px 20px;
    align-items: flex-start;
  }
  .panel {
    background: var(--panel);
    border: 1px solid var(--edge);
    border-radius: 10px;
    padding: 16px 18px;
    flex: 1 1 320px;
    min-width: 300px;
  }
  .panel h2 {
    font-size: 13px;
    margin: 0 0 14px;
    color: var(--accent);
    letter-spacing: 1px;
    text-transform: uppercase;
  }
  .field {
    display: flex;
    align-items: center;
    justify-content: space-between;
    margin-bottom: 10px;
    gap: 10px;
  }
  .field label { color: var(--muted); flex: 0 0 auto; }
  .field input[type=number],
  .field select {
    background: var(--panel2);
    color: var(--fg);
    border: 1px solid var(--edge);
    border-radius: 6px;
    padding: 6px 8px;
    width: 120px;
    font-family: inherit;
    font-size: 13px;
  }
  .field input[type=checkbox] { width: 18px; height: 18px; accent-color: var(--accent); }
  .btns { display: flex; gap: 10px; margin-top: 14px; }
  button {
    flex: 1 1 auto;
    background: var(--panel2);
    color: var(--fg);
    border: 1px solid var(--edge);
    border-radius: 6px;
    padding: 9px 10px;
    font-family: inherit;
    font-size: 13px;
    cursor: pointer;
    transition: background .12s, border-color .12s;
  }
  button:hover { border-color: var(--accent); }
  button.apply { background: #1d3550; border-color: var(--accent); color: #cfe6ff; }
  button:active { transform: translateY(1px); }

  /* sensor bars */
  .sensors { display: flex; gap: 12px; align-items: flex-end; height: 150px; margin-bottom: 8px; }
  .sbar {
    flex: 1 1 0;
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: flex-end;
    height: 100%;
  }
  .sbar .track {
    width: 100%;
    flex: 1 1 auto;
    background: var(--panel2);
    border: 1px solid var(--edge);
    border-radius: 6px;
    display: flex;
    align-items: flex-end;
    overflow: hidden;
  }
  .sbar .fill {
    width: 100%;
    height: 0%;
    background: var(--muted);
    transition: height .08s linear, background .12s;
  }
  .sbar.active .fill { background: var(--green); }
  .sbar .raw { font-size: 12px; margin-top: 6px; color: var(--fg); }
  .sbar .name { font-size: 11px; color: var(--muted); margin-top: 2px; }

  /* error indicator */
  .errwrap { margin: 6px 0 16px; }
  .errtrack {
    position: relative;
    height: 16px;
    border-radius: 8px;
    border: 1px solid var(--edge);
    background: linear-gradient(90deg, #5a1f1f 0%, #15301d 50%, #1c3550 100%);
    overflow: visible;
  }
  .errtrack .mid {
    position: absolute; left: 50%; top: -3px; bottom: -3px;
    width: 1px; background: var(--edge);
  }
  .errmark {
    position: absolute;
    top: -4px;
    width: 4px;
    height: 22px;
    border-radius: 2px;
    background: var(--green);
    transform: translateX(-2px);
    left: 50%;
    transition: left .08s linear, background .12s;
  }
  .errval { font-size: 13px; margin-top: 6px; }

  .readout { display: flex; justify-content: space-between; margin-bottom: 8px; }
  .readout .k { color: var(--muted); }
  .readout .v { color: var(--fg); }

  .badge {
    display: inline-block;
    margin-top: 6px;
    padding: 6px 14px;
    border-radius: 8px;
    font-weight: bold;
    letter-spacing: 1px;
    border: 1px solid var(--edge);
    color: var(--muted);
  }
  .badge.on   { background: #15301d; color: var(--green); border-color: var(--green); }
  .badge.lost { background: #3a1414; color: var(--red);   border-color: var(--red); }
  .sub { color: var(--muted); font-size: 11px; margin: -8px 0 14px; }
</style>
</head>
<body>
<header>
  <h1>LINE FOLLOWER</h1>
  <span id="conn" class="down">connecting…</span>
</header>

<div class="wrap">

  <!-- LEFT: configuration -->
  <section class="panel">
    <h2>Tuning</h2>

    <div class="field"><label for="baseSpeed">baseSpeed</label>
      <input type="number" id="baseSpeed" min="0" max="255" step="1" value="160"></div>
    <div class="field"><label for="maxSpeed">maxSpeed</label>
      <input type="number" id="maxSpeed" min="0" max="255" step="1" value="220"></div>
    <div class="field"><label for="Kp">Kp</label>
      <input type="number" id="Kp" min="0" max="50" step="0.1" value="2.0"></div>
    <div class="field"><label for="Ki">Ki</label>
      <input type="number" id="Ki" min="0" max="10" step="0.01" value="0.0"></div>
    <div class="field"><label for="Kd">Kd</label>
      <input type="number" id="Kd" min="0" max="50" step="0.1" value="1.2"></div>
    <div class="field"><label for="threshold">threshold</label>
      <input type="number" id="threshold" min="0" max="4095" step="1" value="2048"></div>
    <div class="field"><label for="blackLine">blackLine</label>
      <input type="checkbox" id="blackLine" checked></div>
    <div class="field"><label for="lfMm">lfMm</label>
      <input type="number" id="lfMm" min="50" max="500" step="1" value="155"></div>
    <div class="field"><label for="turnMult">turnMult</label>
      <input type="number" id="turnMult" min="0" max="5" step="0.1" value="1.0"></div>
    <div class="field"><label for="lostBehavior">lostBehavior</label>
      <select id="lostBehavior">
        <option value="0">0 - stop</option>
        <option value="1">1 - last error</option>
        <option value="2">2 - pivot</option>
      </select></div>

    <div class="btns">
      <button class="apply" id="applyBtn">Apply</button>
      <button id="saveBtn">Save</button>
      <button id="loadBtn">Load</button>
    </div>
    <div class="sub" id="cfgStatus">edit values, then Apply to push live</div>
  </section>

  <!-- RIGHT: live telemetry -->
  <section class="panel">
    <h2>Live Telemetry</h2>

    <div class="sensors">
      <div class="sbar" id="sb0"><div class="track"><div class="fill"></div></div>
        <div class="raw">0</div><div class="name">S1</div></div>
      <div class="sbar" id="sb1"><div class="track"><div class="fill"></div></div>
        <div class="raw">0</div><div class="name">S2</div></div>
      <div class="sbar" id="sb2"><div class="track"><div class="fill"></div></div>
        <div class="raw">0</div><div class="name">S3</div></div>
      <div class="sbar" id="sb3"><div class="track"><div class="fill"></div></div>
        <div class="raw">0</div><div class="name">S4</div></div>
    </div>

    <div class="errwrap">
      <div class="readout"><span class="k">Error</span><span class="v" id="errVal">0.00</span></div>
      <div class="errtrack"><div class="mid"></div><div class="errmark" id="errMark"></div></div>
    </div>

    <div class="readout"><span class="k">PID output</span><span class="v" id="outVal">0.00</span></div>
    <div class="readout"><span class="k">leftPWM</span><span class="v" id="lpwm">0</span></div>
    <div class="readout"><span class="k">rightPWM</span><span class="v" id="rpwm">0</span></div>
    <div class="readout"><span class="k">loop Hz</span><span class="v" id="hz">0</span></div>

    <span class="badge lost" id="statusBadge">LOST LINE</span>
  </section>

</div>

<script>
  "use strict";

  // ---- analog ADC full-scale used to scale the sensor bars (digital 0/1
  //      reads simply map to 0% / 100% since 1/4095 rounds to 0% otherwise) ----
  var RAW_MAX = 4095;

  function $(id) { return document.getElementById(id); }

  // ----- WebSocket with auto-reconnect backoff (Req 6.6) -----
  var ws = null;
  var backoff = 500;                 // ms, grows to a 5s ceiling
  var BACKOFF_MAX = 5000;

  function wsUrl() {
    var host = location.hostname || "192.168.4.1";
    return "ws://" + host + ":81";
  }

  function setConn(state, text) {
    var el = $("conn");
    el.className = state;
    el.textContent = text;
  }

  function connect() {
    setConn("down", "connecting…");
    try {
      ws = new WebSocket(wsUrl());
    } catch (e) {
      scheduleReconnect();
      return;
    }

    ws.onopen = function () {
      backoff = 500;                 // reset backoff on a clean connect
      setConn("up", "connected");
    };

    ws.onmessage = function (ev) {
      var t;
      try { t = JSON.parse(ev.data); } catch (e) { return; }
      updateTelemetry(t);
    };

    ws.onclose = function () {
      setConn("down", "disconnected");
      scheduleReconnect();
    };

    ws.onerror = function () {
      setConn("down", "error");
      try { ws.close(); } catch (e) {}
    };
  }

  function scheduleReconnect() {
    setTimeout(connect, backoff);
    backoff = Math.min(backoff * 2, BACKOFF_MAX);
  }

  function send(obj) {
    if (ws && ws.readyState === 1) {
      ws.send(JSON.stringify(obj));
      return true;
    }
    return false;
  }

  // ----- right-panel update from a telemetry frame (Req 10.5, 10.6) -----
  function updateTelemetry(t) {
    var sensors = t.sensors || [];
    var raw = t.raw || [];
    for (var i = 0; i < 4; i++) {
      var sb = $("sb" + i);
      if (!sb) continue;
      var fill = sb.querySelector(".fill");
      var rawEl = sb.querySelector(".raw");
      var rv = (raw[i] === undefined || raw[i] === null) ? 0 : raw[i];
      var pct;
      if (rv <= 1) { pct = rv >= 1 ? 100 : 0; }      // digital 0/1
      else { pct = Math.max(0, Math.min(100, (rv / RAW_MAX) * 100)); }
      fill.style.height = pct + "%";
      rawEl.textContent = rv;
      if (sensors[i]) sb.classList.add("active");
      else sb.classList.remove("active");
    }

    var err = (typeof t.error === "number") ? t.error : 0;
    $("errVal").textContent = err.toFixed(2);
    // map −3..+3 to 0..100% across the track
    var clamped = Math.max(-3, Math.min(3, err));
    var leftPct = ((clamped + 3) / 6) * 100;
    var mark = $("errMark");
    mark.style.left = leftPct + "%";
    // color: red = left/negative, green = center, blue = right/positive
    var color;
    if (err < -0.25) color = "var(--red)";
    else if (err > 0.25) color = "var(--blue)";
    else color = "var(--green)";
    mark.style.background = color;

    $("outVal").textContent = (typeof t.output === "number") ? t.output.toFixed(2) : "0.00";
    $("lpwm").textContent = (t.leftPWM  !== undefined) ? t.leftPWM  : 0;
    $("rpwm").textContent = (t.rightPWM !== undefined) ? t.rightPWM : 0;
    $("hz").textContent   = (t.hz       !== undefined) ? t.hz       : 0;

    var badge = $("statusBadge");
    if (t.line) { badge.className = "badge on";   badge.textContent = "ON LINE"; }
    else        { badge.className = "badge lost"; badge.textContent = "LOST LINE"; }
  }

  // ----- left-panel: gather config inputs into a typed JSON object (Req 10.3) -----
  function gatherConfig() {
    return {
      baseSpeed:    parseInt($("baseSpeed").value, 10),
      maxSpeed:     parseInt($("maxSpeed").value, 10),
      Kp:           parseFloat($("Kp").value),
      Ki:           parseFloat($("Ki").value),
      Kd:           parseFloat($("Kd").value),
      threshold:    parseInt($("threshold").value, 10),
      blackLine:    $("blackLine").checked ? 1 : 0,
      lfMm:         parseInt($("lfMm").value, 10),
      turnMult:     parseFloat($("turnMult").value),
      lostBehavior: parseInt($("lostBehavior").value, 10)
    };
  }

  function flash(msg) {
    var el = $("cfgStatus");
    el.textContent = msg;
  }

  $("applyBtn").onclick = function () {
    var cfg = gatherConfig();
    flash(send(cfg) ? "applied → pushed live" : "not connected — apply failed");
  };
  $("saveBtn").onclick = function () {
    flash(send({ cmd: "save" }) ? "saved to flash" : "not connected — save failed");
  };
  $("loadBtn").onclick = function () {
    flash(send({ cmd: "load" }) ? "load requested" : "not connected — load failed");
  };

  connect();
</script>
</body>
</html>
)rawliteral";

//══════ SETUP & LOOP ══════

// ---------------------------------------------------------------------------
// setup — one-time boot initialization (Requirement 11.1).
//
// Order: Serial (DEBUG-gated) → sensor pins → motor LEDC/IN pins → Config from
// NVS → network (SoftAP + HTTP + WebSocket). Nothing here runs in the hot path,
// so the (DEBUG-only) Serial setup never violates the release-build "no Serial
// from the hot path" rule (Requirement 11.5).
// ---------------------------------------------------------------------------
void setup() {
#ifdef DEBUG
  // Serial is brought up ONLY in a DEBUG build. In a release build no Serial
  // port is opened and no diagnostics are emitted anywhere (Requirement 11.5).
  Serial.begin(115200);
#endif

  // --- Sensor pin initialization ---
  // In digital mode each S1..S4 pin is an INPUT driven by the IR comparator's
  // push-pull output, so a plain INPUT (no internal pull-up) is correct.
  // In ANALOG_SENSORS mode the sensor pins are ADC1 inputs (GPIO 32–39); those
  // pins are input-only and analogRead() needs no pinMode(), so the digital
  // pinMode() calls are compiled out under #ifndef ANALOG_SENSORS.
#ifndef ANALOG_SENSORS
  pinMode(S1, INPUT);
  pinMode(S2, INPUT);
  pinMode(S3, INPUT);
  pinMode(S4, INPUT);
#endif

  // --- Motor initialization ---
  // Configures the two LEDC PWM channels (ENA/ENB) and the four direction IN
  // pins as OUTPUTs (Requirement 11.1).
  motorSetup();

  // --- Configuration ---
  // cfg is already seeded with the built-in defaults at its file-scope
  // declaration (defaultConfig()). Re-seed explicitly for safety, then let
  // loadConfig() overwrite it from NVS when a saved configuration exists
  // (sentinel present → Req 9.3); if none exists loadConfig() leaves the
  // defaults untouched and returns false (Req 9.4).
  cfg = defaultConfig();
  loadConfig();

  // --- Network ---
  // Brings up the SoftAP, HTTP server (:80) and WebSocket server (:81)
  // (Requirement 11.1 / 6.1–6.3). On a port conflict startNetwork() fails soft
  // and the control loop still runs offline (Req 6.4).
  startNetwork();

  LF_LOG("[setup] ready — entering control loop\n");
}

// ---------------------------------------------------------------------------
// loop — the non-blocking Control_Loop (Requirements 11.2, 11.4, 11.6, 11.7).
//
// Runs the strict, fixed sense → compute → actuate → service → telemetry order
// with NO delay() anywhere (Requirement 11.4). The hot path (readSensors →
// computePID → setMotor) executes unconditionally and contains no I/O waits;
// network servicing is a bounded poll and telemetry is millis()-gated, so
// neither can stall the hot path (Requirement 11.6). Nothing paces the loop
// artificially — it simply runs as fast as the work allows, targeting the
// 1000 Hz design goal (Requirement 11.7).
// ---------------------------------------------------------------------------
void loop() {
  // 1) Mark the start of this cycle (used for the loop-frequency measurement).
  uint32_t loopStart = micros();

  // 2) SENSE — one full 4-sensor read this cycle (Req 11.2, 3.5).
  SensorRead s = readSensors();

  // 3) COMPUTE — PID correction and L/R motor commands. integral and lastError
  //    persist across cycles via function-local statics, so the controller
  //    keeps its accumulator and last-error history (Req 11.2, 4.x).
  static float integral  = 0.0f;
  static float lastError = 0.0f;
  PidResult p = computePID(s, cfg, integral, lastError);

  // 4) ACTUATE — drive both motors forward at the computed duties (Req 11.2).
  //    Forward-only differential drive; lost-line stop/pivot is already encoded
  //    in p.leftPWM / p.rightPWM by computePID.
  setMotor(LEFT,  FWD, p.leftPWM);
  setMotor(RIGHT, FWD, p.rightPWM);

  // 5) SERVICE — cooperative, non-blocking HTTP + WebSocket poll (Req 11.6,
  //    6.5). Bounded work only; never waits on the network.
  serviceNetwork();

  // 6) TELEMETRY SNAPSHOT — copy this cycle's sense/compute results into the
  //    shared telemetry snapshot the broadcaster reads. hz is folded in by
  //    broadcastTelemetry() from loopHz (published just below).
  for (uint8_t i = 0; i < 4; i++) {
    telemetry.sensors[i] = s.active[i];
    telemetry.raw[i]     = s.raw[i];
  }
  telemetry.error    = p.error;
  telemetry.output   = p.output;
  telemetry.leftPWM  = p.leftPWM;
  telemetry.rightPWM = p.rightPWM;
  telemetry.line     = p.lineFound;

  // 7) LOOP FREQUENCY (Req 8.3) — measured as the full-cycle rate: the micros()
  //    delta between the start of this cycle and the start of the previous one.
  //    hz = 1e6 / dt. The first cycle has no previous start (lastLoopStart == 0)
  //    so it is skipped; thereafter loopHz reflects the true end-to-end cadence
  //    (work + service + any telemetry), which is what the dashboard should see.
  static uint32_t lastLoopStart = 0;
  if (lastLoopStart != 0) {
    uint32_t dt = loopStart - lastLoopStart;   // unsigned subtraction wraps cleanly
    if (dt > 0) loopHz = 1000000UL / dt;
  }
  lastLoopStart = loopStart;

  // 8) BROADCAST — gated to a ~40 ms cadence with a millis() timer (Req 11.3,
  //    8.2). The (ms - lastTx) subtraction uses the ACTUAL measured interval, so
  //    it self-corrects for drift / jitter under load and survives millis()
  //    rollover (unsigned arithmetic). broadcastTelemetry() itself is
  //    non-blocking, and it only runs ~25×/s — the hot path above runs free.
  static uint32_t lastTx = 0;
  uint32_t ms = millis();
  if (ms - lastTx >= 40) {
    lastTx = ms;
    broadcastTelemetry();
  }
}

/*
  ═══════════════════════════════════════════════════════════════════════════
  CALIBRATION GUIDE
  ═══════════════════════════════════════════════════════════════════════════

  1. SET THE SENSOR THRESHOLD
     Place the robot on the track. Open the dashboard (connect to WiFi
     "LineFollower", password "12345678", browse to http://192.168.4.1) and
     watch the S1–S4 raw values. In analog mode pick a `threshold` roughly
     midway between the raw reading over the line and the reading over the
     surface. Set `blackLine` true for a dark line on a light surface, false
     for a light line on a dark surface.

  2. TUNE PID GAINS IN ORDER: Kp, THEN Ki, THEN Kd
     a) Start with Ki = 0 and Kd = 0. Raise Kp until the robot follows the
        line but oscillates slightly side to side.
     b) Add Kd to damp that oscillation and smooth the steering.
     c) Only if the robot consistently drifts to one side, add a small Ki to
        remove the steady-state offset. Keep Ki small — the integral term is
        clamped to ±50 to prevent wind-up.

  3. lfMm FIELD
     lfMm records the line-follower sensor-array width / spacing in millimetres.
     It is stored and shown on the dashboard for your reference only — it has
     no effect on any control computation.

  4. TEST LOST-LINE BEHAVIOR
     Lift the robot off the line (zero sensors active) and confirm each mode
     via the `lostBehavior` field:
       0 = STOP      — both motors stop.
       1 = CONTINUE  — keep steering using the last computed error.
       2 = PIVOT     — pivot toward the side of the last error (right when the
                       last error is exactly 0.0) to re-acquire the line.
  ═══════════════════════════════════════════════════════════════════════════
*/
