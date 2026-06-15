// ════════════════════════════════════════════════════════════════════════════
// logic_core.hpp — Host-side mirror of the line_follower.ino pure logic core
// ════════════════════════════════════════════════════════════════════════════
//
// Feature: esp32-line-follower
//
// This header MIRRORS the pure (hardware-free) logic of line_follower.ino so it
// can be exercised on a host machine with RapidCheck property-based tests.
//
// IMPORTANT: This file has NO Arduino / hardware dependencies. It must be kept
// byte-for-byte equivalent (in behavior) to the corresponding pure functions in
// line_follower.ino. Whenever a pure function changes in the .ino, mirror the
// change here. See README.md.
//
// SCAFFOLD STATE: This file currently defines only the plain data structs that
// the pure logic operates on. The pure function bodies are filled in by later
// tasks:
//   - Task 2.1 → Config defaults, validateField(), applyConfigUpdate()
//   - Task 3.1 → mapSensors()
//   - Task 4.1 → computePID()
//   - Task 6.1 → clampDuty()
//   - Task 7.1 → configToKV() / kvToConfig()
//   - Task 8.1 → buildTelemetryJson()  [DONE]
//
// The scaffold itself must compile cleanly as standalone C++17.
// ════════════════════════════════════════════════════════════════════════════

#ifndef LF_LOGIC_CORE_HPP
#define LF_LOGIC_CORE_HPP

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>

namespace lf {

// ──────────────────────────────────────────────────────────────────────────
// Config — the single tuning struct (mirrors the .ino Config).
// Defaults and validation ranges are added by task 2.1.
// ──────────────────────────────────────────────────────────────────────────
struct Config {
    uint8_t  baseSpeed;     // default 160   (0–255, must be <= maxSpeed)
    uint8_t  maxSpeed;      // default 220   (0–255)
    float    Kp;            // default 2.0   (0.0–50.0)
    float    Ki;            // default 0.0   (0.0–10.0)
    float    Kd;            // default 1.2   (0.0–50.0)
    uint16_t threshold;     // default 2048  (0–4095, analog compare point)
    bool     blackLine;     // default true  (line darker than surface)
    uint16_t lfMm;          // default 155   (display only, no control effect)
    float    turnMult;      // default 1.0   (0.0–5.0, steering scale)
    uint8_t  lostBehavior;  // default 0     (0 stop, 1 continue, 2 pivot)
};

// ──────────────────────────────────────────────────────────────────────────
// SensorRead — result of one 4-sensor read (mirrors the .ino SensorRead).
//   active[i] : true = line detected (after blackLine inversion)
//   raw[i]    : digital 0/1 or analog 0..4095, kept for telemetry
// ──────────────────────────────────────────────────────────────────────────
struct SensorRead {
    bool     active[4];
    uint16_t raw[4];
};

// ──────────────────────────────────────────────────────────────────────────
// PidResult — output of the PID computation (mirrors the .ino PidResult).
//   error     : -3.0 .. +3.0
//   output    : raw correction (Kp*e + Ki*i + Kd*d)
//   leftPWM   : 0 .. maxSpeed
//   rightPWM  : 0 .. maxSpeed
//   lineFound : false = Lost_Line
// ──────────────────────────────────────────────────────────────────────────
struct PidResult {
    float   error;
    float   output;
    uint8_t leftPWM;
    uint8_t rightPWM;
    bool    lineFound;
};

// ──────────────────────────────────────────────────────────────────────────
// Pure-logic function declarations (bodies mirrored in by later tasks).
// They are declared here so test files can reference them as the API stabil
// -izes; definitions are added alongside the corresponding .ino implementation.
//
//   SensorRead   mapSensors(const uint16_t raw[4], uint16_t threshold,
//                           bool analog, bool blackLine);             // task 3.1
//   PidResult    computePID(const SensorRead&, const Config&,
//                           float& integral, float& lastError);       // task 4.1
//   uint8_t      clampDuty(int duty);                                 // task 6.1
//   ...          configToKV(const Config&) / kvToConfig(...);         // task 7.1
//   std::string  buildTelemetryJson(/* state */ ...);                 // task 8.1
//
// (Declarations are intentionally left as comments until each owning task adds
//  the matching definition, so the scaffold links without unresolved symbols.)
// ──────────────────────────────────────────────────────────────────────────

// ══════════════════════════════════════════════════════════════════════════
// TASK 2.1 — Config defaults, validateField(), applyConfigUpdate()
// ══════════════════════════════════════════════════════════════════════════
//
// MIRRORING APPROACH (host vs .ino):
//
// The .ino's applyConfigUpdate takes an ArduinoJson `JsonDocument`. This header
// has NO Arduino/ArduinoJson dependency, so we model "a parsed JSON object that
// may contain any subset of Config fields" with a plain host type:
//
//     ConfigUpdate = std::map<std::string, double>
//
// A field is "present" iff its key exists in the map (mirrors doc.containsKey).
// Values are carried as double, matching the .ino which reads every field via
// `doc[name].as<float>()` and then narrows. This captures the same
// validate-and-apply-only-present-in-range-fields semantics, including the
// baseSpeed ≤ maxSpeed cross-check and maxSpeed-before-baseSpeed ordering.
//
// REJECTION REPORTING: the .ino DEBUG-logs each rejected field via LF_LOG. The
// host has no Serial, so instead applyConfigUpdate returns a bitmask of which
// present fields were rejected (RejectMask bits below). This makes rejections
// testable without printing. validateField is behaviour-identical to the .ino.
// ──────────────────────────────────────────────────────────────────────────

// In-memory stand-in for a parsed JSON object (present field → numeric value).
using ConfigUpdate = std::map<std::string, double>;

// Bitmask of fields rejected by applyConfigUpdate. A bit is set only when the
// corresponding field was PRESENT in the update but failed validation (range or
// the baseSpeed ≤ maxSpeed cross-check). Absent fields never set a bit.
enum RejectMask : uint16_t {
    REJ_NONE         = 0,
    REJ_BASE_SPEED   = 1u << 0,
    REJ_MAX_SPEED    = 1u << 1,
    REJ_KP           = 1u << 2,
    REJ_KI           = 1u << 3,
    REJ_KD           = 1u << 4,
    REJ_THRESHOLD    = 1u << 5,
    REJ_BLACK_LINE   = 1u << 6,
    REJ_LF_MM        = 1u << 7,
    REJ_TURN_MULT    = 1u << 8,
    REJ_LOST_BEHAVIOR= 1u << 9,
};

// Built-in defaults — mirrors defaultConfig() in line_follower.ino.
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

// Pure per-field range check — behaviour-identical to validateField() in the
// .ino. The baseSpeed ≤ maxSpeed cross-field rule is handled in
// applyConfigUpdate, not here. Unknown field names return false.
inline bool validateField(const char* name, float value) {
    if (std::strcmp(name, "baseSpeed")    == 0) return value >= 0.0f  && value <= 255.0f;
    if (std::strcmp(name, "maxSpeed")     == 0) return value >= 0.0f  && value <= 255.0f;
    if (std::strcmp(name, "Kp")           == 0) return value >= 0.0f  && value <= 50.0f;
    if (std::strcmp(name, "Ki")           == 0) return value >= 0.0f  && value <= 10.0f;
    if (std::strcmp(name, "Kd")           == 0) return value >= 0.0f  && value <= 50.0f;
    if (std::strcmp(name, "threshold")    == 0) return value >= 0.0f  && value <= 4095.0f;
    if (std::strcmp(name, "blackLine")    == 0) return value == 0.0f  || value == 1.0f;
    if (std::strcmp(name, "lfMm")         == 0) return value >= 50.0f && value <= 500.0f;
    if (std::strcmp(name, "turnMult")     == 0) return value >= 0.0f  && value <= 5.0f;
    if (std::strcmp(name, "lostBehavior") == 0) return value == 0.0f  || value == 1.0f || value == 2.0f;
    return false;
}

// Apply a config update onto `cfg`. Only present, in-range fields are applied
// (plus the baseSpeed ≤ maxSpeed cross-check); all other fields retain their
// prior values. Returns a RejectMask of present-but-rejected fields (the host
// stand-in for the .ino's DEBUG rejection logs). maxSpeed is processed before
// baseSpeed so the cross-check uses the updated ceiling when both arrive
// together — identical ordering to applyConfigUpdate() in line_follower.ino.
inline uint16_t applyConfigUpdate(Config& cfg, const ConfigUpdate& doc) {
    uint16_t rejected = REJ_NONE;
    auto has = [&](const char* k) { return doc.find(k) != doc.end(); };
    auto get = [&](const char* k) { return (float)doc.at(k); };

    // maxSpeed first — establishes the ceiling the baseSpeed cross-check uses.
    if (has("maxSpeed")) {
        float v = get("maxSpeed");
        if (validateField("maxSpeed", v)) cfg.maxSpeed = (uint8_t)v;
        else rejected |= REJ_MAX_SPEED;
    }
    if (has("baseSpeed")) {
        float v = get("baseSpeed");
        if (validateField("baseSpeed", v) && v <= (float)cfg.maxSpeed) cfg.baseSpeed = (uint8_t)v;
        else rejected |= REJ_BASE_SPEED;
    }
    if (has("Kp")) {
        float v = get("Kp");
        if (validateField("Kp", v)) cfg.Kp = v;
        else rejected |= REJ_KP;
    }
    if (has("Ki")) {
        float v = get("Ki");
        if (validateField("Ki", v)) cfg.Ki = v;
        else rejected |= REJ_KI;
    }
    if (has("Kd")) {
        float v = get("Kd");
        if (validateField("Kd", v)) cfg.Kd = v;
        else rejected |= REJ_KD;
    }
    if (has("threshold")) {
        float v = get("threshold");
        if (validateField("threshold", v)) cfg.threshold = (uint16_t)v;
        else rejected |= REJ_THRESHOLD;
    }
    if (has("blackLine")) {
        float v = get("blackLine");
        if (validateField("blackLine", v)) cfg.blackLine = (v != 0.0f);
        else rejected |= REJ_BLACK_LINE;
    }
    if (has("lfMm")) {
        float v = get("lfMm");
        if (validateField("lfMm", v)) cfg.lfMm = (uint16_t)v;
        else rejected |= REJ_LF_MM;
    }
    if (has("turnMult")) {
        float v = get("turnMult");
        if (validateField("turnMult", v)) cfg.turnMult = v;
        else rejected |= REJ_TURN_MULT;
    }
    if (has("lostBehavior")) {
        float v = get("lostBehavior");
        if (validateField("lostBehavior", v)) cfg.lostBehavior = (uint8_t)v;
        else rejected |= REJ_LOST_BEHAVIOR;
    }
    return rejected;
}

// ══════════════════════════════════════════════════════════════════════════
// TASK 3.1 — mapSensors()
// ══════════════════════════════════════════════════════════════════════════
//
// MIRRORING NOTE: this is a byte-for-byte behavioural mirror of mapSensors() in
// line_follower.ino. It is the PURE detection mapping; the .ino's readSensors()
// hardware wrapper (digitalRead/analogRead) has no host equivalent and is NOT
// mirrored here.
//
// DETECTION CONVENTION (fixed, identical to the .ino):
//   • analog  mode (analog == true):  detected = raw > threshold  (STRICT —
//     a raw value exactly EQUAL to threshold is NOT a detection).
//   • digital mode (analog == false): detected = raw != 0  (HIGH = line).
//
// POLARITY (blackLine):
//   • blackLine == true  → active = detected.
//   • blackLine == false → active = !detected (inverted). The active[] array
//     for blackLine == false is therefore the elementwise logical negation of
//     the array for blackLine == true given identical raw inputs (Property 2).
//
// raw[] is copied through unchanged for telemetry.
// ──────────────────────────────────────────────────────────────────────────
inline SensorRead mapSensors(const uint16_t raw[4], uint16_t threshold,
                             bool analog, bool blackLine) {
    SensorRead s;
    for (uint8_t i = 0; i < 4; i++) {
        bool detected = analog ? (raw[i] > threshold) : (raw[i] != 0);
        s.active[i] = blackLine ? detected : !detected;
        s.raw[i]    = raw[i];
    }
    return s;
}

// ══════════════════════════════════════════════════════════════════════════
// TASK 4.1 — computePID()
// ══════════════════════════════════════════════════════════════════════════
//
// MIRRORING NOTE: byte-for-byte behavioural mirror of computePID() (and its
// pidDrive / clampPwm helpers and the PID_WEIGHTS table) in line_follower.ino.
// Pure: depends only on its parameters and the integral/lastError references.
//
// Fixed position weights for sensors {S1, S2, S3, S4} (physical left → right):
// S1 (leftmost) = −3 … S4 (rightmost) = +3, so a positive error means the line
// sits to the RIGHT of centre and a negative error means it sits to the LEFT.
//
// LINE FOUND (≥1 active sensor):
//   error = Σ(weights of active sensors) / (count of active sensors), bounded
//   to −3.0 .. +3.0. integral accumulates error and the integral ITSELF is
//   clamped to [−50, +50] (Requirement 4.4). correction = Kp*e + Ki*integral +
//   Kd*(e − lastError) using the prior lastError, then lastError := error.
//   leftPWM  = clamp(baseSpeed + correction*turnMult, 0, maxSpeed),
//   rightPWM = clamp(baseSpeed − correction*turnMult, 0, maxSpeed).
//
// LOST_LINE (0 active sensors), on Config.lostBehavior:
//   • 0 STOP     : both motors → 0; output = 0; error reported = lastError.
//   • 1 CONTINUE : run the SAME control law with current error := lastError, so
//                  L/R PWM equal a normal computation on lastError (Property 9).
//   • 2 PIVOT    : pivot toward sign(lastError), driving the OUTER motor at
//                  baseSpeed and stopping the inner one; output = 0.
//                  CONVENTION (matches Requirement 4.11 / design):
//                    lastError >= 0.0 (incl. exactly 0.0) → drive RIGHT, stop LEFT
//                    lastError <  0.0                     → drive LEFT,  stop RIGHT
//   lineFound is false in every Lost_Line case.
// ──────────────────────────────────────────────────────────────────────────
static constexpr float PID_WEIGHTS[4] = { -3.0f, -1.0f, 1.0f, 3.0f };

inline uint8_t clampPwm(float v, uint8_t maxSpeed) {
    if (v < 0.0f) v = 0.0f;
    if (v > (float)maxSpeed) v = (float)maxSpeed;
    return (uint8_t)v;
}

// Shared "normal" control law for a given error value (also used by lost-line
// behavior 1). integral itself is clamped to [−50, +50]; lastError is stored as
// the current error after computing the correction. lineFound left true here.
inline PidResult pidDrive(float error, const Config& c,
                          float& integral, float& lastError) {
    integral += error;
    if (integral >  50.0f) integral =  50.0f;
    if (integral < -50.0f) integral = -50.0f;

    float correction = c.Kp * error + c.Ki * integral + c.Kd * (error - lastError);
    lastError = error;

    PidResult r;
    r.error     = error;
    r.output    = correction;
    r.leftPWM   = clampPwm((float)c.baseSpeed + correction * c.turnMult, c.maxSpeed);
    r.rightPWM  = clampPwm((float)c.baseSpeed - correction * c.turnMult, c.maxSpeed);
    r.lineFound = true;
    return r;
}

inline PidResult computePID(const SensorRead& s, const Config& c,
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
        PidResult r = pidDrive(sum / (float)count, c, integral, lastError);
        r.lineFound = true;
        return r;
    }

    // ---- Lost_Line ----
    if (c.lostBehavior == 1) {
        PidResult r = pidDrive(lastError, c, integral, lastError);
        r.lineFound = false;
        return r;
    }

    PidResult r;
    r.error     = lastError;
    r.output    = 0.0f;
    r.lineFound = false;

    if (c.lostBehavior == 2) {
        if (lastError >= 0.0f) {
            r.leftPWM  = 0;
            r.rightPWM = clampPwm((float)c.baseSpeed, c.maxSpeed);
        } else {
            r.leftPWM  = clampPwm((float)c.baseSpeed, c.maxSpeed);
            r.rightPWM = 0;
        }
    } else {
        r.leftPWM  = 0;
        r.rightPWM = 0;
    }
    return r;
}

// ══════════════════════════════════════════════════════════════════════════
// TASK 6.1 — clampDuty()
// ══════════════════════════════════════════════════════════════════════════
//
// MIRRORING NOTE: byte-for-byte behavioural mirror of clampDuty() in
// line_follower.ino. It is the PURE clamp applied to every motor duty before it
// is written to a LEDC channel; the ledcSetup/ledcAttachPin/ledcWrite hardware
// calls and the setMotor/stopAll wrappers have no host equivalent and are NOT
// mirrored here.
//
// Constrains a requested duty to the LEDC 8-bit resolution range [0, 255]:
// values below 0 clamp to 0, values above 255 clamp to 255 (Requirement 5.5 /
// design Property 11). A clean pure function of its single int input.
// ──────────────────────────────────────────────────────────────────────────
inline uint8_t clampDuty(int duty) {
    if (duty < 0)   return 0;
    if (duty > 255) return 255;
    return (uint8_t)duty;
}

// ══════════════════════════════════════════════════════════════════════════
// TASK 7.1 — configToKV() / kvToConfig()
// ══════════════════════════════════════════════════════════════════════════
//
// MIRRORING NOTE: byte-for-byte behavioural mirror of ConfigKV / configToKV() /
// kvToConfig() in line_follower.ino. These are the PURE round-trip core of the
// NVS persistence layer — the in-memory equivalent of the NVS key/value layout.
// The Preferences hardware calls in saveConfig()/loadConfig() have no host
// equivalent and are NOT mirrored here.
//
// ConfigKV mirrors the exact set of keys written to NVS (namespace "lf"), each
// member named identically to its NVS key and carrying the field's NATIVE type
// (uint8 → UChar, uint16 → UShort, float → Float, bool → Bool). Because every
// field is copied through with no narrowing/conversion, the round-trip
// configToKV → kvToConfig reproduces the original Config EXACTLY across all
// fields (design Property 16).
// ──────────────────────────────────────────────────────────────────────────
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

// configToKV — PURE: flatten a Config into the NVS key/value layout (the exact
// set of values saveConfig() writes to NVS). Mirrors the .ino.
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

// kvToConfig — PURE inverse of configToKV: rebuild a Config from the KV layout
// (what loadConfig() does after reading the typed values back). Mirrors the
// .ino. Field-for-field native-type copy, so the round-trip is lossless.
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

// ══════════════════════════════════════════════════════════════════════════
// TASK 8.1 — TelemetryState / buildTelemetryJson()
// ══════════════════════════════════════════════════════════════════════════
//
// MIRRORING NOTE: behavioural mirror of TelemetryState / buildTelemetryJson()
// in line_follower.ino. The .ino builds the JSON with ArduinoJson; this host
// mirror reproduces the SAME JSON CONTRACT — identical key set and order
// (sensors, raw, error, output, leftPWM, rightPWM, hz, line), with the same
// values — WITHOUT ArduinoJson, via manual string building, returning a
// std::string instead of an Arduino String.
//
// FLOAT TEXT CAVEAT: the exact textual rendering of the float fields (error,
// output) may differ from ArduinoJson's output, but the emitted numbers
// round-trip to the same values. Design Property 15 PARSES the output and
// checks the keys/values (with float tolerance), so byte-identical text is not
// required — only the same key set/order and the same parsed values.
//
// JSON SHAPE (keys in this exact order):
//   {"sensors":[b,b,b,b],"raw":[i,i,i,i],"error":f,"output":f,
//    "leftPWM":i,"rightPWM":i,"hz":i,"line":b}
// ──────────────────────────────────────────────────────────────────────────

// TelemetryState — pure snapshot of one telemetry frame (mirrors the .ino).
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

// Render a float as JSON number text that round-trips to the same value. Uses
// the shortest representation among a few precisions that parses back exactly,
// so error/output values survive the JSON round-trip (Property 15). The text
// need NOT match ArduinoJson's output byte-for-byte — only the value matters.
inline std::string lfFloatToJson(float v) {
    char buf[64];
    for (int prec = 6; prec <= 9; ++prec) {
        std::snprintf(buf, sizeof(buf), "%.*g", prec, (double)v);
        if ((float)std::strtod(buf, nullptr) == v) return std::string(buf);
    }
    std::snprintf(buf, sizeof(buf), "%.9g", (double)v);
    return std::string(buf);
}

// buildTelemetryJson — PURE: serialize a TelemetryState into the telemetry JSON
// contract, keys IN ORDER (sensors, raw, error, output, leftPWM, rightPWM, hz,
// line). Manual string building (no ArduinoJson); returns std::string. Mirrors
// the value semantics of buildTelemetryJson() in line_follower.ino.
inline std::string buildTelemetryJson(const TelemetryState& t) {
    std::string out = "{\"sensors\":[";
    for (int i = 0; i < 4; i++) {
        out += t.sensors[i] ? "true" : "false";
        if (i < 3) out += ",";
    }
    out += "],\"raw\":[";
    for (int i = 0; i < 4; i++) {
        out += std::to_string((unsigned)t.raw[i]);
        if (i < 3) out += ",";
    }
    out += "],\"error\":";
    out += lfFloatToJson(t.error);
    out += ",\"output\":";
    out += lfFloatToJson(t.output);
    out += ",\"leftPWM\":";
    out += std::to_string((unsigned)t.leftPWM);
    out += ",\"rightPWM\":";
    out += std::to_string((unsigned)t.rightPWM);
    out += ",\"hz\":";
    out += std::to_string((unsigned long)t.hz);
    out += ",\"line\":";
    out += t.line ? "true" : "false";
    out += "}";
    return out;
}

}  // namespace lf

#endif  // LF_LOGIC_CORE_HPP
