# Requirements Document

## Introduction

This feature delivers a single, complete, production-ready ESP32 Arduino sketch (`.ino`) for a competitive 4-sensor differential-drive line follower robot. The firmware integrates real-time sensor reading, a PID steering controller, LEDC-based motor control, a non-blocking WiFi access point with a WebSocket-driven tuning dashboard, and flash-backed configuration persistence. The overriding design priority is control-loop timing: WiFi, telemetry, and UI services must never stall the sense-compute-actuate cycle, which targets a 1000 Hz loop rate.

The deliverable is one `.ino` file with all code fully written (no TODOs, no placeholders), opening with a wiring guide comment block and closing with a calibration guide comment block.

### Confirmed Design Decisions

- **Motor driver:** L298N is the default target; L293D and TB6612FNG documented as swap-in alternatives.
- **Sensor mode:** Digital is the default (uncommented) mode; analog is enabled via `#define ANALOG_SENSORS`.
- **GPIO assignment:** Sensible ESP32 GPIOs chosen, avoiding flash pins (GPIO 6–11) and other problematic pins; analog sensors placed on ADC1 pins to avoid WiFi/ADC2 conflict.
- **Persistence:** Config Save/Load to flash (NVS) is included.
- **lfMm:** Stored and displayed only; no runtime control effect.
- **Motor direction:** Forward-only differential drive; reverse spin is not used.
- **Error scale:** Fixed at −3.0 to +3.0.
- **Loop target:** 1000 Hz.

## Glossary

- **Firmware**: The complete ESP32 Arduino program contained in the single `.ino` file.
- **Control_Loop**: The repeating sense-compute-actuate cycle executed in the Arduino `loop()` function.
- **Sensor_Module**: The firmware component that reads the 4 IR sensors and returns line-detection results.
- **PID_Controller**: The firmware component that computes steering correction from sensor-derived error.
- **Motor_Controller**: The firmware component that drives the two DC motors using ESP32 LEDC PWM.
- **WiFi_Service**: The firmware component providing the SoftAP, HTTP server (port 80), and WebSocket server (port 81).
- **Telemetry_Service**: The firmware component that broadcasts sensor and PID state over WebSocket on a timed interval.
- **Config_Store**: The firmware component that holds the runtime `Config` struct and persists it to NVS flash.
- **Dashboard**: The embedded web user interface served as an HTML string literal.
- **Config**: The single tuning struct holding all adjustable parameters (baseSpeed, maxSpeed, Kp, Ki, Kd, threshold, blackLine, lfMm, turnMult, lostBehavior).
- **Active_Sensor**: A sensor whose reading indicates the line is detected, after color-inversion handling.
- **Error**: The line-position error value in the range −3.0 to +3.0, derived from active sensors and their weights.
- **Lost_Line**: The condition in which zero sensors detect the line.
- **LEDC**: The ESP32 LED Control peripheral used for hardware PWM generation.
- **NVS**: The ESP32 Non-Volatile Storage subsystem used for flash persistence (via the Preferences library).
- **Hot_Path**: The portion of the Control_Loop executed every cycle for sensing, control, and actuation.
- **DEBUG**: The compile-time flag that gates all serial output.

## Requirements

### Requirement 1: File Structure and Deliverable Format

**User Story:** As a robotics developer, I want a single self-contained `.ino` file with a fixed section order and embedded guides, so that I can flash, wire, and calibrate the robot without external files.

#### Acceptance Criteria

1. THE Firmware SHALL be delivered as a single `.ino` file containing all source code with no TODO markers and no placeholder stubs.
2. THE Firmware SHALL organize source code into the following sections in order: PINS, TUNING, WIFI & SERVER, SENSOR, PID, MOTOR, WEB UI, SETUP & LOOP.
3. THE Firmware SHALL separate each section with a banner comment of the form `//══════ SECTIONNAME ══════`.
4. THE Firmware SHALL begin with a wiring guide comment block listing every pin connection as ESP32 pin → component pin → function.
5. THE Firmware SHALL end with a calibration guide comment block covering setting the sensor threshold, tuning Kp then Ki then Kd in order, the lfMm field meaning, and testing lost-line behavior.
6. THE Firmware SHALL define all motor and sensor GPIO numbers as named constants within the PINS section, choosing ESP32 GPIOs that exclude flash pins GPIO 6 through GPIO 11.
7. WHERE analog sensor mode is selected, THE Firmware SHALL assign each sensor input to an ADC1-capable GPIO.

### Requirement 2: Tuning Configuration Structure

**User Story:** As a robotics developer, I want all tunable parameters in one struct with documented defaults, so that I can adjust behavior from one place and over the air.

#### Acceptance Criteria

1. THE Config_Store SHALL define a single `Config` struct containing the fields baseSpeed, maxSpeed, Kp, Ki, Kd, threshold, blackLine, lfMm, turnMult, and lostBehavior.
2. THE Config_Store SHALL initialize Config defaults to baseSpeed=160, maxSpeed=220, Kp=2.0, Ki=0.0, Kd=1.2, threshold=2048, blackLine=true, lfMm=155, turnMult=1.0, and lostBehavior=0.
3. THE Config_Store SHALL treat lostBehavior value 0 as stop, value 1 as continue using last error, and value 2 as pivot toward last error.
4. THE Config_Store SHALL store and expose the lfMm field for display without applying lfMm to any control computation.

### Requirement 3: Sensor Reading

**User Story:** As a robotics developer, I want reliable 4-sensor line detection in both digital and analog modes, so that I can match the firmware to my sensor hardware.

#### Acceptance Criteria

1. THE Sensor_Module SHALL read all 4 IR sensors and return an array of 4 boolean values where true indicates the line is detected.
2. WHERE the `ANALOG_SENSORS` compile-time flag is undefined, THE Sensor_Module SHALL read each sensor as a digital input.
3. WHERE the `ANALOG_SENSORS` compile-time flag is defined, THE Sensor_Module SHALL read each sensor as an analog value and compare the raw value to Config.threshold to determine detection.
4. WHILE Config.blackLine is false, THE Sensor_Module SHALL invert the detection comparison result to track a light line on a dark surface.
5. THE Sensor_Module SHALL execute one full 4-sensor read on every Control_Loop cycle.

### Requirement 4: PID Steering Control

**User Story:** As a robotics developer, I want a weighted PID controller that produces left and right motor commands, so that the robot follows the line accurately at speed.

#### Acceptance Criteria

1. THE PID_Controller SHALL apply the fixed weights {−3, −1, +1, +3} to sensors {S1, S2, S3, S4} respectively.
2. WHEN at least one sensor is active, THE PID_Controller SHALL compute Error as the sum of (active sensor weight) divided by the count of active sensors, yielding a value in the range −3.0 to +3.0.
3. THE PID_Controller SHALL compute correction as Kp×Error + Ki×integral + Kd×(Error − lastError).
4. THE PID_Controller SHALL clamp the integral term to the range −50 to +50.
5. THE PID_Controller SHALL store the current Error as lastError after each computation.
6. THE PID_Controller SHALL compute leftPWM as baseSpeed + correction×turnMult, clamped to the range 0 to maxSpeed.
7. THE PID_Controller SHALL compute rightPWM as baseSpeed − correction×turnMult, clamped to the range 0 to maxSpeed.
8. WHEN a Lost_Line condition occurs and lostBehavior is 0, THE PID_Controller SHALL command both motors to stop.
9. WHEN a Lost_Line condition occurs and lostBehavior is 1, THE PID_Controller SHALL continue steering using the last computed Error.
10. WHEN a Lost_Line condition occurs and lostBehavior is 2, THE PID_Controller SHALL pivot toward the side indicated by the sign of lastError by driving the outer motor and stopping the inner motor.
11. WHEN a Lost_Line condition occurs and lostBehavior is 2 and lastError is exactly 0.0, THE PID_Controller SHALL pivot right by driving the right motor and stopping the left motor.

### Requirement 5: Motor Control

**User Story:** As a robotics developer, I want hardware-timed motor PWM with no timing conflicts, so that motor output is precise and never blocks the control loop.

#### Acceptance Criteria

1. THE Motor_Controller SHALL generate all motor PWM using the ESP32 LEDC peripheral and SHALL NOT use `analogWrite()`.
2. THE Motor_Controller SHALL assign each PWM output to a distinct, non-conflicting LEDC channel.
3. THE Motor_Controller SHALL provide a `setMotor(side, direction, pwm)` function that drives one motor at the given PWM duty.
4. THE Motor_Controller SHALL provide a `stopAll()` function that sets both motors to zero output.
5. THE Motor_Controller SHALL constrain every commanded PWM duty to the configured LEDC resolution range.

### Requirement 6: WiFi Access Point and Servers

**User Story:** As a robotics operator, I want the robot to host its own WiFi access point and web servers, so that I can connect and tune it without external infrastructure.

#### Acceptance Criteria

1. THE WiFi_Service SHALL start a SoftAP with SSID "LineFollower", password "12345678", and IP address 192.168.4.1.
2. THE WiFi_Service SHALL serve the Dashboard over HTTP on port 80.
3. THE WiFi_Service SHALL provide a WebSocket server on port 81 for bidirectional real-time data.
4. IF the configured HTTP port and WebSocket port are equal, THEN THE WiFi_Service SHALL fail startup and report a port-conflict error through DEBUG output.
5. THE WiFi_Service SHALL service all HTTP and WebSocket events on every Control_Loop cycle without blocking the Hot_Path.
6. IF a WebSocket connection is lost, THEN THE Dashboard SHALL attempt to reconnect automatically.

### Requirement 7: Live Configuration Updates

**User Story:** As a robotics operator, I want my dashboard changes to take effect instantly without rebooting, so that I can tune the robot while it runs.

#### Acceptance Criteria

1. WHEN the WiFi_Service receives a WebSocket message, THE Config_Store SHALL parse the message as JSON and update the matching Config fields.
2. WHEN Config fields are updated from a WebSocket message, THE Firmware SHALL apply the new values to subsequent control computations without a reboot.
3. IF a received WebSocket message contains invalid JSON, THEN THE Config_Store SHALL retain the previous Config values.
4. IF a received Config value fails range validation, THEN THE Config_Store SHALL reject that value, retain the previous value for that field, and report the rejection through DEBUG output.

### Requirement 8: Telemetry Broadcasting

**User Story:** As a robotics operator, I want real-time readouts of sensors and control state, so that I can observe and diagnose behavior live.

#### Acceptance Criteria

1. THE Telemetry_Service SHALL broadcast a state message containing the 4 sensor readings, raw sensor values, Error, PID output, leftPWM, rightPWM, loop frequency, and line status over WebSocket.
2. THE Telemetry_Service SHALL gate broadcasts with a `millis()` timer targeting a 40 millisecond interval, and SHALL continue broadcasting using the actual measured interval when timing drifts under load.
3. THE Telemetry_Service SHALL compute the loop frequency using `micros()` timing of the Control_Loop.

### Requirement 9: Configuration Persistence

**User Story:** As a robotics operator, I want to save and reload my tuning to flash, so that my settings survive power cycles.

#### Acceptance Criteria

1. WHEN the operator triggers a save action from the Dashboard, THE Config_Store SHALL persist all Config fields to NVS flash.
2. WHEN the operator triggers a load action from the Dashboard, THE Config_Store SHALL read all Config fields from NVS flash and apply them to subsequent control computations.
3. WHEN the Firmware starts, THE Config_Store SHALL load persisted Config values from NVS flash if a saved configuration exists.
4. IF no saved configuration exists at startup, THEN THE Config_Store SHALL use the built-in Config defaults.

### Requirement 10: Web Dashboard User Interface

**User Story:** As a robotics operator, I want a self-contained dark-themed dashboard with controls and live readouts, so that I can tune and monitor the robot from a browser with no internet.

#### Acceptance Criteria

1. THE Dashboard SHALL be embedded as an HTML string literal in the Firmware with no external files, no CDN references, and no third-party frameworks such as Bootstrap or jQuery.
2. THE Dashboard SHALL render a dark background (#0f1117) with a monospace typeface.
3. THE Dashboard SHALL present a left panel with an input control for every Config field and an Apply button that sends the values as JSON over WebSocket.
4. THE Dashboard SHALL present left-panel Save and Load controls that trigger flash persistence actions.
5. THE Dashboard SHALL present a right panel showing S1–S4 visual bars with raw numeric values, a color-coded Error indicator spanning −3.0 to +3.0, the PID output, the left and right PWM values, the loop frequency in Hz, and a status badge reading ON LINE or LOST LINE.
6. WHEN the Telemetry_Service broadcasts a state message, THE Dashboard SHALL update the right-panel readouts to reflect the received values.

### Requirement 11: Setup and Control Loop Timing

**User Story:** As a robotics developer, I want a deterministic non-blocking control loop that prioritizes timing, so that the robot performs reliably at competitive speed.

#### Acceptance Criteria

1. WHEN the Firmware starts, THE Firmware SHALL initialize the sensor pins, LEDC channels, WiFi SoftAP, HTTP server, WebSocket server, and serial output during `setup()`.
2. THE Control_Loop SHALL, on every cycle and in order, read the sensors, run the PID computation, set the motors, and service WiFi and WebSocket events.
3. THE Control_Loop SHALL broadcast telemetry only when the 40 millisecond `millis()` interval has elapsed.
4. THE Control_Loop SHALL NOT call `delay()`.
5. THE Firmware SHALL gate all serial output behind the `DEBUG` compile-time flag and SHALL NOT emit serial output from the Hot_Path when DEBUG is undefined.
6. THE Firmware SHALL be structured so that no WiFi, WebSocket, or telemetry operation blocks the sensor, PID, or motor stages of the Control_Loop.
7. THE Firmware SHALL target a Control_Loop frequency of 1000 Hz.
