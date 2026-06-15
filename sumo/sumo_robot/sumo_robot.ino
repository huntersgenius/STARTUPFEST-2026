/* ============================================================================
 *  COMPETITIVE SUMO ROBOT FIRMWARE  -  ESP8684 (ESP32-C2 core, Arduino)
 *  National-level autonomous sumo bot
 * ----------------------------------------------------------------------------
 *  PIN MAP  (every GPIO and its function)
 * ----------------------------------------------------------------------------
 *    L298N MOTOR DRIVER
 *      D3 / GPIO3  ENA  -> Left  motor PWM / enable
 *      D4 / GPIO4  IN1  -> Left  motor direction A
 *      D6 / GPIO6  IN2  -> Left  motor direction B
 *      D5 / GPIO5  ENB  -> Right motor PWM / enable
 *      D7 / GPIO7  IN3  -> Right motor direction A
 *      D8 / GPIO8  IN4  -> Right motor direction B
 *
 *    FRONT LINE SENSORS  (HIGH = white edge detected; polarity auto-calibrated)
 *      D1 / GPIO1  FRONT LEFT
 *      D2 / GPIO2  FRONT RIGHT
 *
 *    ULTRASONIC (front, opponent detection) - SINGLE SIGNAL WIRE
 *      D0 / GPIO0  SIG  (one pin: driven as TRIG output, then read as ECHO)
 * ----------------------------------------------------------------------------
 *  PWM: ESP32 has no analogWrite(). LEDC peripheral is used via
 *  ledcSetup() / ledcAttachPin() / ledcWrite() (Arduino-ESP32 core v2.x).
 *  See the TUNING GUIDE at the bottom for the core v3.x equivalent.
 *
 *  ULTRASONIC: this build uses a 3-pin / single-signal sensor (e.g. Ping)))
 *  style). The same GPIO is switched to OUTPUT to send the trigger pulse,
 *  then to INPUT to time the returning echo.
 *
 *  TIMING: the main loop() never calls delay(); all timed behaviour uses
 *  millis(). (delay() is only used in setup() for the mandatory start wait.)
 * ==========================================================================*/

// =============================== PIN DEFINES ================================
#define PIN_ENA   3     // Left  motor enable / PWM   (D3)
#define PIN_IN1   4     // Left  motor dir A          (D4)
#define PIN_IN2   6     // Left  motor dir B          (D6)
#define PIN_ENB   5     // Right motor enable / PWM   (D5)
#define PIN_IN3   7     // Right motor dir A          (D7)
#define PIN_IN4   8     // Right motor dir B          (D8)

#define PIN_FL    1     // Front left  line sensor    (D1)
#define PIN_FR    2     // Front right line sensor    (D2)

#define PIN_US    0     // Ultrasonic single signal wire (D0)

// =============================== LEDC PWM CONFIG ============================
#define PWM_FREQ        20000   // 20 kHz -> silent, smooth drive
#define PWM_RES_BITS    8       // 8-bit -> duty 0..255
#define PWM_CH_LEFT     0       // LEDC channel for left motor (ENA)
#define PWM_CH_RIGHT    1       // LEDC channel for right motor (ENB)

// =============================== SPEED LEVELS ==============================
#define SPEED_SLOW      150     // careful search rotation
#define SPEED_NORMAL    200     // cruise / approach
#define SPEED_ATTACK    255     // full-power push / burst

// =============================== BEHAVIOUR TUNING ==========================
#define ATTACK_DISTANCE_CM   60   // SEARCH -> ATTACK when opponent closer than this
#define BURST_DISTANCE_CM    15   // full-speed burst when this close
#define ULTRA_MAX_CM         150  // readings beyond this mean "no target"

#define SEARCH_ESCALATE_MS   2000 // slow scan time before speeding up rotation
#define SEARCH_LUNGE_MS      4000 // total no-find time before a forward lunge
#define SEARCH_LUNGE_DUR_MS  400  // how long the forward lunge lasts

#define ATTACK_TIMEOUT_MS    1500 // lose opponent this long -> back to SEARCH

#define EDGE_REVERSE_MS      220  // front-edge reverse duration
#define EDGE_SPIN_MS         320  // front-edge 180-ish spin duration

#define CAL_SAMPLES          100  // line-sensor samples per sensor at startup
#define START_DELAY_MS       5000 // mandatory delay after match start signal

// =============================== STATE MACHINE =============================
enum RobotState { CALIBRATE, SEARCH, ATTACK, EVADE };
RobotState state = CALIBRATE;

// Evade sub-phases so the escape maneuver runs without blocking delay().
// With only two front sensors, the escape is always reverse-then-spin.
enum EvadePhase { EV_NONE, EV_FRONT_REVERSE, EV_FRONT_SPIN };
EvadePhase evadePhase = EV_NONE;
uint32_t   evadePhaseStart = 0;   // millis() when current evade phase began
int        evadeSpinDir   = 1;    // +1 spin right (CW), -1 spin left (CCW)

// =============================== GLOBAL STATE ==============================
#define NUM_LINE_SENSORS 2
const uint8_t lineSensorPins[NUM_LINE_SENSORS] = {PIN_FL, PIN_FR};
// Calibrated digital level that means "edge/white" for each sensor
// (index 0 = FL, 1 = FR). Auto-detected at startup.
int edgeActiveLevel[NUM_LINE_SENSORS] = {HIGH, HIGH};

uint32_t searchStart   = 0;   // when the current SEARCH episode began
uint32_t lungeStart     = 0;  // when a search lunge began (0 = not lunging)
int      searchBias    = 1;   // +1 sweep right, -1 sweep left; alternates
uint32_t lastSeenTime  = 0;   // last time opponent was within range
float    lastDistance  = ULTRA_MAX_CM; // previous ultrasonic reading

// =============================== PROTOTYPES ================================
// Explicit declarations so the build never depends on Arduino's auto-prototype
// generation (which can misplace prototypes for user-defined types like
// EvadePhase, causing compile errors).
void  calibrate();
bool  checkEdges();
void  startEvade(EvadePhase phase);
void  runEvade();
void  endEvade();
void  runSearch();
void  runAttack();
float readDistanceCm();
bool  isEdge(uint8_t idx);
void  leftMotor(int speed);
void  rightMotor(int speed);
void  drive(int left, int right);
void  stopMotors();
void  forward(int s);
void  backward(int s);
void  spin(int dir, int s);
void  blinkLed(int times, int ms);

// ===========================================================================
//  SETUP
// ===========================================================================
void setup() {
  // Motor direction pins
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);

  // LEDC PWM for the two enable pins (v2.x API as requested)
  ledcSetup(PWM_CH_LEFT,  PWM_FREQ, PWM_RES_BITS);
  ledcSetup(PWM_CH_RIGHT, PWM_FREQ, PWM_RES_BITS);
  ledcAttachPin(PIN_ENA, PWM_CH_LEFT);
  ledcAttachPin(PIN_ENB, PWM_CH_RIGHT);

  // Line sensors
  for (int i = 0; i < NUM_LINE_SENSORS; i++) pinMode(lineSensorPins[i], INPUT);

  // Ultrasonic single-wire: starts idle LOW as an output.
  pinMode(PIN_US, OUTPUT);
  digitalWrite(PIN_US, LOW);

  stopMotors();

  // Mandatory post-start wait (most rulesets require ~5 s). Calibrate first
  // so the LED can confirm readiness within the wait window.
  calibrate();
  delay(START_DELAY_MS);

  // Begin the match.
  state = SEARCH;
  searchStart  = millis();
  lastSeenTime = millis();
  searchBias   = 1;
}

// ===========================================================================
//  MAIN LOOP
//  Edge safety is evaluated EVERY cycle before tactical behaviour, so the
//  robot can never be commanded out of the ring. Nothing here blocks.
// ===========================================================================
void loop() {
  // 1) Highest priority: edge detection overrides every other state.
  if (checkEdges()) {
    runEvade();           // advance the (non-blocking) escape maneuver
    return;
  }

  // 2) If we are mid-evade with no fresh edge, finish the maneuver.
  if (state == EVADE) {
    runEvade();
    return;
  }

  // 3) Tactical behaviour.
  switch (state) {
    case CALIBRATE: calibrate(); state = SEARCH; searchStart = millis(); break;
    case SEARCH:    runSearch(); break;
    case ATTACK:    runAttack(); break;
    case EVADE:     break;        // handled above
  }
}

// ===========================================================================
//  AUTO-CALIBRATION
//  Samples each line sensor CAL_SAMPLES times while the robot rests on the
//  black dohyo, derives the resting level per sensor, and sets the "edge"
//  level to the opposite. This distinguishes black (dohyo) from white (edge)
//  robustly even if a sensor module uses inverted logic. Blinks the LED when
//  done. (ESP32-C2 ADC may be unavailable on these GPIOs, so detection is
//  digital.)
// ===========================================================================
void calibrate() {
  long highCount[NUM_LINE_SENSORS] = {0, 0};

  for (int s = 0; s < CAL_SAMPLES; s++) {
    for (int i = 0; i < NUM_LINE_SENSORS; i++) {
      if (digitalRead(lineSensorPins[i]) == HIGH) highCount[i]++;
    }
    delay(3);   // ~0.3 s sampling window (setup only, not the main loop)
  }

  // Resting (on black) reading dominates; the edge is the opposite level.
  for (int i = 0; i < NUM_LINE_SENSORS; i++) {
    bool restingHigh = highCount[i] > (CAL_SAMPLES / 2);
    edgeActiveLevel[i] = restingHigh ? LOW : HIGH;
  }
}

// ===========================================================================
//  EDGE DETECTION  (always-priority safety)
//  With two front sensors, any white reading triggers a reverse-then-spin
//  escape. Spin direction is chosen away from the side that saw the edge.
// ===========================================================================
bool checkEdges() {
  bool fl = isEdge(0), fr = isEdge(1);

  if (!fl && !fr) return false;   // safe, no edge

  // Choose spin direction away from the side that saw white.
  if (fl && !fr)      evadeSpinDir = 1;   // edge on left  -> spin right
  else if (fr && !fl) evadeSpinDir = -1;  // edge on right -> spin left
  else                evadeSpinDir = searchBias; // both -> use current bias

  startEvade(EV_FRONT_REVERSE);
  return true;
}

// Begin an evade phase: set state, record the phase and its start time.
void startEvade(EvadePhase phase) {
  state = EVADE;
  evadePhase = phase;
  evadePhaseStart = millis();
}

// ===========================================================================
//  EVADE EXECUTION  (non-blocking, millis-timed)
//  Reverse off the edge, then spin away. When the final phase elapses it
//  hands control back to SEARCH so the robot re-engages immediately.
// ===========================================================================
void runEvade() {
  uint32_t now = millis();
  uint32_t elapsed = now - evadePhaseStart;

  switch (evadePhase) {
    case EV_FRONT_REVERSE:
      backward(SPEED_ATTACK);
      if (elapsed >= EDGE_REVERSE_MS) startEvade(EV_FRONT_SPIN);
      break;

    case EV_FRONT_SPIN:
      spin(evadeSpinDir, SPEED_NORMAL);
      if (elapsed >= EDGE_SPIN_MS) endEvade();
      break;

    case EV_NONE:
    default:
      endEvade();
      break;
  }
}

// Finish evading: return to a fresh SEARCH episode.
void endEvade() {
  evadePhase = EV_NONE;
  state = SEARCH;
  searchStart = millis();
  lungeStart = 0;
  searchBias = -searchBias;   // alternate sweep bias each cycle
  stopMotors();
}

// ===========================================================================
//  SEARCH
//  Escalating scan: slow rotation -> faster rotation after SEARCH_ESCALATE_MS
//  -> forward lunge after SEARCH_LUNGE_MS, then re-scan. Sweep bias alternates
//  left/right between cycles. Transitions to ATTACK as soon as the ultrasonic
//  sees a target within ATTACK_DISTANCE_CM.
// ===========================================================================
void runSearch() {
  float d = readDistanceCm();
  lastDistance = d;
  if (d < ATTACK_DISTANCE_CM) {
    state = ATTACK;
    lastSeenTime = millis();
    return;
  }

  uint32_t now = millis();
  uint32_t scanning = now - searchStart;

  // Forward lunge phase: drive ahead briefly to cover new ground, then reset.
  if (lungeStart != 0) {
    if (now - lungeStart < SEARCH_LUNGE_DUR_MS) {
      forward(SPEED_NORMAL);
      return;
    }
    lungeStart = 0;
    searchStart = now;          // restart the scan escalation
    searchBias = -searchBias;   // alternate bias each cycle
    return;
  }

  if (scanning > SEARCH_LUNGE_MS) {
    lungeStart = now;           // begin a lunge
    return;
  }

  // Rotation speed escalates the longer the opponent stays hidden.
  int rotSpeed = (scanning > SEARCH_ESCALATE_MS) ? SPEED_NORMAL : SPEED_SLOW;
  spin(searchBias, rotSpeed);
}

// ===========================================================================
//  ATTACK
//  Charge the opponent. Speed ramps from NORMAL to ATTACK as distance closes,
//  with a maximum burst inside BURST_DISTANCE_CM. If the target is lost the
//  robot performs a brief reacquire micro-sweep, then falls back to SEARCH
//  after ATTACK_TIMEOUT_MS. (A single fixed ultrasonic gives no true bearing,
//  so correction is done by sweeping toward where the target was last seen.)
// ===========================================================================
void runAttack() {
  float d = readDistanceCm();
  uint32_t now = millis();

  if (d >= ATTACK_DISTANCE_CM) {
    // Target lost: reacquire by sweeping toward last bias, then time out.
    if (now - lastSeenTime > ATTACK_TIMEOUT_MS) {
      state = SEARCH;
      searchStart = now;
      lungeStart = 0;
      return;
    }
    spin(searchBias, SPEED_NORMAL);   // micro-sweep to re-find the opponent
    lastDistance = d;
    return;
  }

  // Target in range: commit forward.
  lastSeenTime = now;

  // Ramp speed: closer = faster, full burst when very close.
  int speed;
  if (d < BURST_DISTANCE_CM) {
    speed = SPEED_ATTACK;
  } else {
    // Linear ramp NORMAL..ATTACK across BURST..ATTACK distance band.
    float t = (float)(ATTACK_DISTANCE_CM - d) /
              (float)(ATTACK_DISTANCE_CM - BURST_DISTANCE_CM);
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    speed = SPEED_NORMAL + (int)((SPEED_ATTACK - SPEED_NORMAL) * t);
  }

  // Trajectory correction: if the target is slipping away (distance growing),
  // steer toward the current bias side to keep it in front.
  if (d > lastDistance + 2.0) {
    if (searchBias > 0) drive(speed, speed * 3 / 4);   // veer right
    else                drive(speed * 3 / 4, speed);   // veer left
  } else {
    forward(speed);                                     // straight charge
  }
  lastDistance = d;
}

// ===========================================================================
//  HELPER: read ultrasonic distance in cm over a SINGLE signal wire.
//  The pin is driven OUTPUT to emit the 10 us trigger pulse, then switched to
//  INPUT to time the echo. Returns ULTRA_MAX_CM if no echo.
// ===========================================================================
float readDistanceCm() {
  // Send the trigger pulse.
  pinMode(PIN_US, OUTPUT);
  digitalWrite(PIN_US, LOW);
  delayMicroseconds(3);
  digitalWrite(PIN_US, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_US, LOW);

  // Switch to input and time the echo on the same wire.
  pinMode(PIN_US, INPUT);

  unsigned long timeoutUs = (unsigned long)(ULTRA_MAX_CM * 2.0 * 29.1) + 1000;
  unsigned long dur = pulseIn(PIN_US, HIGH, timeoutUs);
  if (dur == 0) return ULTRA_MAX_CM;

  float cm = dur / 58.0;
  if (cm > ULTRA_MAX_CM) cm = ULTRA_MAX_CM;
  return cm;
}

// ===========================================================================
//  HELPER: returns true if line sensor index (0..1) currently sees the edge.
// ===========================================================================
bool isEdge(uint8_t idx) {
  return digitalRead(lineSensorPins[idx]) == edgeActiveLevel[idx];
}

// ===========================================================================
//  MOTOR HELPERS
// ===========================================================================

// Drive the left motor; speed -255..255 (sign sets direction).
void leftMotor(int speed) {
  bool fwd = speed >= 0;
  int duty = constrain(abs(speed), 0, 255);
  digitalWrite(PIN_IN1, fwd ? HIGH : LOW);
  digitalWrite(PIN_IN2, fwd ? LOW  : HIGH);
  ledcWrite(PWM_CH_LEFT, duty);
}

// Drive the right motor; speed -255..255 (sign sets direction).
void rightMotor(int speed) {
  bool fwd = speed >= 0;
  int duty = constrain(abs(speed), 0, 255);
  digitalWrite(PIN_IN3, fwd ? HIGH : LOW);
  digitalWrite(PIN_IN4, fwd ? LOW  : HIGH);
  ledcWrite(PWM_CH_RIGHT, duty);
}

// Set both motors at once.
void drive(int left, int right) { leftMotor(left); rightMotor(right); }

// Stop both motors.
void stopMotors() { drive(0, 0); }

// Drive straight forward at the given speed.
void forward(int s) { drive(s, s); }

// Drive straight backward at the given speed.
void backward(int s) { drive(-s, -s); }

// Rotate in place. dir > 0 spins right (CW), dir < 0 spins left (CCW).
void spin(int dir, int s) {
  if (dir >= 0) drive(s, -s);   // right
  else          drive(-s, s);   // left
}

// Blink a status LED 'times' times with 'ms' on/off period.
// (No dedicated LED pin in this wiring; kept as a no-op-friendly helper.)
void blinkLed(int times, int ms) {
  (void)times; (void)ms;
}

/* ============================================================================
 *  TUNING GUIDE  -  adjust these to suit your robot, motors and ring
 * ----------------------------------------------------------------------------
 *  SPEEDS (0..255)
 *    SPEED_SLOW    (150)  Rotation speed during the initial calm scan.
 *    SPEED_NORMAL  (200)  Cruise / approach speed.
 *    SPEED_ATTACK  (255)  Full-power push and edge-escape burst.
 *
 *  DISTANCES (cm, ultrasonic)
 *    ATTACK_DISTANCE_CM (60)  Switch SEARCH->ATTACK below this. Raise to grab
 *                             targets sooner; lower to ignore far/false reads.
 *    BURST_DISTANCE_CM  (15)  Slam full power below this distance.
 *    ULTRA_MAX_CM       (150) Anything farther is treated as "no target".
 *
 *  SEARCH TIMERS (ms)
 *    SEARCH_ESCALATE_MS  (2000) Slow-scan time before rotation speeds up.
 *    SEARCH_LUNGE_MS     (4000) Total no-find time before a forward lunge.
 *    SEARCH_LUNGE_DUR_MS (400)  Length of the forward lunge.
 *
 *  ATTACK TIMER (ms)
 *    ATTACK_TIMEOUT_MS  (1500)  Time with no target before returning to SEARCH.
 *
 *  EDGE / EVADE TIMERS (ms)
 *    EDGE_REVERSE_MS (220)  Front-edge reverse duration.
 *    EDGE_SPIN_MS    (320)  Front-edge spin duration (tune to ~180 deg turn).
 *
 *  CALIBRATION
 *    CAL_SAMPLES (100)  Samples per line sensor at startup. Keep the robot on
 *                       the BLACK dohyo (not touching the white border) during
 *                       boot. Polarity is auto-detected into edgeActiveLevel[].
 *    START_DELAY_MS (5000) Mandatory wait after the start signal; match rules.
 *
 *  LINE SENSORS
 *    Two front sensors only: FL (D1) and FR (D2). Edge detection reverses then
 *    spins away from whichever side sees white. There is no rear edge
 *    protection in this wiring - keep the bot facing forward when reversing.
 *
 *  ULTRASONIC (single wire on D0)
 *    Uses one GPIO for both trigger and echo (Ping)))-style 3-pin sensor). If
 *    you ever move to a 4-pin HC-SR04, split PIN_US into separate TRIG/ECHO
 *    pins and restore the two-pin readDistanceCm().
 *
 *  MOTOR DIRECTION
 *    If a wheel runs backwards, swap its IN pins in the PIN DEFINES, or negate
 *    the sign passed to leftMotor()/rightMotor().
 *
 *  PWM API (Arduino-ESP32 core v3.x instead of v2.x)
 *    Replace the ledcSetup()/ledcAttachPin() calls in setup() with:
 *        ledcAttach(PIN_ENA, PWM_FREQ, PWM_RES_BITS);
 *        ledcAttach(PIN_ENB, PWM_FREQ, PWM_RES_BITS);
 *    and change ledcWrite(PWM_CH_LEFT, duty)  -> ledcWrite(PIN_ENA, duty)
 *           and ledcWrite(PWM_CH_RIGHT, duty) -> ledcWrite(PIN_ENB, duty).
 * ==========================================================================*/
