//==== ESP32 LINE FOLLOWER (MINIMALIST V13) ====
// Wiring: ENA=25 IN1=26 IN2=27 | ENB=14 IN3=12 IN4=13
//         Sensors S_L1=35 S_L2=34 S_R1=32 S_R2=33 (black=1 white=0)
//         BUZZER=23 | Layout: [L1]--[R1] front, [L2]  [R2] back
// LOCAL HOST: set ENABLE_WIFI 0 below to compile out ALL networking.
//             At runtime, open the page and hit "STOP HOST" (/stop) to kill it.

//==== PINS ====
#define ENA 25
#define IN1 26
#define IN2 27
#define ENB 14
#define IN3 12
#define IN4 13

#define S_L1 35
#define S_L2 34
#define S_R1 32
#define S_R2 33

#define BUZZER 23

#include <Preferences.h>   // NVS flash config (always compiled)

#define PWM_FREQ        5000
#define PWM_RESOLUTION  8
#define PWM_CH_LEFT     2
#define PWM_CH_RIGHT    3

//==== TUNING ====
#define ENABLE_WIFI 1   // set to 0 to DISABLE the local host entirely (competition / no-wireless mode)

// All live-tunable knobs live here. Defaults match the old SPEED_* values + delay(8).
// Edited via the local host (ENABLE_WIFI=1), saved to NVS flash, and reloaded at
// boot in BOTH builds so wireless-off runs use the last tuned values.
struct Config {
  uint8_t  spFull=210, spCruise=175, spTurn=190, spBack=80, sp180F=150, sp180B=120, spPivot=170, spCreep=90;
  uint16_t hz=125;        // control loop rate (old delay(8) ~ 125 Hz)
  uint16_t lfOuter=45;    // outer sensor->axle distance (mm) — DISPLAY/PERSIST ONLY
  uint16_t lfInner=60;    // inner sensor->axle distance (mm) — DISPLAY/PERSIST ONLY
};
Config cfg;
// NOTE: on a 4-sensor DIGITAL bot lfOuter/lfInner have NO automatic control effect
// (no geometry math is done on them) — they are persisted + displayed only.

int lastSeen_dir = 0;          // 1=right, -1=left, 0=straight. NOTE: this now KEEPS the
                               // last real turn direction across straights (it is no longer
                               // reset to 0 on FORWARD) so a head-on 90 corner still knows
                               // which way to pivot when it briefly goes blind.
const char* mode = "INIT";

// prototypes
bool readSensor(int pin);
void pwmWrite(uint8_t ch, uint8_t pin, int duty);
void motorSetup();
void motorLeftFwd(int s);  void motorLeftBack(int s);
void motorRightFwd(int s); void motorRightBack(int s);
void motorStop();
void loadConfig();
void saveConfig();

//==== NVS CONFIG (always compiled) ====
Preferences prefs;

void loadConfig() {
  prefs.begin("lf", true);              // read-only
  if (prefs.getBool("saved", false)) {  // only override defaults if we saved before
    cfg.spFull   = prefs.getUChar("spFull",   cfg.spFull);
    cfg.spCruise = prefs.getUChar("spCruise", cfg.spCruise);
    cfg.spTurn   = prefs.getUChar("spTurn",   cfg.spTurn);
    cfg.spBack   = prefs.getUChar("spBack",   cfg.spBack);
    cfg.sp180F   = prefs.getUChar("sp180F",   cfg.sp180F);
    cfg.sp180B   = prefs.getUChar("sp180B",   cfg.sp180B);
    cfg.spPivot  = prefs.getUChar("spPivot",  cfg.spPivot);
    cfg.spCreep  = prefs.getUChar("spCreep",  cfg.spCreep);
    cfg.hz       = prefs.getUShort("hz",      cfg.hz);
    cfg.lfOuter  = prefs.getUShort("lfOuter", cfg.lfOuter);
    cfg.lfInner  = prefs.getUShort("lfInner", cfg.lfInner);
  }
  prefs.end();
}

void saveConfig() {
  prefs.begin("lf", false);             // read-write
  prefs.putUChar("spFull",   cfg.spFull);
  prefs.putUChar("spCruise", cfg.spCruise);
  prefs.putUChar("spTurn",   cfg.spTurn);
  prefs.putUChar("spBack",   cfg.spBack);
  prefs.putUChar("sp180F",   cfg.sp180F);
  prefs.putUChar("sp180B",   cfg.sp180B);
  prefs.putUChar("spPivot",  cfg.spPivot);
  prefs.putUChar("spCreep",  cfg.spCreep);
  prefs.putUShort("hz",      cfg.hz);
  prefs.putUShort("lfOuter", cfg.lfOuter);
  prefs.putUShort("lfInner", cfg.lfInner);
  prefs.putBool("saved", true);         // LAST: marks the blob valid
  prefs.end();
}

//==== WIFI / LOCAL HOST ====
#if ENABLE_WIFI
#include <WiFi.h>
#include <WebServer.h>

WebServer server(80);
bool hostAlive = true;

void handleRoot();
void handleStop();
void handleSet();
void startHost();
void wifiOff();

// Minimal dark page head (no auto-refresh — it would fight form typing).
static const char PAGE_HEAD[] PROGMEM =
  "<!doctype html><html><head>"
  "<meta name='viewport' content='width=device-width,initial-scale=1'>"
  "<style>body{background:#111;color:#0f0;font-family:monospace;max-width:360px;margin:auto;padding:10px}"
  "input{width:80px;background:#000;color:#0f0;border:1px solid #0f0}"
  "label{display:block;margin:4px 0}"
  ".b{display:inline-block;margin-top:10px;padding:8px 14px;color:#fff;text-decoration:none;border-radius:5px}"
  ".save{background:#070}.stop{background:#900}</style></head><body>";

// one labeled number input row
static String field(const char* id, const char* name, int val, int lo, int hi) {
  return "<label>" + String(name) + " <input type=number name='" + id + "' value='" +
         String(val) + "' min='" + String(lo) + "' max='" + String(hi) + "'></label>";
}

void startHost() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP("LineFollower", "12345678");   // default IP 192.168.4.1
  server.on("/", handleRoot);
  server.on("/set", handleSet);
  server.on("/stop", handleStop);
  server.begin();
}

void handleRoot() {
  bool l1 = readSensor(S_L1), l2 = readSensor(S_L2);
  bool r1 = readSensor(S_R1), r2 = readSensor(S_R2);
  String h = FPSTR(PAGE_HEAD);
  h += "<h3>Line Follower</h3>";
  h += "<p>L2 L1 R1 R2 = " + String(l2) + " " + String(l1) + " " +
       String(r1) + " " + String(r2) + " | mode: " + String(mode) +
       " <a class='b save' href='/'>reload</a></p>";
  h += "<form action='/set' method='get'>";
  h += field("spFull",   "Full speed",   cfg.spFull,   0, 255);
  h += field("spCruise", "Cruise",       cfg.spCruise, 0, 255);
  h += field("spTurn",   "Turn",         cfg.spTurn,   0, 255);
  h += field("spBack",   "Back",         cfg.spBack,   0, 255);
  h += field("sp180F",   "180 fwd",      cfg.sp180F,   0, 255);
  h += field("sp180B",   "180 back",     cfg.sp180B,   0, 255);
  h += field("spPivot",  "Pivot",        cfg.spPivot,  0, 255);
  h += field("spCreep",  "Creep",        cfg.spCreep,  0, 255);
  h += field("hz",       "Loop Hz",      cfg.hz,      20, 500);
  h += field("lfOuter",  "Lf outer mm",  cfg.lfOuter,  0, 500);
  h += field("lfInner",  "Lf inner mm",  cfg.lfInner,  0, 500);
  h += "<br><button class='b save' type='submit'>APPLY &amp; SAVE</button></form>";
  h += "<a class='b stop' href='/stop'>STOP HOST</a></body></html>";
  server.send(200, "text/html", h);
}

// apply one field if present, clamped to [lo,hi]
static uint16_t arg16(const char* id, uint16_t cur, int lo, int hi) {
  if (!server.hasArg(id)) return cur;
  return (uint16_t)constrain(server.arg(id).toInt(), lo, hi);
}

void handleSet() {
  cfg.spFull   = arg16("spFull",   cfg.spFull,   0, 255);
  cfg.spCruise = arg16("spCruise", cfg.spCruise, 0, 255);
  cfg.spTurn   = arg16("spTurn",   cfg.spTurn,   0, 255);
  cfg.spBack   = arg16("spBack",   cfg.spBack,   0, 255);
  cfg.sp180F   = arg16("sp180F",   cfg.sp180F,   0, 255);
  cfg.sp180B   = arg16("sp180B",   cfg.sp180B,   0, 255);
  cfg.spPivot  = arg16("spPivot",  cfg.spPivot,  0, 255);
  cfg.spCreep  = arg16("spCreep",  cfg.spCreep,  0, 255);
  cfg.hz       = arg16("hz",       cfg.hz,      20, 500);
  cfg.lfOuter  = arg16("lfOuter",  cfg.lfOuter,  0, 500);
  cfg.lfInner  = arg16("lfInner",  cfg.lfInner,  0, 500);
  saveConfig();                          // APPLY == SAVE (live + permanent in NVS)
  server.sendHeader("Location", "/");    // back to the form
  server.send(303);
}

void handleStop() {
  server.send(200, "text/html",
    "<!doctype html><body style='background:#111;color:#0f0;font-family:monospace;"
    "text-align:center'><h2>Host stopped</h2></body>");
  wifiOff();
}

void wifiOff() {
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  hostAlive = false;
}
#endif // ENABLE_WIFI

//==== SENSORS ====
bool readSensor(int pin) {
  int count = 0;
  for (int i = 0; i < 3; i++) {
    if (digitalRead(pin)) count++;
    delayMicroseconds(100);
  }
  return count >= 2;
}

//==== MOTORS ====
void pwmWrite(uint8_t ch, uint8_t pin, int duty) {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3,0,0)
  ledcWrite(pin, constrain(duty, 0, 255));
#else
  ledcWrite(ch, constrain(duty, 0, 255));
#endif
}

void motorSetup() {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3,0,0)
  ledcAttach(ENA, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(ENB, PWM_FREQ, PWM_RESOLUTION);
#else
  ledcSetup(PWM_CH_LEFT,  PWM_FREQ, PWM_RESOLUTION);
  ledcSetup(PWM_CH_RIGHT, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(ENA, PWM_CH_LEFT);
  ledcAttachPin(ENB, PWM_CH_RIGHT);
#endif
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  motorStop();
}

void motorLeftFwd(int s)  { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);  pwmWrite(PWM_CH_LEFT,  ENA, s); }
void motorLeftBack(int s) { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); pwmWrite(PWM_CH_LEFT,  ENA, s); }
void motorRightFwd(int s) { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);  pwmWrite(PWM_CH_RIGHT, ENB, s); }
void motorRightBack(int s){ digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); pwmWrite(PWM_CH_RIGHT, ENB, s); }

void motorStop() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  pwmWrite(PWM_CH_LEFT,  ENA, 0);
  pwmWrite(PWM_CH_RIGHT, ENB, 0);
}

//==== SETUP & LOOP ====
void setup() {
  Serial.begin(115200);
  loadConfig();                 // pull saved tuning from NVS (runs in BOTH wifi builds)
  pinMode(S_L1, INPUT); pinMode(S_L2, INPUT);
  pinMode(S_R1, INPUT); pinMode(S_R2, INPUT);
  motorSetup();
  for (int i = 0; i < 3; i++) { tone(BUZZER, 1000, 200); delay(400); }
#if ENABLE_WIFI
  startHost();
#endif
  Serial.println("Line follower ready");
}

void loop() {
  bool l1 = readSensor(S_L1);
  bool l2 = readSensor(S_L2);
  bool r1 = readSensor(S_R1);
  bool r2 = readSensor(S_R2);

  if (l1 && r1 && l2 && r2) {                 // 1. CROSSROAD
    motorLeftFwd(cfg.spFull);  motorRightFwd(cfg.spFull);
    mode = "CROSSROAD";
  } else if (l1 && r1) {                       // 2. FORWARD (front pair on line)
    motorLeftFwd(cfg.spCruise);  motorRightFwd(cfg.spCruise);
    // NOTE: lastSeen_dir is intentionally NOT reset to 0 here, so the blind
    // 90-corner case below still remembers the last real turn direction.
    mode = "FORWARD";
  } else if (l1 && !r1 && l2) {                // 3. 180 RIGHT
    motorLeftFwd(cfg.sp180F); motorRightBack(cfg.sp180B);
    lastSeen_dir = 1; mode = "180 RIGHT";
  } else if (l1 && !r1) {                      // 4. TURN RIGHT
    motorLeftFwd(cfg.spTurn);  motorRightBack(cfg.spBack);
    lastSeen_dir = 1; mode = "TURN RIGHT";
  } else if (!l1 && r1 && r2) {                // 5. 180 LEFT
    motorLeftBack(cfg.sp180B); motorRightFwd(cfg.sp180F);
    lastSeen_dir = -1; mode = "180 LEFT";
  } else if (!l1 && r1) {                      // 6. TURN LEFT
    motorLeftBack(cfg.spBack); motorRightFwd(cfg.spTurn);
    lastSeen_dir = -1; mode = "TURN LEFT";
  } else if (l2 && !r2) {                      // 7. HARD LEFT
    motorLeftBack(cfg.sp180B); motorRightFwd(cfg.sp180F);
    lastSeen_dir = -1; mode = "HARD LEFT";
  } else if (!l2 && r2) {                      // 8. HARD RIGHT
    motorLeftFwd(cfg.sp180F); motorRightBack(cfg.sp180B);
    lastSeen_dir = 1; mode = "HARD RIGHT";
  } else {                                     // 9. ALL WHITE -> line lost / 90 corner
    // Rotate IN PLACE toward the last seen side (one wheel fwd, one back) so the
    // robot spins on the spot and sweeps a sensor back onto a perpendicular
    // (90-degree / zig-zag) line, instead of arcing forward off the track.
    if (lastSeen_dir > 0) {
      motorLeftFwd(cfg.spPivot); motorRightBack(cfg.spPivot);
      mode = "PIVOT RIGHT";
    } else if (lastSeen_dir < 0) {
      motorLeftBack(cfg.spPivot); motorRightFwd(cfg.spPivot);
      mode = "PIVOT LEFT";
    } else {
      // No turn seen yet at all (e.g. start of run) -> creep straight slowly
      // until a sensor finds the line.
      motorLeftFwd(cfg.spCreep); motorRightFwd(cfg.spCreep);
      mode = "CREEP FWD";
    }
  }

  Serial.printf("L2=%d L1=%d R1=%d R2=%d -> ", l2, l1, r1, r2);
  Serial.println(mode);

#if ENABLE_WIFI
  if (hostAlive) server.handleClient();
#endif

  // Loop rate from cfg.hz (old fixed delay(8) ~= 125 Hz). Clamped 1..100 ms.
  uint16_t d = (cfg.hz ? 1000 / cfg.hz : 8);
  if (d < 1) d = 1; if (d > 100) d = 100;
  delay(d);
}
