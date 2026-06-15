[14/06/2026 20:09] ¢: /*
 * ================================================
 *  LINE FOLLOWER — Sherigi roboti V6
 *  4 sensor differential joylashuv
 * ================================================
 *  Qora chiziq = 1,  Oq fon = 0
 *
 *       [L1]--------[R1]   old qator
 *    [L2]              [R2]  orqa qator
 * ================================================
 */

#include <Arduino.h>

#define ENA     25
#define IN1     26
#define IN2     27
#define ENB     14
#define IN3     12
#define IN4     13

#define S_L1    35
#define S_L2    34
#define S_R1    32
#define S_R2    33

#define BUZZER  23

#define PWM_FREQ       5000
#define PWM_RESOLUTION 8
#define PWM_CH_LEFT    2
#define PWM_CH_RIGHT   3

#define SPEED_FULL  210
#define SPEED_TURN  210
#define SPEED_BACK   90

int lastSeen_dir = 0;

bool readSensor(int pin) {
    int count = 0;
    for (int i = 0; i < 3; i++) {
        if (digitalRead(pin)) count++;
        delayMicroseconds(100);
    }
    return count >= 2;
}

void motorSetup();
void motorLeftFwd(int speed);
void motorLeftBack(int speed);
void motorRightFwd(int speed);
void motorRightBack(int speed);
void motorStop();

void setup() {
    Serial.begin(115200);
    pinMode(S_L1, INPUT);
    pinMode(S_L2, INPUT);
    pinMode(S_R1, INPUT);
    pinMode(S_R2, INPUT);
    motorSetup();

    tone(BUZZER, 1000, 200);
    delay(400);
    tone(BUZZER, 1000, 200);
    delay(400);
    tone(BUZZER, 1000, 200);
    delay(400);

    Serial.println("=== Sherigi V6 Ready ===");
}

void loop() {
    bool l1 = readSensor(S_L1);
    bool l2 = readSensor(S_L2);
    bool r1 = readSensor(S_R1);
    bool r2 = readSensor(S_R2);

    Serial.printf("L2=%d L1=%d R1=%d R2=%d  -> ", l2, l1, r1, r2);

    if (l1 && r1) {
        lastSeen_dir = 0;
        motorLeftFwd(SPEED_FULL);
        motorRightFwd(SPEED_FULL);
        Serial.println("FORWARD");

    } else if (l1 && !r1) {
        lastSeen_dir = 1;
        motorLeftFwd(SPEED_TURN);
        motorRightBack(SPEED_BACK);
        Serial.println("TURN RIGHT");

    } else if (!l1 && r1) {
        lastSeen_dir = -1;
        motorLeftBack(SPEED_BACK);
        motorRightFwd(SPEED_TURN);
        Serial.println("TURN LEFT");

    } else if (!l1 && !r1 && l2 && !r2) {
        lastSeen_dir = -1;
        motorLeftBack(SPEED_BACK);
        motorRightFwd(SPEED_TURN);
        Serial.println("HARD LEFT");

    } else if (!l1 && !r1 && !l2 && r2) {
        lastSeen_dir = 1;
        motorLeftFwd(SPEED_TURN);
        motorRightBack(SPEED_BACK);
        Serial.println("HARD RIGHT");

    } else {
        if (lastSeen_dir > 0) {
            motorLeftFwd(SPEED_TURN);
            motorRightBack(SPEED_BACK);
            Serial.println("SEARCH RIGHT");
        } else if (lastSeen_dir < 0) {
            motorLeftBack(SPEED_BACK);
            motorRightFwd(SPEED_TURN);
            Serial.println("SEARCH LEFT");
        } else {
            motorLeftFwd(SPEED_FULL);
            motorRightFwd(SPEED_FULL);
            Serial.println("SEARCH FORWARD");
        }
    }

    delay(8);
}

void motorSetup() {
    ledcSetup(PWM_CH_LEFT,  PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(PWM_CH_RIGHT, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(ENA, PWM_CH_LEFT);
    ledcAttachPin(ENB, PWM_CH_RIGHT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);
    motorStop();
}

void motorLeftFwd(int speed) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    ledcWrite(PWM_CH_LEFT, constrain(speed, 0, 255));
}

void motorLeftBack(int speed) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    ledcWrite(PWM_CH_LEFT, constrain(speed, 0, 255));
}

void motorRightFwd(int speed) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    ledcWrite(PWM_CH_RIGHT, constrain(speed, 0, 255));
}

void motorRightBack(int speed) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    ledcWrite(PWM_CH_RIGHT, constrain(speed, 0, 255));
}

void motorStop() {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    ledcWrite(PWM_CH_LEF
[14/06/2026 20:09] ¢: T,  0);
    ledcWrite(PWM_CH_RIGHT, 0);
}
[14/06/2026 20:09] ¢: /*
 * ================================================
 *  LINE FOLLOWER — Sherigi roboti V13
 *  4 sensor differential joylashuv
 *
 *  MANTIQ:
 *  - To'g'ri: l1+r1 = SPEED_FULL
 *  - Oddiy burilish: l1 yoki r1
 *  - O'tkir 180°: l1+l2 yoki r1+r2 = orqaga+sekin
 *  - Hammasi OQ (90° burchak): lastSeen_dir ga qarab
 *    SEKIN buriladi, chiziq topilguncha
 *  - Hammasi QORA (kesishma): to'g'ri yuradi
 * ================================================
 *  Qora chiziq = 1,  Oq fon = 0
 *
 *       [L1]--------[R1]   old qator
 *    [L2]              [R2]  orqa qator
 * ================================================
 */

#include <Arduino.h>

#define ENA     25
#define IN1     26
#define IN2     27
#define ENB     14
#define IN3     12
#define IN4     13

#define S_L1    35
#define S_L2    34
#define S_R1    32
#define S_R2    33

#define BUZZER  23

#define PWM_FREQ       5000
#define PWM_RESOLUTION 8
#define PWM_CH_LEFT    2
#define PWM_CH_RIGHT   3

// To'g'ri yurish
#define SPEED_FULL         210

// Oddiy burilish
#define SPEED_TURN         190
#define SPEED_BACK          80

// 90° burchakda: hammasi oq — sekin qidirish
#define SPEED_SEARCH_FAST  160
#define SPEED_SEARCH_SLOW   40

// 180° o'tkir burilish: bir orqaga, biri sekin oldinga
#define SPEED_180_FWD      150
#define SPEED_180_BACK     120

int lastSeen_dir = 0;  // 1=o'ng, -1=chap, 0=to'g'ri

bool readSensor(int pin) {
    int count = 0;
    for (int i = 0; i < 3; i++) {
        if (digitalRead(pin)) count++;
        delayMicroseconds(100);
    }
    return count >= 2;
}

void motorSetup();
void motorLeftFwd(int speed);
void motorLeftBack(int speed);
void motorRightFwd(int speed);
void motorRightBack(int speed);
void motorStop();

void setup() {
    Serial.begin(115200);
    pinMode(S_L1, INPUT);
    pinMode(S_L2, INPUT);
    pinMode(S_R1, INPUT);
    pinMode(S_R2, INPUT);
    motorSetup();

    tone(BUZZER, 1000, 200); delay(400);
    tone(BUZZER, 1000, 200); delay(400);
    tone(BUZZER, 1000, 200); delay(400);

    Serial.println("=== Sherigi V13 Ready ===");
}

void loop() {
    bool l1 = readSensor(S_L1);
    bool l2 = readSensor(S_L2);
    bool r1 = readSensor(S_R1);
    bool r2 = readSensor(S_R2);

    Serial.printf("L2=%d L1=%d R1=%d R2=%d  -> ", l2, l1, r1, r2);

    // ── 1. KESISHMA: hammasi qora ──────────────────────────
    if (l1 && r1 && l2 && r2) {
        motorLeftFwd(SPEED_FULL);
        motorRightFwd(SPEED_FULL);
        Serial.println("CROSSROAD — FORWARD");

    // ── 2. TO'G'RI: faqat old ikkalasi qora ───────────────
    } else if (l1 && r1) {
        lastSeen_dir = 0;
        motorLeftFwd(SPEED_FULL);
        motorRightFwd(SPEED_FULL);
        Serial.println("FORWARD");

    // ── 3. 180° O'NGGA: l1 + l2 (orqa ham qora) ──────────
    } else if (l1 && !r1 && l2) {
        lastSeen_dir = 1;
        motorLeftFwd(SPEED_180_FWD);
        motorRightBack(SPEED_180_BACK);
        Serial.println("180 RIGHT");

    // ── 4. ODDIY O'NGGA: faqat l1 ─────────────────────────
    } else if (l1 && !r1) {
        lastSeen_dir = 1;
        motorLeftFwd(SPEED_TURN);
        motorRightBack(SPEED_BACK);
        Serial.println("TURN RIGHT");

    // ── 5. 180° CHAPGA: r1 + r2 (orqa ham qora) ──────────
    } else if (!l1 && r1 && r2) {
        lastSeen_dir = -1;
        motorLeftBack(SPEED_180_BACK);
        motorRightFwd(SPEED_180_FWD);
        Serial.println("180 LEFT");

    // ── 6. ODDIY CHAPGA: faqat r1 ─────────────────────────
    } else if (!l1 && r1) {
        lastSeen_dir = -1;
        motorLeftBack(SPEED_BACK);
        motorRightFwd(SPEED_TURN);
        Serial.println("TURN LEFT");

    // ── 7. FAQAT L2: qattiq chapga ────────────────────────
    } else if (l2 && !r2) {
        lastSeen_dir = -1;
        motorLeftBack(SPEED_180_BACK);
        motorRightFwd(SPEED_180_FWD);
        Serial.println("HARD LEFT");

    // ── 8. FAQAT R2: qattiq o'ngga ────────────────────────
    } else if (!l2 && r2) {
        lastSeen_dir = 1;
        motorLeftFwd(SPEED_180_FWD);
        motorRightBack(SPEED_180_BACK);
        Serial.println("HARD RIGHT");
[14/06/2026 20:09] ¢: // ── 9. HAMMASI OQ — 90° burchak yoki yo'qoldi ─────────
    //    lastSeen_dir ga qarab SEKIN buriladi
    } else {
        if (lastSeen_dir > 0) {
            // O'ng tomonda edi — o'ngga sekin bur
            motorLeftFwd(SPEED_SEARCH_FAST);
            motorRightFwd(SPEED_SEARCH_SLOW);
            Serial.println("SEARCH RIGHT (90 turn)");
        } else if (lastSeen_dir < 0) {
            // Chap tomonda edi — chapga sekin bur
            motorLeftFwd(SPEED_SEARCH_SLOW);
            motorRightFwd(SPEED_SEARCH_FAST);
            Serial.println("SEARCH LEFT (90 turn)");
        } else {
            // Hech qanday yo'nalish yo'q — to'g'ri yur
            motorLeftFwd(SPEED_FULL);
            motorRightFwd(SPEED_FULL);
            Serial.println("ALL WHITE — FORWARD");
        }
    }

    delay(8);
}

// ================================================
//  MOTOR FUNKSIYALARI
// ================================================

void motorSetup() {
    ledcSetup(PWM_CH_LEFT,  PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(PWM_CH_RIGHT, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(ENA, PWM_CH_LEFT);
    ledcAttachPin(ENB, PWM_CH_RIGHT);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);
    motorStop();
}

void motorLeftFwd(int speed) {
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    ledcWrite(PWM_CH_LEFT, constrain(speed, 0, 255));
}

void motorLeftBack(int speed) {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    ledcWrite(PWM_CH_LEFT, constrain(speed, 0, 255));
}

void motorRightFwd(int speed) {
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
    ledcWrite(PWM_CH_RIGHT, constrain(speed, 0, 255));
}

void motorRightBack(int speed) {
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
    ledcWrite(PWM_CH_RIGHT, constrain(speed, 0, 255));
}

void motorStop() {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
    ledcWrite(PWM_CH_LEFT,  0);
    ledcWrite(PWM_CH_RIGHT, 0);
}