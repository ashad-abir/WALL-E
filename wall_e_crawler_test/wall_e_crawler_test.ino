/*
  WALL-E crawler motor test
  Board : ESP32-C6 (Arduino-ESP32 core 3.x)
  Driver: TB6612FNG

  Wiring
    GPIO1 -> PWMA     GPIO5 -> BIN1
    GPIO2 -> AIN2     GPIO6 -> BIN2
    GPIO3 -> AIN1     GPIO7 -> PWMB
    GPIO4 -> STBY

  Motor A = left track, Motor B = right track.
  If a track spins the wrong way, flip INVERT_A / INVERT_B below.

  On boot it runs an automatic test sequence once.
  Serial monitor (115200) commands afterwards:
    w forward   s backward   a turn left   d turn right
    q curve left   e curve right
    x stop      + / -  speed up / down
    t run auto test again
*/

#include <Arduino.h>

// ---- Pins ----
const int PIN_PWMA = 1;
const int PIN_AIN2 = 2;
const int PIN_AIN1 = 3;
const int PIN_STBY = 4;
const int PIN_BIN1 = 5;
const int PIN_BIN2 = 6;
const int PIN_PWMB = 7;

// ---- Config ----
const bool INVERT_A = false;      // flip if left track runs backwards
const bool INVERT_B = false;      // flip if right track runs backwards
const uint32_t PWM_FREQ = 20000;  // 20 kHz, inaudible
const uint8_t PWM_BITS = 8;       // duty 0..255
const int MIN_DUTY = 60;          // below this, tracks usually just hum

int speedLevel = 180;             // default speed 0..255

// ---- Low level ----
// speed: -255..255 (sign = direction)
void setMotor(char motor, int speed) {
  speed = constrain(speed, -255, 255);
  bool fwd = speed >= 0;
  if (motor == 'A' && INVERT_A) fwd = !fwd;
  if (motor == 'B' && INVERT_B) fwd = !fwd;
  int duty = abs(speed);

  if (motor == 'A') {
    digitalWrite(PIN_AIN1, fwd ? HIGH : LOW);
    digitalWrite(PIN_AIN2, fwd ? LOW : HIGH);
    ledcWrite(PIN_PWMA, duty);
  } else {
    digitalWrite(PIN_BIN1, fwd ? HIGH : LOW);
    digitalWrite(PIN_BIN2, fwd ? LOW : HIGH);
    ledcWrite(PIN_PWMB, duty);
  }
}

void drive(int left, int right) {
  digitalWrite(PIN_STBY, HIGH);
  setMotor('A', left);
  setMotor('B', right);
}

void stopMotors() {
  // IN1 = IN2 = LOW -> motors coast (stop)
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
}

void standby() {
  stopMotors();
  digitalWrite(PIN_STBY, LOW);
}

// Smoothly ramp both tracks to a target
void rampTo(int left, int right, int stepMs = 8) {
  static int curL = 0, curR = 0;
  digitalWrite(PIN_STBY, HIGH);
  while (curL != left || curR != right) {
    if (curL < left) curL++; else if (curL > left) curL--;
    if (curR < right) curR++; else if (curR > right) curR--;
    setMotor('A', curL);
    setMotor('B', curR);
    delay(stepMs);
  }
}

void step(const char *name, int left, int right, uint32_t holdMs) {
  Serial.printf("%-14s L=%4d R=%4d\n", name, left, right);
  rampTo(left, right);
  delay(holdMs);
  rampTo(0, 0);
  stopMotors();
  delay(600);
}

// ---- Test sequence ----
void runAutoTest() {
  int s = max(speedLevel, MIN_DUTY);
  Serial.println("\n--- Auto test start ---");
  step("Left track fwd", s, 0, 1500);
  step("Left track rev", -s, 0, 1500);
  step("Right track fwd", 0, s, 1500);
  step("Right track rev", 0, -s, 1500);
  step("Forward", s, s, 2000);
  step("Backward", -s, -s, 2000);
  step("Spin left", -s, s, 1500);
  step("Spin right", s, -s, 1500);
  step("Curve left", s / 2, s, 2000);
  step("Curve right", s, s / 2, 2000);
  standby();
  Serial.println("--- Auto test done (STBY low) ---\n");
}

void printHelp() {
  Serial.println("Commands: w s a d q e x  + -  t(auto test)");
  Serial.printf("Speed: %d\n", speedLevel);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("WALL-E crawler TB6612FNG test");

  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);

  // Arduino-ESP32 core 3.x API (pin-based LEDC)
  ledcAttach(PIN_PWMA, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_PWMB, PWM_FREQ, PWM_BITS);
  stopMotors();

  delay(1000);  // time to set the crawler down
  runAutoTest();
  printHelp();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  int s = max(speedLevel, MIN_DUTY);

  switch (c) {
    case 'w': drive(s, s); Serial.println("forward"); break;
    case 's': drive(-s, -s); Serial.println("backward"); break;
    case 'a': drive(-s, s); Serial.println("spin left"); break;
    case 'd': drive(s, -s); Serial.println("spin right"); break;
    case 'q': drive(s / 2, s); Serial.println("curve left"); break;
    case 'e': drive(s, s / 2); Serial.println("curve right"); break;
    case 'x': standby(); Serial.println("stop"); break;
    case '+': speedLevel = min(255, speedLevel + 15); Serial.printf("speed %d\n", speedLevel); break;
    case '-': speedLevel = max(0, speedLevel - 15); Serial.printf("speed %d\n", speedLevel); break;
    case 't': runAutoTest(); break;
    default: break;
  }
}
