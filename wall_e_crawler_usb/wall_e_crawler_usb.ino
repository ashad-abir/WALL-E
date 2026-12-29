/*
  WALL-E crawler - motor controller for the Raspberry Pi, over USB
  ESP32-C6 + TB6612FNG (Arduino-ESP32 core 3.x)

  Wiring
    GPIO20 -> PWMA (left speed)     GPIO14 -> BIN1
    GPIO19 -> AIN2                  GPIO9  -> BIN2
    GPIO18 -> AIN1                  GPIO8  -> PWMB (right speed)
    GPIO15 -> STBY
    GPIO6  -> SDA, GPIO7 -> SCL, 3V3 -> VCC of the MPU6050 (0x68). Driving also works without it

  Commands, one per line, 115200 baud
    D <left> <right>   set the track speeds, -255..255. Send about 10 times a second.
                       Answer: "ok <left> <right>"
    G                  send the MPU6050 readings 100 times a second for the next 2 seconds, as
                       "I <ms> <ax> <ay> <az> <gx> <gy> <gz> <sum>": raw values, 16384 = 1 g and
                       65.5 = 1 degree/s. sum is the lowest 8 bits of the seven numbers added up
    ?                  Answer: how long the board has been on, why it last restarted and whether
                       the MPU6050 works

  Safety: with no D command for 500 ms (USB unplugged, Pi crashed) the motors stop.
  To protect the motor driver, speeds are capped at MAX_SPEED, rise gradually, and a
  track rests for REST_MS before it reverses. Stopping is immediate.
*/

#include <HWCDC.h>
#include <Wire.h>
#include <esp_system.h>

const int PWMA = 20;  // left track speed (PWM)
const int AIN2 = 19;
const int AIN1 = 18;
const int STBY = 15;
const int BIN1 = 14;
const int BIN2 = 9;
const int PWMB = 8;   // right track speed (PWM)
const int SDA_PIN = 6, SCL_PIN = 7;
const int MPU = 0x68;

const unsigned long TIMEOUT_MS = 500;
// The TB6612FNG allows 1.2 A continuous, 3.2 A peak; these motors stall at about 4.5 A at 12 V.
// 100/255 keeps a stalled motor near 1.8 A. shortcut: too slow for real driving, raise it
// only with a stronger driver.
const int MAX_SPEED = 100;
const int RAMP_STEP = 4;            // per 10 ms: 0 to 100 in a quarter of a second
const unsigned long REST_MS = 300;
const unsigned long STREAM_MS = 2000;  // readings sent after each G

// The board's own USB port. The core creates this only when "USB CDC On Boot" is enabled.
#if !ARDUINO_USB_CDC_ON_BOOT
HWCDC HWCDCSerial;
#endif
HWCDC &usb = HWCDCSerial;

unsigned long lastCmd = 0;
bool moving = false;
char line[32];
size_t len = 0;

// Speeds: positive = forward = xIN1 HIGH / xIN2 LOW.
struct Track {
  int in1, in2, pwm;
  int target = 0, speed = 0;
  int lastDir = 0;               // direction it last ran in
  unsigned long stoppedAt = 0;

  Track(int in1, int in2, int pwm) : in1(in1), in2(in2), pwm(pwm) {}

  void write(int value) {
    if (value == 0 && speed != 0) {
      lastDir = speed > 0 ? 1 : -1;
      stoppedAt = millis();
    }
    speed = value;
    digitalWrite(in1, speed >= 0 ? HIGH : LOW);
    digitalWrite(in2, speed < 0 ? HIGH : LOW);
    analogWrite(pwm, abs(speed));
  }

  void step() {
    int dir = (target > 0) - (target < 0);
    if (dir == 0 || speed * dir < 0) {
      if (speed != 0) write(0);
    } else if (speed == 0 && dir == -lastDir && millis() - stoppedAt < REST_MS) {
      return;
    } else {
      int size = min(abs(speed) + RAMP_STEP, abs(target));
      if (size * dir != speed) write(size * dir);
    }
  }
};
Track leftTrack(AIN1, AIN2, PWMA), rightTrack(BIN1, BIN2, PWMB);

void step() {
  leftTrack.step();
  rightTrack.step();
  moving = leftTrack.target != 0 || rightTrack.target != 0;
  digitalWrite(STBY, moving ? HIGH : LOW);
}

void drive(int left, int right) {
  leftTrack.target = constrain(left, -MAX_SPEED, MAX_SPEED);
  rightTrack.target = constrain(right, -MAX_SPEED, MAX_SPEED);
  lastCmd = millis();
  if (left == 0 && right == 0) step();  // stop now, not at the next 10 ms step
}

const char *resetReason() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "power on";
    case ESP_RST_BROWNOUT: return "BROWNOUT: supply voltage dropped too low";
    case ESP_RST_PANIC:    return "crash";
    case ESP_RST_USB:      return "USB";
    default:               return "other";
  }
}

// The MPU6050. A missing or loose board must never hold up the motors: each message gives up
// after 5 ms, and after a failure the board is left alone for a second.
bool mpuOk = false;
unsigned long mpuTriedAt = 0, streamAt = 0;
bool streaming = false;

bool mpuWrite(int reg, int value) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool mpuRead(int16_t *v) {  // acceleration x y z, temperature, turning x y z
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission() != 0 || Wire.requestFrom(MPU, 14) != 14) return false;
  for (int i = 0; i < 7; i++) {
    int high = Wire.read();
    v[i] = (int16_t)(high << 8 | Wire.read());
  }
  return v[0] || v[1] || v[2];  // all zero: it lost power and went back to sleep
}

void mpuStep() {
  if (!mpuOk) {
    if (millis() - mpuTriedAt < 1000) return;
    mpuTriedAt = millis();
    // Awake on the gyro clock, 44 Hz filter, 500 degrees/s, 2 g.
    mpuOk = mpuWrite(0x6B, 0x01) && mpuWrite(0x1A, 3) && mpuWrite(0x1B, 0x08) && mpuWrite(0x1C, 0);
    return;  // the first reading comes 10 ms later
  }
  if (streaming && millis() - streamAt > STREAM_MS) streaming = false;
  if (!streaming) return;
  int16_t v[7];
  if (!mpuRead(v)) {
    mpuOk = false;
    mpuTriedAt = millis();
    return;
  }
  if (usb.availableForWrite() < 80) return;  // the Pi is not reading: drop this one
  unsigned long t = millis();
  unsigned sum = t + v[0] + v[1] + v[2] + v[4] + v[5] + v[6];
  usb.printf("I %lu %d %d %d %d %d %d %u\n", t, v[0], v[1], v[2], v[4], v[5], v[6], sum & 255);
}

void handleLine() {
  int left, right;
  char extra;
  if (sscanf(line, "D %d %d %c", &left, &right, &extra) == 2) {
    if (abs(left) > 255 || abs(right) > 255) return;
    drive(left, right);
    usb.printf("ok %d %d\n", leftTrack.target, rightTrack.target);
  } else if (line[0] == 'G' && line[1] == 0) {
    streaming = true;
    streamAt = millis();
  } else if (line[0] == '?') {
    usb.printf("WALL-E motors, on for %lu s, last restart: %s, MPU6050 %s\n", millis() / 1000, resetReason(),
               mpuOk ? "ok" : "missing");
  }
}

void setup() {
  for (int pin : {PWMA, AIN1, AIN2, PWMB, BIN1, BIN2, STBY}) pinMode(pin, OUTPUT);
  leftTrack.write(0);
  rightTrack.write(0);
  drive(0, 0);
  usb.begin();
  usb.setTxTimeoutMs(0);  // never wait for a host that is not listening
  Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Wire.setTimeOut(5);
}

void loop() {
  while (usb.available()) {
    char c = usb.read();
    if (c != '\n') {
      if (len < sizeof(line)) line[len] = c;
      if (len <= sizeof(line)) len++;  // too long: remembered here, dropped at the newline
      continue;
    }
    if (len < sizeof(line)) {
      line[len] = 0;
      handleLine();
    }
    len = 0;
  }
  if (moving && millis() - lastCmd > TIMEOUT_MS) drive(0, 0);

  static unsigned long lastStep = 0;
  if (millis() - lastStep >= 10) {
    lastStep = millis();
    step();
    mpuStep();
  }
}
