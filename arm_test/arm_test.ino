/*
  Arm servo test: move one servo at a time, slowly, to find each joint's safe limits.
  ESP32-C6 + PCA9685 servo board (Arduino-ESP32 core 3.x). The tracks stay off.

  Wiring (servos get their own 5.5 V supply; join all grounds)
    PCA9685 VCC -> 3.3 V     SDA -> GPIO6     SCL -> GPIO7     GND -> GND
    PCA9685 address 0x41 (A0 bridged), because an INA226 normally uses 0x40

  Commands, one per line, 115200 baud
    i            list the I2C devices found
    s <ch> <us>  move the servo on channel 0-15 to a pulse of 600-2400 us
    + or -       move the last servo 10 us further
    x            signals off: the servos stop holding, so support the arm first

  A servo jumps to its first position after "x" or a restart, because it cannot
  report where it is. After that it moves at most STEP_US every 20 ms.
*/
#include <HWCDC.h>
#include <Wire.h>

const int SDA_PIN = 6, SCL_PIN = 7;
const int ADDRESS = 0x41;
const int STBY = 15;                      // track motor driver standby
const int MIN_US = 600, MAX_US = 2400;    // outer limits; each joint's own limits are narrower
const int STEP_US = 4;                    // per 20 ms: about 18 degrees a second
const int PRESCALE = 121;                 // 25 MHz / 4096 / (121 + 1) = 50 Hz
const float TICK_US = 122 / 25.0;

// The board's own USB port. The core creates this only when "USB CDC On Boot" is enabled.
#if !ARDUINO_USB_CDC_ON_BOOT
HWCDC HWCDCSerial;
#endif
HWCDC &usb = HWCDCSerial;

int pulse[16] = {};     // us sent now, 0 = signal off
int target[16] = {};
int last = -1;          // channel moved last
char line[32];
size_t len = 0;

bool writeReg(int reg, int value) {
  Wire.beginTransmission(ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

// Pulse length in us; 0 turns the signal off.
bool setPulse(int ch, int us) {
  int ticks = us ? (int)(us / TICK_US + 0.5) : 0x1000;  // 0x1000 = the chip's "always off" bit
  Wire.beginTransmission(ADDRESS);
  Wire.write(0x06 + 4 * ch);
  Wire.write(0);
  Wire.write(0);
  Wire.write(ticks & 0xFF);
  Wire.write(ticks >> 8);
  return Wire.endTransmission() == 0;
}

bool allOff() {
  bool ok = true;
  for (int ch = 0; ch < 16; ch++) {
    pulse[ch] = target[ch] = 0;
    ok = setPulse(ch, 0) && ok;
  }
  return ok;
}

// Waking the board is the last step, so a board that is awake has been set up completely.
bool startBoard() {
  bool ok = writeReg(0x00, 0x30) && writeReg(0xFE, PRESCALE);  // set the frequency while asleep
  ok = allOff() && ok;                  // also after a failure: servos may still be held
  ok = ok && writeReg(0x00, 0x20);      // wake up, write several registers in one go
  delay(1);
  return ok;
}

// The board loses its settings when it loses power. Then set it up again, which turns every
// signal off. False if it does not answer; it may only have missed one message, so nothing changes.
bool boardReady() {
  Wire.beginTransmission(ADDRESS);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0 || Wire.requestFrom(ADDRESS, 1) != 1) return false;
  if ((Wire.read() & 0x7F) == 0x20) return true;  // the top bit only says that outputs were paused
  usb.printf("servo board restarted: all signals off\n");
  return startBoard();
}

void scan() {
  int found = 0;
  for (int a = 8; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      usb.printf("found 0x%02X%s\n", a, a == ADDRESS ? " (servo board)" : "");
      found++;
    }
  }
  usb.printf("%d devices\n", found);
}

void move(int ch, int us) {
  if (ch < 0 || ch > 15 || us < MIN_US || us > MAX_US) {
    usb.printf("refused: channel 0-15, pulse %d-%d\n", MIN_US, MAX_US);
    return;
  }
  bool ok = boardReady();
  if (ok && pulse[ch] == 0) {
    ok = setPulse(ch, us);
    if (ok) pulse[ch] = us;
  }
  if (!ok) {
    usb.printf("servo board does not answer at 0x%02X\n", ADDRESS);
    return;
  }
  target[ch] = us;
  last = ch;
  usb.printf("channel %d -> %d us\n", ch, us);
}

void handleLine() {
  int ch, us;
  char extra;
  if (sscanf(line, "s %d %d %c", &ch, &us, &extra) == 2) {
    move(ch, us);
  } else if ((line[0] == '+' || line[0] == '-') && line[1] == 0 && last >= 0 && target[last]) {
    move(last, target[last] + (line[0] == '+' ? 10 : -10));
  } else if (line[0] == 'x' && line[1] == 0) {
    usb.printf("%s\n", allOff() ? "signals off" : "servo board does not answer: use the arm's power switch");
  } else if (line[0] == 'i' && line[1] == 0) {
    scan();
  } else {
    usb.printf("commands: i, s <channel> <us>, +, -, x\n");
  }
}

void setup() {
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);
  usb.begin();
  usb.setTxTimeoutMs(0);  // never wait for a host that is not listening
  Wire.begin(SDA_PIN, SCL_PIN);
  startBoard();
}

void loop() {
  while (usb.available()) {
    char c = usb.read();
    if (c != '\n' && c != '\r') {
      if (len < sizeof(line)) line[len] = c;
      if (len <= sizeof(line)) len++;  // too long: remembered here, dropped at the end of the line
      continue;
    }
    if (len > 0 && len < sizeof(line)) {
      line[len] = 0;
      handleLine();
    }
    len = 0;
  }

  static unsigned long lastStep = 0;
  if (millis() - lastStep >= 20) {
    lastStep = millis();
    for (int ch = 0; ch < 16; ch++) {
      if (pulse[ch] == target[ch]) continue;
      if (!boardReady() || pulse[ch] == target[ch]) break;  // no answer, or it restarted
      int next = pulse[ch] + constrain(target[ch] - pulse[ch], -STEP_US, STEP_US);
      if (setPulse(ch, next)) pulse[ch] = next;
    }
  }
}
