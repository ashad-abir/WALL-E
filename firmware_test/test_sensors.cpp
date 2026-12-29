// Runs the sensor test sketch on the laptop: g++ -std=c++17 -Isensor_stubs -Istubs test_sensors.cpp -o /tmp/ts && /tmp/ts
#include <cstdint>
#include "fake_arduino.h"
enum { INPUT_PULLDOWN = 100, INPUT_PULLUP, OUTPUT_OPEN_DRAIN };
inline int lines[32];  // levels on the input pins
inline int digitalRead(int p) { return lines[p]; }
int gpio_get_level(int p) { return lines[p]; }
inline void delay(int ms) { now_ms += ms; }
inline void delayMicroseconds(int) {}

#include "../sensor_test/sensor_test.ino"
#undef NDEBUG
#include <cassert>

bool said(const char *s) { return usb.out.find(s) != std::string::npos; }
void run() { usb.out.clear(); loop(); }
void put16(Board &b, int reg, int v) { b.regs[reg] = v >> 8 & 255; b.regs[reg + 1] = v & 255; }

int main() {
  Board ina{true, {{0xFE, 0x5449}, {0x02, 9280}, {0x01, 4000}}};  // 11.6 V, 10 mV = 100 mA
  Board pca, mpu;
  mpu.regs[0x75] = 0x68;
  put16(mpu, 0x3F, 16384);   // 1 g on z
  put16(mpu, 0x47, -1310);   // -10 degrees/s around z
  pins[STBY] = HIGH;
  lines[SDA_PIN] = lines[SCL_PIN] = HIGH;
  setup();
  assert(pins[STBY] == LOW && sdaUp && sclUp);

  run(); assert(said("0x40") && said("0x41") && said("0x68") && said("nothing") && said("GPIO6 up and GPIO7 up"));
  setup();
  Wire.boards = {{0x40, ina}, {0x41, pca}, {0x68, mpu}};  // plugged in while running
  run();
  assert(said("battery 11.60 V, ESP32 current 100 mA") && said("z 1.00 g") && said("z -10.0 deg/s"));
  assert(said("ALL 3 BOARDS OK") && !said("On the bus"));
  assert(Wire.boards[0x41].regs[0xFD] == 0x10 && Wire.boards[0x41].regs[0xFE] == 121);  // outputs off
  assert(Wire.boards[0x41].regs[0x00] & 0x10);   // and asleep
  assert(Wire.boards[0x40].regs[0x00] == 0x4527);

  Wire.boards[0x40].regs[0x01] = 0xFFFF & -400;  // current flowing backwards
  run(); assert(said("current -10 mA"));
  Wire.boards[0x40].regs[0x01] = 0x7FFF;
  run(); assert(said("OVER RANGE"));

  Wire.failRead = 0x40;                          // a bad connection is not a wrong chip
  run(); assert(said("INA226   READ FAILED") && !said("WRONG CHIP"));
  Wire.beginTransmission(0x68); Wire.write(0x75);
  assert(Wire.requestFrom(0x68, 1) == 1 && Wire.requestFrom(0x55, 1) == 0 && Wire.read() == -1);
  Wire.failRead = -1;

  Wire.boards = {{0x40, pca}, {0x69, mpu}};      // A0 not bridged, AD0 high
  run(); assert(said("A0 solder bridge") && said("connect AD0") && said("On the bus: 0x40 0x69"));
  Wire.boards = {{0x40, ina}, {0x41, pca}, {0x68, mpu}};
  setup();
  Wire.boards[0x68].regs[0x75] = 0x70;           // a common substitute chip
  run(); assert(said("ALL 3 BOARDS OK") && said("0x70 (not a real"));
  Wire.boards[0x68].regs[0x3F] = 0;              // all zeros
  run(); assert(said("NO DATA") && !said("ALL 3"));

  lines[SDA_PIN] = LOW;
  run(); assert(said("BUS STUCK: SDA low, SCL ok"));
  setup(); assert(!sdaUp && sclUp);
  lines[SDA_PIN] = HIGH; setup(); sdaUp = false;
  Wire.boards.clear();
  run(); assert(said("GPIO6 NOT UP") && said("check that wire"));

  // SDA and SCL swapped: found on the second try and kept. Then also with a bus that is too slow.
  Wire.boards = {{0x40, ina}, {0x41, pca}, {0x68, mpu}};
  Wire.wiredSda = 7;
  setup();
  run(); assert(said("SDA on GPIO6") && said("nothing") && !said("SWAPPED"));
  for (int i = 0; i < 3; i++) { run(); assert(said("SDA on GPIO7") && said("ALL 3 BOARDS OK") && said("SWAPPED")); }
  Wire.maxHz = 20000;
  setup(); run(); run(); run(); assert(said("nothing"));
  run(); assert(said("ALL 3 BOARDS OK") && said("SWAPPED") && said("ONLY WORKS SLOWLY"));
  Wire.wiredSda = 6;      // rewired while running: found again
  run(); assert(!said("ALL 3"));
  for (int i = 0; i < 3 && !said("ALL 3"); i++) run();
  assert(said("ALL 3 BOARDS OK") && !said("SWAPPED"));
  puts("OK");
}
