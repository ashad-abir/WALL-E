// Runs the arm test sketch on the laptop: g++ -std=c++17 -Istubs test_arm.cpp -o /tmp/ta && /tmp/ta
#include "fake_arduino.h"
inline void delay(int ms) { now_ms += ms; }
#include "../arm_test/arm_test.ino"
#undef NDEBUG
#include <cassert>
#include <cmath>

int ticks(int ch) { return Wire.regs[8 + 4 * ch] | Wire.regs[9 + 4 * ch] << 8; }
bool isOff(int ch) { return ticks(ch) & 0x1000; }
bool at(int ch, int us) { return !isOff(ch) && std::abs(ticks(ch) * TICK_US - us) < 4; }
void run(int ms, const char *cmd = "") {
  usb.in += cmd;
  usb.out.clear();
  for (int i = 0; i < ms; i++, now_ms++) {
    int before = ticks(3);
    loop();
    if (i > 0 && !(before & 0x1000) && !isOff(3)) assert(abs(ticks(3) - before) <= 2);  // always slow
  }
}
bool said(const char *s) { return usb.out.find(s) != std::string::npos; }

int main() {
  setup();
  assert(pins[STBY] == LOW && Wire.regs[0xFE] == 121 && Wire.regs[0] == 0x20);
  for (int ch = 0; ch < 16; ch++) assert(isOff(ch));
  run(30, "i\n");            assert(said("0x41 (servo board)") && said("1 devices"));
  run(30, "s 3 1500\r\n");   assert(at(3, 1500) && isOff(2) && isOff(4));
  run(30, "+\n");            run(100); assert(at(3, 1510));
  run(200, "s 3 2000\n");    assert(!at(3, 2000));  // still on its way
  run(3000);                 assert(at(3, 2000));
  run(50, "s 3 2500\n");     assert(said("refused") && at(3, 2000));
  run(50, "s 16 1500\n");    assert(said("refused"));
  run(50, "s 3 1500 9\n");   assert(said("commands") && at(3, 2000));
  run(50, "sssssssssssssssssssssssssssssssssssssssss 3 1500\n"); assert(at(3, 2000));
  run(100, "s 5 1500\n");    assert(at(5, 1500) && at(3, 2000));  // a second servo leaves the first alone
  run(30, "x\n");            assert(isOff(3) && isOff(5) && said("signals off"));
  run(30, "+\n");            assert(isOff(3));  // no jump after the signals went off
  // The servo board loses power while the ESP32 keeps running.
  run(30, "s 3 1500\n");     run(30, "s 5 1500\n"); assert(at(3, 1500) && at(5, 1500));
  Wire.powerCycle();
  run(30, "s 3 1600\n");     assert(Wire.regs[0] == 0x20 && Wire.regs[0xFE] == 121 && at(3, 1600) && isOff(5));
  run(100, "s 3 2000\n");    Wire.powerCycle();
  run(100);                  assert(said("restarted") && isOff(3) && pulse[3] == 0);  // also in mid-move
  // A short I2C dropout must not drop the arm: hold, then carry on.
  run(30, "s 3 1500\n");     run(100, "s 3 2000\n");
  Wire.present = false;      run(100); run(30, "s 3 1900\n");
  assert(said("does not answer") && pulse[3] > 1500 && !isOff(3));
  Wire.present = true;       run(3000); assert(at(3, 2000));
  // A setup that fails halfway is refused, then done again in full.
  Wire.powerCycle();         Wire.failOnce = 0xFE;
  run(30, "s 3 1500\n");     assert(said("does not answer") && isOff(3));
  run(30, "s 3 1500\n");     assert(Wire.regs[0xFE] == 121 && at(3, 1500));
  // The ESP32 restarts while a servo is held, and its first message gets lost.
  Wire.failOnce = 0;         setup(); assert(isOff(3));
  run(30, "s 3 1500\n");     assert(at(3, 1500));
  run(30, "x\n");
  Wire.present = false;
  run(30, "s 3 1500\n");     assert(said("does not answer") && pulse[3] == 0);
  puts("OK");
}
