#pragma once
#include <algorithm>
#include <vector>
// A pretend PCA9685: keeps the registers written to it.
struct FakeWire {
  int addr = 0, regs[256] = {};
  bool present = true;
  int failOnce = -1;  // the next write to this register gets lost
  std::vector<int> buf;
  void begin(int, int) {}
  void beginTransmission(int a) { addr = a; buf.clear(); }
  void write(int v) { buf.push_back(v); }
  // Loses its settings, as the real chip does: asleep, outputs off.
  void powerCycle() {
    std::fill(regs, regs + 256, 0);
    regs[0] = 0x11;
    for (int ch = 0; ch < 16; ch++) regs[9 + 4 * ch] = 0x10;
  }
  int requestFrom(int a, int n) { return a == 0x41 && present ? n : 0; }
  int read() { return regs[buf[0]++ & 255]; }  // from the register named in the last write on
  int endTransmission() {
    if (addr != 0x41 || !present) return 2;
    if (buf.size() > 1 && buf[0] == failOnce) { failOnce = -1; return 3; }
    for (size_t i = 1; i < buf.size(); i++) regs[(buf[0] + i - 1) & 255] = buf[i];
    return 0;
  }
};
inline FakeWire Wire;
