#pragma once
#include <vector>
// A pretend PCA9685: keeps the registers written to it.
struct FakeWire {
  int addr = 0, regs[256] = {};
  bool present = true;
  std::vector<int> buf;
  void begin(int, int) {}
  void beginTransmission(int a) { addr = a; buf.clear(); }
  void write(int v) { buf.push_back(v); }
  int endTransmission() {
    if (addr != 0x41 || !present) return 2;
    for (size_t i = 1; i < buf.size(); i++) regs[(buf[0] + i - 1) & 255] = buf[i];
    return 0;
  }
};
inline FakeWire Wire;
