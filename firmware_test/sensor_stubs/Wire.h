#pragma once
#include <cstdlib>
#include <map>
#include <vector>
// Pretend boards. The INA226 has 16-bit registers, the others count up through 8-bit ones.
struct Board { bool wide = false; std::map<int, int> regs; };
struct FakeWire {
  std::map<int, Board> boards;
  int addr = 0;
  int failRead = -1;  // this address accepts writes but answers no reads
  std::vector<int> buf, reply;
  int sda = 6, hz = 0, wiredSda = 6, maxHz = 100000;  // wiredSda: the pin the boards' SDA is really on
  void begin(int pin, int, int speed) { sda = pin; hz = speed; }
  void end() { hz = 0; }
  void setTimeOut(int) {}
  bool reaches(int a) { return hz > 0 && hz <= maxHz && sda == wiredSda && boards.count(a); }
  void beginTransmission(int a) { addr = a; buf.clear(); }
  void write(int v) { if (v < 0 || v > 255) abort(); buf.push_back(v); }
  int endTransmission() {
    if (!reaches(addr)) return 2;
    Board &b = boards[addr];
    if (b.wide && buf.size() == 3) b.regs[buf[0]] = buf[1] << 8 | buf[2];
    if (!b.wide) for (size_t i = 1; i < buf.size(); i++) b.regs[buf[0] + i - 1] = buf[i];
    return 0;
  }
  int requestFrom(int a, int n) {
    reply.clear();
    if (!reaches(a) || a == failRead) return 0;
    Board &b = boards[a];
    if (b.wide && n != 2) abort();  // this pretend chip only does whole registers
    if (b.wide) reply = {b.regs[buf[0]] >> 8 & 255, b.regs[buf[0]] & 255};
    else for (int i = 0; i < n; i++) reply.push_back(b.regs[buf[0] + i] & 255);
    return n;
  }
  int read() { if (reply.empty()) return -1; int v = reply[0]; reply.erase(reply.begin()); return v; }
};
inline FakeWire Wire;
