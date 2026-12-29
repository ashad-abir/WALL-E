#pragma once
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>
using std::min;
enum { LOW, HIGH, OUTPUT, ESP_RST_POWERON, ESP_RST_BROWNOUT, ESP_RST_PANIC, ESP_RST_USB };
inline unsigned long now_ms = 1000;
inline int pins[32];
inline unsigned long millis() { return now_ms; }
inline void pinMode(int, int) {}
inline void digitalWrite(int p, int v) { pins[p] = v; }
inline void analogWrite(int p, int v) { pins[p] = v; }
inline int constrain(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }
inline int esp_reset_reason() { return ESP_RST_POWERON; }
struct HWCDC {
  std::string in, out;
  void begin() {}
  void setTxTimeoutMs(int) {}
  int room = 256;
  int availableForWrite() { return room; }
  int available() { return in.size(); }
  int read() { char c = in[0]; in.erase(0, 1); return c; }
  template <class... A> void printf(const char *f, A... a) { char b[200]; snprintf(b, 200, f, a...); out += b; }
};
