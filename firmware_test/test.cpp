// Runs the motor sketch on the laptop: g++ -std=c++17 -Istubs test.cpp -o /tmp/t && /tmp/t
#include "../wall_e_crawler_usb/wall_e_crawler_usb.ino"
#undef NDEBUG
#include <cassert>

int left() { return pins[STBY] ? (pins[AIN1] ? 1 : -1) * pins[PWMA] : 0; }
int right() { return pins[STBY] ? (pins[BIN1] ? 1 : -1) * pins[PWMB] : 0; }
void run(int ms, const char *cmd = nullptr) {
  for (int i = 0; i < ms; i++, now_ms++) {
    if (cmd && i % 100 == 0) usb.in += cmd;
    int l = left();
    loop();
    assert(abs(left()) <= MAX_SPEED && abs(right()) <= MAX_SPEED);
    assert(abs(left()) - abs(l) <= RAMP_STEP);  // never jumps up
    assert(left() * l >= 0);                    // never flips without stopping
  }
}
int main() {
  setup();
  assert(left() == 0 && right() == 0 && pins[STBY] == LOW);
  run(50, "D 50 0\n");  assert(left() > 0 && left() < 50 && right() == 0);
  run(400, "D 255 -255\n"); assert(left() == 100 && right() == -100);
  assert(usb.out.find("ok 100 -100") != std::string::npos);
  run(2, "D 0 0\n"); assert(left() == 0 && right() == 0);
  run(200, "D -60 0\n"); assert(left() == 0);   // still resting
  run(400, "D -60 0\n"); assert(left() == -60);
  run(200, "D 60 0\n");  assert(left() == 0);   // reversing directly also rests
  run(500, "D 60 0\n");  assert(left() == 60);
  run(600); assert(left() == 0 && pins[STBY] == LOW);  // commands lost
  run(50, "D 999 0\nD 50\nT\nDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDDD 50 50\n"); assert(left() == 0);
  puts("OK");
}
