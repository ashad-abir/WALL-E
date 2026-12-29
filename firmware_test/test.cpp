// Runs the motor sketch on the laptop: g++ -std=c++17 -Isensor_stubs -Istubs test.cpp -o /tmp/t && /tmp/t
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

  // The MPU6050: missing at first, then plugged in while running.
  auto count = [] { return std::count(usb.out.begin(), usb.out.end(), 'I'); };
  usb.out.clear(); run(1500, "G\n"); assert(count() == 0);
  run(5, "?\n"); assert(usb.out.find("MPU6050 missing") != std::string::npos);
  auto &mpu = Wire.boards[0x68].regs;
  mpu[0x3F] = 0x40;                              // 1 g on z
  mpu[0x47] = 0xFE; mpu[0x48] = 0x0C;            // -500 around z
  run(2500); usb.out.clear(); run(100); assert(count() == 0 && mpu[0x6B] == 1 && mpu[0x1B] == 8);  // quiet until asked
  run(1, "G\n"); usb.out.clear(); run(1000);
  assert(count() >= 99 && count() <= 101);
  unsigned long t; int v[6]; unsigned sum;
  assert(sscanf(usb.out.c_str(), "I %lu %d %d %d %d %d %d %u", &t, v, v + 1, v + 2, v + 3, v + 4, v + 5, &sum) == 8);
  assert(v[2] == 16384 && v[5] == -500 && sum == ((unsigned)(t + 16384 - 500) & 255));
  run(1500); usb.out.clear(); run(100); assert(count() == 0);   // stops when no longer asked
  usb.room = 0; run(100, "G\n"); assert(count() == 0); usb.room = 256;
  // Losing it does not disturb the motors, and it comes back by itself.
  run(400, "G\nD 60 60\n"); assert(left() == 60 && count() > 0);
  Wire.failRead = 0x68; run(50, "D 60 60\n"); usb.out.clear();
  run(1500, "G\nD 60 60\n"); assert(left() == 60 && count() == 0);
  Wire.failRead = -1; run(1500, "G\nD 60 60\n"); assert(left() == 60 && count() > 0);
  mpu[0x3F] = mpu[0x6B] = 0; run(20, "G\n"); usb.out.clear();  // it lost power: all zeros
  run(500, "G\n"); assert(count() == 0);
  mpu[0x3F] = 0x40; run(1200, "G\n"); assert(count() > 0 && mpu[0x6B] == 1);
  puts("OK");
}
