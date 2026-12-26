/*
  LED test: the Raspberry Pi switches the built-in RGB LED over USB.
  ESP32-C6, Arduino-ESP32 core 3.x

  Receives "1" (on) or "0" (off); anything else changes nothing.
  Answers "LED 1" or "LED 0", the state after the command.
*/
#include <HWCDC.h>

// The board's own USB port. The core creates this only when "USB CDC On Boot" is enabled.
#if !ARDUINO_USB_CDC_ON_BOOT
HWCDC HWCDCSerial;
#endif

const int STBY = 15;  // motor driver standby: the LED pin (GPIO8) is also the right track's PWM
bool on = false;

void setup() {
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);  // motors stay off
  rgbLedWrite(RGB_BUILTIN, 0, 0, 0);
  HWCDCSerial.begin();
  HWCDCSerial.setTxTimeoutMs(0);  // never wait for a host that is not listening
}

void loop() {
  while (HWCDCSerial.available()) {
    char c = HWCDCSerial.read();
    if (c == '\n') {
      HWCDCSerial.printf("LED %d\n", on);
    } else if (c == '0' || c == '1') {
      on = (c == '1');
      int level = on ? 60 : 0;
      rgbLedWrite(RGB_BUILTIN, level, level, level);
    }
  }
}
