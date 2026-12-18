/*
  Blink - ESP32-C6 Super Mini (Arduino-ESP32 core 3.x)

  Board in Arduino IDE: "ESP32C6 Dev Module"
  Set Tools > USB CDC On Boot > Enabled to see Serial output.

  The Super Mini has two on-board LEDs:
    - GPIO15: plain LED (used here)
    - GPIO8:  WS2812 RGB LED (set USE_RGB to 1 to blink it instead)
  Both are strapping pins, but driving them as outputs after boot is safe.
*/

#define USE_RGB 0

const int LED_PIN = 15;   // plain on-board LED
const int RGB_PIN = 8;    // on-board WS2812
const int BLINK_MS = 500;

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
}

void loop() {
#if USE_RGB
  rgbLedWrite(RGB_PIN, 0, 0, 40);   // dim blue (r, g, b)
#else
  digitalWrite(LED_PIN, HIGH);
#endif
  Serial.println("on");
  delay(BLINK_MS);

#if USE_RGB
  rgbLedWrite(RGB_PIN, 0, 0, 0);
#else
  digitalWrite(LED_PIN, LOW);
#endif
  Serial.println("off");
  delay(BLINK_MS);
}
