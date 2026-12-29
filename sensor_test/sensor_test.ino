/*
  WALL-E sensor test - checks the three I2C boards and prints live readings
  ESP32-C6 (Arduino-ESP32 core 3.x), no extra libraries needed

  Wiring: SDA of every board -> GPIO6, SCL of every board -> GPIO7, VCC -> 3V3 (never 5V:
  the boards pull SDA and SCL up to VCC, and the ESP32 pins only take 3.3 V), GND -> GND
    INA226   0x40   IN+ from the 5 V buck, IN- to the ESP32 5V pin, VBS to battery +
    PCA9685  0x41   A0 bridged. Leave V+ and the servos disconnected for this test
    MPU6050  0x68   AD0 to GND or empty

  Prints a report every second over USB, 115200 baud. Boards may be plugged in at any time
  while it runs. The track motors and all servo signals stay off.
  While no board answers, it also tries SDA and SCL the other way round and a slower bus.

  This replaces the driving sketch: upload wall_e_crawler_usb again afterwards.
*/
#include <HWCDC.h>
#include <Wire.h>
#include <driver/gpio.h>
#include <math.h>

const int SDA_PIN = 6, SCL_PIN = 7;
const int STBY = 15;             // track motor driver standby
const int INA = 0x40, PCA = 0x41, MPU = 0x68;
const float SHUNT_OHMS = 0.1;    // the INA226's big resistor: R100 = 0.1, R010 = 0.01, R002 = 0.002

// The board's own USB port. The core creates this only when "USB CDC On Boot" is enabled.
#if !ARDUINO_USB_CDC_ON_BOOT
HWCDC HWCDCSerial;
#endif
HWCDC &usb = HWCDCSerial;

bool sdaUp = false, sclUp = false;  // the boards were pulling these pins up at the start
int attempt = 0;                 // odd: SDA and SCL swapped, 2 and 3: slower
int sdaPin = SDA_PIN, sclPin = SCL_PIN;  // the pins used in this attempt

void startBus() {
  bool swapped = attempt % 2;
  sdaPin = swapped ? SCL_PIN : SDA_PIN;
  sclPin = swapped ? SDA_PIN : SCL_PIN;
  Wire.end();
  // Nine clock pulses free a board that got stuck in the middle of a message.
  pinMode(sdaPin, INPUT_PULLUP);
  pinMode(sclPin, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) {
    digitalWrite(sclPin, LOW);
    delayMicroseconds(50);
    digitalWrite(sclPin, HIGH);
    delayMicroseconds(50);
  }
  Wire.begin(sdaPin, sclPin, attempt < 2 ? 100000 : 10000);
}

bool answers(int address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

bool write8(int address, int reg, int value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool write16(int address, int reg, int value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value >> 8);
  Wire.write(value & 0xFF);
  return Wire.endTransmission() == 0;
}

bool readBytes(int address, int reg, uint8_t *data, int n) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission() != 0 || Wire.requestFrom(address, n) != n) return false;
  for (int i = 0; i < n; i++) data[i] = Wire.read();
  return true;
}

int16_t word16(const uint8_t *data) { return (int16_t)(data[0] << 8 | data[1]); }

bool checkIna() {
  uint8_t id[2], shunt[2], bus[2];
  if (!answers(INA)) {
    usb.printf("INA226   MISSING at 0x40\n");
    return false;
  }
  if (!readBytes(INA, 0xFE, id, 2)) {
    usb.printf("INA226   READ FAILED\n");
    return false;
  }
  if (word16(id) != 0x5449) {
    usb.printf("INA226   WRONG CHIP at 0x40%s\n",
               answers(PCA) ? "" : ": probably the PCA9685, check its A0 solder bridge");
    return false;
  }
  // Average 16 readings of 1.1 ms each, measure all the time.
  bool ok = write16(INA, 0x00, 0x4527);
  delay(80);
  if (!ok || !readBytes(INA, 0x01, shunt, 2) || !readBytes(INA, 0x02, bus, 2)) {
    usb.printf("INA226   READ FAILED\n");
    return false;
  }
  float mV = word16(shunt) * 0.0025;
  usb.printf("INA226   OK   battery %.2f V, ESP32 current %.0f mA (shunt %.3f mV)%s\n",
             word16(bus) * 0.00125, mV / SHUNT_OHMS, mV, fabsf(mV) > 81.9 ? " OVER RANGE" : "");
  return true;
}

bool checkPca() {
  uint8_t prescale;
  if (!answers(PCA)) {
    usb.printf("PCA9685  MISSING at 0x41\n");
    return false;
  }
  // Asleep with every output off, then set 50 Hz for servos and read it back.
  if (!write8(PCA, 0x00, 0x30) || !write8(PCA, 0xFD, 0x10) || !write8(PCA, 0xFE, 121) ||
      !readBytes(PCA, 0xFE, &prescale, 1) || prescale != 121) {
    usb.printf("PCA9685  WRONG CHIP or bad connection at 0x41\n");
    return false;
  }
  usb.printf("PCA9685  OK   ready for servos, all outputs off\n");
  return true;
}

bool checkMpu() {
  uint8_t id, d[14];
  if (!answers(MPU)) {
    usb.printf("MPU6050  MISSING at 0x68%s\n", answers(0x69) ? ", found at 0x69: connect AD0 to GND" : "");
    return false;
  }
  // Awake on the gyro clock, 44 Hz filter, 250 degrees/s, 2 g.
  if (!readBytes(MPU, 0x75, &id, 1) || !write8(MPU, 0x6B, 0x01) || !write8(MPU, 0x1A, 3) ||
      !write8(MPU, 0x1B, 0) || !write8(MPU, 0x1C, 0)) {
    usb.printf("MPU6050  SETUP FAILED\n");
    return false;
  }
  delay(100);  // the gyro needs a moment after waking up
  if (!readBytes(MPU, 0x3B, d, 14)) {
    usb.printf("MPU6050  READ FAILED\n");
    return false;
  }
  float a[3], g[3];
  for (int i = 0; i < 3; i++) {
    a[i] = word16(d + 2 * i) / 16384.0;
    g[i] = word16(d + 8 + 2 * i) / 131.0;
  }
  float total = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  usb.printf("MPU6050  %s   accel x %.2f y %.2f z %.2f g (total %.2f)\n",
             total > 0.1 ? "OK" : "NO DATA", a[0], a[1], a[2], total);
  usb.printf("              turning x %.1f y %.1f z %.1f deg/s, chip id 0x%02X%s\n", g[0], g[1], g[2], id,
             id == 0x68 ? "" : " (not a real MPU6050, usually a compatible one)");
  return total > 0.1;
}

void scan() {
  usb.printf("On the bus:");
  int found = 0;
  for (int a = 8; a < 0x78; a++) {
    if (!answers(a)) continue;
    usb.printf(" 0x%02X%s", a, a == 0x70 ? " (PCA9685 group address, normal)" : "");
    found++;
  }
  usb.printf("%s\n", found ? "" : " nothing");
}

// True if at least one board works.
bool report() {
  usb.printf("\n--- WALL-E sensors, %lu s, SDA on GPIO%d, SCL on GPIO%d%s ---\n", millis() / 1000, sdaPin, sclPin,
             attempt < 2 ? "" : ", slow");
  // Not digitalRead: the pins belong to Wire now.
  bool sda = gpio_get_level((gpio_num_t)sdaPin), scl = gpio_get_level((gpio_num_t)sclPin);
  if (!sda || !scl) {
    usb.printf("BUS STUCK: SDA %s, SCL %s. Look for a short to GND, or a board without 3.3 V\n",
               sda ? "ok" : "low", scl ? "ok" : "low");
    return false;
  }
  bool ina = checkIna(), pca = checkPca(), mpu = checkMpu();
  if (ina && pca && mpu) usb.printf("ALL 3 BOARDS OK\n");
  else scan();
  if (!ina && !pca && !mpu) {
    usb.printf("At the start the boards pulled GPIO%d %s and GPIO%d %s\n", SDA_PIN, sdaUp ? "up" : "NOT UP",
               SCL_PIN, sclUp ? "up" : "NOT UP");
    if (!sdaUp || !sclUp) usb.printf("Not up: check that wire, and VCC and GND of the boards\n");
    return false;
  }
  if (attempt % 2) usb.printf("SDA AND SCL ARE SWAPPED: move SDA to GPIO%d and SCL to GPIO%d\n", SDA_PIN, SCL_PIN);
  if (attempt >= 2) usb.printf("ONLY WORKS SLOWLY: check for loose or long wires\n");
  return true;
}

void setup() {
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);
  usb.begin();
  usb.setTxTimeoutMs(20);  // do not wait long for a host that is not listening
  // The boards' own resistors win against the weak pull-down only if they are powered and connected.
  pinMode(SDA_PIN, INPUT_PULLDOWN);
  pinMode(SCL_PIN, INPUT_PULLDOWN);
  delay(5);
  sdaUp = digitalRead(SDA_PIN) == HIGH;
  sclUp = digitalRead(SCL_PIN) == HIGH;
  attempt = 0;
  startBus();
}

void loop() {
  if (!report()) {
    attempt = (attempt + 1) % 4;
    startBus();
  }
  delay(1000);
}
