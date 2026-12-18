/*
  WALL-E crawler test - Arduino Uno R3 + TB6612FNG

  Runs each track on its own, then all four moves, and prints
  each step to the Serial Monitor (9600 baud).
*/

const int PWMA = 5;   // left track speed (PWM pin)
const int AIN1 = 7;
const int AIN2 = 8;
const int PWMB = 6;   // right track speed (PWM pin)
const int BIN1 = 9;
const int BIN2 = 10;
const int STBY = 4;

const int SPEED = 200;  // 0..255

// speed: -255..255 (positive = forward)
void motorA(int speed) {
  digitalWrite(AIN1, speed > 0);
  digitalWrite(AIN2, speed < 0);
  analogWrite(PWMA, abs(speed));
}

void motorB(int speed) {
  digitalWrite(BIN1, speed > 0);
  digitalWrite(BIN2, speed < 0);
  analogWrite(PWMB, abs(speed));
}

void move(const char *name, int left, int right) {
  Serial.println(name);
  motorA(left);
  motorB(right);
  delay(2000);
  motorA(0);
  motorB(0);
  delay(1000);
}

void setup() {
  Serial.begin(9600);
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);  // enable driver
  delay(2000);
}

void loop() {
  move("Left track forward",   SPEED, 0);
  move("Left track backward", -SPEED, 0);
  move("Right track forward",  0, SPEED);
  move("Right track backward", 0, -SPEED);

  move("Forward",   SPEED,  SPEED);
  move("Backward", -SPEED, -SPEED);
  move("Turn left",  -SPEED, SPEED);
  move("Turn right",  SPEED, -SPEED);

  Serial.println("--- repeat ---");
  delay(3000);
}
