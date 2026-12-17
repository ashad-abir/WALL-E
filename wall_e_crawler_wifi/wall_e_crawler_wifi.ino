/*
  WALL-E crawler - WiFi access point + web control
  Board : ESP32-C6 Super Mini (Arduino-ESP32 core 3.x)
  Driver: TB6612FNG

  Wiring (unchanged)
    GPIO1 -> PWMA     GPIO5 -> BIN1
    GPIO2 -> AIN2     GPIO6 -> BIN2
    GPIO3 -> AIN1     GPIO7 -> PWMB
    GPIO4 -> STBY  (10k pull-down to GND recommended)

  Usage
    1. Connect a phone/laptop to WiFi  "WALL-E"  (password "walle1234")
    2. Open http://192.168.4.1
    3. Move the speed slider, hold a direction button to drive.
       Releasing a button (or losing the connection) stops the crawler.

  Arduino IDE settings: board "ESP32C6 Dev Module",
  "USB CDC On Boot: Enabled" if you want Serial output.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

// ---- Pins ----
const int PIN_PWMA = 1;
const int PIN_AIN2 = 2;
const int PIN_AIN1 = 3;
const int PIN_STBY = 4;
const int PIN_BIN1 = 5;
const int PIN_BIN2 = 6;
const int PIN_PWMB = 7;

// ---- WiFi AP ----
const char *AP_SSID = "WALL-E";
const char *AP_PASS = "walle1234";  // min 8 characters

// ---- Motor config ----
const bool INVERT_A = false;      // flip if left track runs backwards
const bool INVERT_B = false;      // flip if right track runs backwards
const uint32_t PWM_FREQ = 20000;
const uint8_t PWM_BITS = 8;       // duty 0..255
const int MIN_DUTY = 60;          // below this tracks usually just hum
const uint32_t FAILSAFE_MS = 600; // stop if no command for this long
const uint32_t RAMP_MS = 4;       // ramp tick period
const int RAMP_STEP = 3;          // duty change per tick (0->180 in ~240 ms)

WebServer server(80);

int targetL = 0, targetR = 0;     // -255..255
int curL = 0, curR = 0;
uint32_t lastCmd = 0;
uint32_t lastRamp = 0;

// ---- Motor driver ----
void setMotor(char motor, int speed) {
  speed = constrain(speed, -255, 255);
  bool fwd = speed >= 0;
  if (motor == 'A' && INVERT_A) fwd = !fwd;
  if (motor == 'B' && INVERT_B) fwd = !fwd;
  int duty = abs(speed);
  if (duty > 0 && duty < MIN_DUTY) duty = MIN_DUTY;

  if (motor == 'A') {
    digitalWrite(PIN_AIN1, fwd ? HIGH : LOW);
    digitalWrite(PIN_AIN2, fwd ? LOW : HIGH);
    ledcWrite(PIN_PWMA, duty);
  } else {
    digitalWrite(PIN_BIN1, fwd ? HIGH : LOW);
    digitalWrite(PIN_BIN2, fwd ? LOW : HIGH);
    ledcWrite(PIN_PWMB, duty);
  }
}

void motorsIdle() {
  digitalWrite(PIN_AIN1, LOW);
  digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW);
  digitalWrite(PIN_BIN2, LOW);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
}

int stepToward(int cur, int tgt) {
  if (cur < tgt) return min(cur + RAMP_STEP, tgt);
  if (cur > tgt) return max(cur - RAMP_STEP, tgt);
  return cur;
}

// Slew current speed toward target (called from loop)
void updateMotors() {
  uint32_t now = millis();
  if (now - lastRamp < RAMP_MS) return;
  lastRamp = now;

  curL = stepToward(curL, targetL);
  curR = stepToward(curR, targetR);

  if (curL == 0 && curR == 0 && targetL == 0 && targetR == 0) {
    motorsIdle();
    digitalWrite(PIN_STBY, LOW);
  } else {
    digitalWrite(PIN_STBY, HIGH);
    setMotor('A', curL);
    setMotor('B', curR);
  }
}

// ---- Web UI ----
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="en"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>WALL-E</title>
<style>
  *{box-sizing:border-box;-webkit-tap-highlight-color:transparent;user-select:none;-webkit-user-select:none}
  body{margin:0;font-family:system-ui,sans-serif;background:#1b1b1f;color:#f2e6c9;
       display:flex;flex-direction:column;align-items:center;padding:16px;touch-action:none}
  h1{margin:4px 0 12px;font-size:1.4rem;letter-spacing:.15em}
  .pad{display:grid;grid-template-columns:repeat(3,92px);grid-template-rows:repeat(3,92px);gap:10px;margin:14px 0}
  button{border:0;border-radius:16px;background:#e0a526;color:#1b1b1f;font-size:2rem;font-weight:700}
  button:active,button.on{background:#ffd75e;transform:scale(.96)}
  button.stop{background:#c4402f;color:#fff;font-size:1rem}
  .sl{width:100%;max-width:340px;margin:8px 0}
  input[type=range]{width:100%;height:36px;accent-color:#e0a526}
  #st{font-size:.85rem;opacity:.7;height:1.2em}
</style></head><body>
<h1>WALL-E</h1>
<div class="sl">Speed: <b id="sv">180</b>
  <input id="spd" type="range" min="0" max="255" value="180"></div>
<div class="pad">
  <button data-d="FL">&#8598;</button><button data-d="F">&#9650;</button><button data-d="FR">&#8599;</button>
  <button data-d="L">&#9664;</button><button class="stop" data-d="S">STOP</button><button data-d="R">&#9654;</button>
  <button data-d="BL">&#8601;</button><button data-d="B">&#9660;</button><button data-d="BR">&#8600;</button>
</div>
<div id="st">ready</div>
<script>
let dir='S',timer=null,pressed=null;
const spd=document.getElementById('spd'),sv=document.getElementById('sv'),st=document.getElementById('st');
spd.oninput=()=>{sv.textContent=spd.value;};
function send(){
  fetch('/drive?d='+dir+'&s='+spd.value,{cache:'no-store'})
    .then(()=>{st.textContent=dir==='S'?'stopped':'driving '+dir+' @ '+spd.value})
    .catch(()=>{st.textContent='connection lost'});
}
function start(d,el){
  dir=d; if(pressed)pressed.classList.remove('on');
  pressed=el; el.classList.add('on'); send();
  clearInterval(timer);
  if(d!=='S') timer=setInterval(send,200);   // keep-alive for the failsafe
}
function stop(){
  clearInterval(timer);timer=null;
  if(pressed){pressed.classList.remove('on');pressed=null;}
  dir='S';send();
}
document.querySelectorAll('button').forEach(b=>{
  const d=b.dataset.d;
  if(d==='S'){b.addEventListener('pointerdown',e=>{e.preventDefault();stop();});return;}
  b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);start(d,b);});
  b.addEventListener('pointerup',stop);
  b.addEventListener('pointercancel',stop);
});
window.addEventListener('blur',stop);
document.addEventListener('contextmenu',e=>e.preventDefault());
</script></body></html>)HTML";

void handleRoot() {
  server.send_P(200, "text/html", PAGE);
}

void handleDrive() {
  String d = server.arg("d");
  int s = constrain(server.arg("s").toInt(), 0, 255);
  int turn = s / 2;  // inner track speed for curves

  int l = 0, r = 0;
  if      (d == "F")  { l =  s;    r =  s;    }
  else if (d == "B")  { l = -s;    r = -s;    }
  else if (d == "L")  { l = -s;    r =  s;    }  // spin left
  else if (d == "R")  { l =  s;    r = -s;    }  // spin right
  else if (d == "FL") { l =  turn; r =  s;    }
  else if (d == "FR") { l =  s;    r =  turn; }
  else if (d == "BL") { l = -turn; r = -s;    }
  else if (d == "BR") { l = -s;    r = -turn; }
  // anything else (incl. "S") -> stop

  targetL = l;
  targetR = r;
  lastCmd = millis();
  server.send(200, "text/plain", "ok");
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);
  ledcAttach(PIN_PWMA, PWM_FREQ, PWM_BITS);
  ledcAttach(PIN_PWMB, PWM_FREQ, PWM_BITS);
  motorsIdle();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("\nWALL-E AP \"%s\"  ->  http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  server.on("/", handleRoot);
  server.on("/drive", handleDrive);
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();
}

void loop() {
  server.handleClient();

  // Failsafe: no command recently -> ramp to stop
  if ((targetL != 0 || targetR != 0) && millis() - lastCmd > FAILSAFE_MS) {
    targetL = targetR = 0;
  }
  updateMotors();
}
