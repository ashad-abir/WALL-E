/*
  WALL-E crawler - WiFi web control
  ESP32-C6 + TB6612FNG (Arduino-ESP32 core 3.x)

  Wiring
    GPIO20 -> PWMA (left speed)     GPIO14 -> BIN1
    GPIO19 -> AIN2                  GPIO9  -> BIN2
    GPIO18 -> AIN1                  GPIO8  -> PWMB (right speed)
    GPIO15 -> STBY

  Use
    1. Connect to WiFi "WALL-E" (password from secrets.h)
    2. Open http://192.168.4.1
    3. Hold an arrow to move, release to stop. STOP stops at once.

  Safety: while an arrow is held the page re-sends the command every
  150 ms. If nothing arrives for 500 ms (WiFi dropped, phone locked,
  browser closed) the crawler stops by itself.
*/

#include <WiFi.h>
#include <WebServer.h>
#include "secrets.h"  // copy secrets.example.h to secrets.h and set AP_PASS

const int PWMA = 20;  // left track speed (PWM)
const int AIN2 = 19;
const int AIN1 = 18;
const int STBY = 15;
const int BIN1 = 14;
const int BIN2 = 9;
const int PWMB = 8;   // right track speed (PWM)

const char *AP_SSID = "WALL-E";

const int DEFAULT_SPEED = 200;      // 0..255
const unsigned long TIMEOUT_MS = 500;

WebServer server(80);
unsigned long lastCmd = 0;
bool moving = false;

// left = motor A, right = motor B. Speed -255..255 (positive = forward).
// Same direction logic as the working test sketch:
// forward = xIN1 HIGH / xIN2 LOW.
void drive(int left, int right) {
  moving = (left != 0 || right != 0);
  digitalWrite(STBY, moving ? HIGH : LOW);

  digitalWrite(AIN1, left >= 0 ? HIGH : LOW);
  digitalWrite(AIN2, left < 0 ? HIGH : LOW);
  analogWrite(PWMA, abs(left));

  digitalWrite(BIN1, right >= 0 ? HIGH : LOW);
  digitalWrite(BIN2, right < 0 ? HIGH : LOW);
  analogWrite(PWMB, abs(right));
}

void stopMotors() {
  drive(0, 0);
}

const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>WALL-E</title>
<style>
body{font-family:sans-serif;text-align:center;background:#222;color:#fff;margin:0;padding:12px;
     touch-action:none;user-select:none;-webkit-user-select:none;-webkit-touch-callout:none}
.pad{display:grid;grid-template-columns:repeat(3,96px);grid-template-rows:repeat(3,96px);
     gap:10px;justify-content:center;margin:18px auto}
button{font-size:40px;border:0;border-radius:16px;background:#e0a526;color:#222}
button.on{background:#ffd75e}
#S{background:#d33;color:#fff;font-size:22px;font-weight:bold}
#S.on{background:#f66}
input{width:80%}
</style></head><body>
<h2>WALL-E</h2>
Speed <span id="v">200</span><br>
<input id="s" type="range" min="80" max="255" value="200" oninput="v.textContent=this.value">
<div class="pad">
  <span></span><button data-d="F">&#9650;</button><span></span>
  <button data-d="L">&#9664;</button><button id="S">STOP</button><button data-d="R">&#9654;</button>
  <span></span><button data-d="B">&#9660;</button><span></span>
</div>
<script>
let cur=null,timer=null;
function send(d){fetch('/go?d='+d+'&s='+document.getElementById('s').value).catch(()=>{})}
function start(b){
  if(cur)cur.classList.remove('on');
  cur=b;b.classList.add('on');
  send(b.dataset.d);
  clearInterval(timer);
  timer=setInterval(()=>send(b.dataset.d),150);   // keep-alive while held
}
function stop(){
  clearInterval(timer);timer=null;
  if(cur){cur.classList.remove('on');cur=null}
  send('S');
}
document.querySelectorAll('button[data-d]').forEach(b=>{
  b.onpointerdown=e=>{e.preventDefault();start(b)};
  b.onpointerup=b.onpointerleave=b.onpointercancel=()=>{if(cur===b)stop()};
});
const S=document.getElementById('S');
S.onpointerdown=e=>{e.preventDefault();S.classList.add('on');stop()};
S.onpointerup=S.onpointerleave=()=>S.classList.remove('on');
document.oncontextmenu=e=>e.preventDefault();
document.addEventListener('visibilitychange',()=>{if(document.hidden)stop()});
</script></body></html>)HTML";

void handleGo() {
  String d = server.arg("d");
  int s = server.hasArg("s") ? constrain(server.arg("s").toInt(), 0, 255) : DEFAULT_SPEED;

  // drive(left track, right track)
  if      (d == "F") drive(s, s);    // forward : both tracks forward
  else if (d == "B") drive(-s, -s);  // backward: both tracks reverse
  else if (d == "L") drive(-s, s);   // left : spin in place
  else if (d == "R") drive(s, -s);   // right: spin in place
  else               stopMotors();   // "S" or anything else = stop

  lastCmd = millis();
  server.send(200, "text/plain", "ok");
}

void setup() {
  Serial.begin(115200);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  stopMotors();

  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);  // lower latency for button presses
  Serial.print("AP \"");
  Serial.print(AP_SSID);
  Serial.print("\" up, open http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/go", handleGo);
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();
}

void loop() {
  server.handleClient();

  // Dead-man stop: no keep-alive from the page -> stop.
  if (moving && millis() - lastCmd > TIMEOUT_MS) {
    stopMotors();
    Serial.println("Timeout - stopped");
  }
}
