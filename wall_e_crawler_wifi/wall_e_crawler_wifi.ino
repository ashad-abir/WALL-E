/*
  WALL-E crawler - simple WiFi control
  ESP32-C6 Super Mini + TB6612FNG (Arduino-ESP32 core 3.x)

  1. Connect to WiFi "WALL-E" (password "walle1234")
  2. Open http://192.168.4.1
  3. Hold a button to move, release to stop.
*/

#include <WiFi.h>
#include <WebServer.h>

const int PWMA = 1, AIN2 = 2, AIN1 = 3, STBY = 4, BIN1 = 5, BIN2 = 6, PWMB = 7;

WebServer server(80);

// left = motor A, right = motor B. Speed -255..255 (positive = forward).
// If one track runs the wrong way, see the FIX note below.
void drive(int left, int right) {
  digitalWrite(STBY, (left || right) ? HIGH : LOW);

  // Motor A direction: forward = AIN1 HIGH / AIN2 LOW, reverse = the opposite
  digitalWrite(AIN1, left >= 0);
  digitalWrite(AIN2, left < 0);
  ledcWrite(PWMA, abs(left));

  // Motor B direction: same logic.
  // FIX: if motor B spins backwards when A spins forwards, swap these two
  // lines' conditions (BIN1 uses 'right < 0', BIN2 uses 'right >= 0'),
  // or just swap motor B's two wires on BO1/BO2.
  digitalWrite(BIN1, right >= 0);
  digitalWrite(BIN2, right < 0);
  ledcWrite(PWMB, abs(right));
}

const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>WALL-E</title>
<style>
body{font-family:sans-serif;text-align:center;background:#222;color:#fff;touch-action:none;user-select:none}
button{width:100px;height:100px;margin:6px;font-size:40px;border:0;border-radius:14px;background:#e0a526}
button:active{background:#ffd75e}
input{width:80%}
</style></head><body>
<h2>WALL-E</h2>
Speed <span id="v">200</span><br>
<input id="s" type="range" min="80" max="255" value="200" oninput="v.textContent=this.value"><br><br>
<button data-d="F">&#9650;</button><br>
<button data-d="L">&#9664;</button><button data-d="B">&#9660;</button><button data-d="R">&#9654;</button>
<script>
function go(d){fetch('/go?d='+d+'&s='+document.getElementById('s').value)}
document.querySelectorAll('button').forEach(b=>{
  b.onpointerdown=e=>{e.preventDefault();go(b.dataset.d)};
  b.onpointerup=b.onpointerleave=b.onpointercancel=()=>go('S');
});
document.oncontextmenu=e=>e.preventDefault();
</script></body></html>)HTML";

void setup() {
  Serial.begin(115200);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  ledcAttach(PWMA, 20000, 8);
  ledcAttach(PWMB, 20000, 8);
  drive(0, 0);

  WiFi.softAP("WALL-E", "walle1234");
  Serial.println(WiFi.softAPIP());

  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/go", []() {
    String d = server.arg("d");
    int s = server.arg("s").toInt();
    // drive(left track, right track)
    if      (d == "F") drive(s, s);    // forward : both tracks forward
    else if (d == "B") drive(-s, -s);  // backward: both tracks reverse
    else if (d == "L") drive(-s, s);   // turn left : left reverse, right forward
    else if (d == "R") drive(s, -s);   // turn right: left forward, right reverse
    else               drive(0, 0);    // anything else = stop
    server.send(200, "text/plain", "ok");
  });
  server.begin();
}

void loop() {
  server.handleClient();
}
