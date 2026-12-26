#!/usr/bin/env python3
"""Web page with one switch for the ESP32's built-in LED: http://<pi-ip>:8080"""
import glob
import json
import os
import termios
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import serial

PAGE = b"""<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>WALL-E LED</title>
<style>
body{margin:0;min-height:100dvh;display:grid;place-content:center;justify-items:center;gap:24px;
     background:#16181b;color:#eee;font:20px system-ui,sans-serif}
button{width:160px;height:80px;border:0;border-radius:40px;background:#4a515a;padding:8px;cursor:pointer}
button::before{content:"";display:block;width:64px;height:64px;border-radius:50%;background:#fff;transition:margin .15s}
button[aria-checked=true]{background:#2fae60}button[aria-checked=true]::before{margin-left:80px}
button:disabled{opacity:.35;cursor:default}button:focus-visible{outline:4px solid #7cc4ff}
</style>
<h1>ESP32 LED</h1><button id="b" role="switch" aria-checked="false" aria-label="ESP32 LED" disabled></button>
<div id="s" role="status">Connecting...</div>
<script>
const b=document.getElementById('b'),s=document.getElementById('s');
async function call(on){
  let t='Not connected to the Pi',ok=false;
  try{const r=await fetch('/led',on===undefined?{}:{method:'POST',body:on?'1':'0'}),j=await r.json();
    ok=r.ok;t=ok?(j.on?'LED is on':'LED is off'):j.error;if(ok)b.setAttribute('aria-checked',j.on)}catch(e){}
  b.disabled=!ok;if(s.textContent!==t)s.textContent=t}
b.onclick=()=>call(b.getAttribute('aria-checked')!=='true');
(async function poll(){await call();setTimeout(poll,1000)})();
</script></html>"""

lock = threading.Lock()
link = None


def led(command=""):
    """Send "1", "0" or "" (just ask); return the state the ESP32 reports."""
    global link
    with lock:
        try:
            if link is None:
                ports = sorted(glob.glob(os.environ.get("LED_PORT", "/dev/ttyACM*")))
                if not ports:
                    raise OSError("not plugged in or has no power")
                link = serial.Serial(ports[0], 115200, timeout=0.5, write_timeout=0.5, exclusive=True)
                time.sleep(1.5)  # opening the port restarts the ESP32
            link.reset_input_buffer()
            link.write(command.encode() + b"\n")
            answer = link.readline().strip()
            if answer not in (b"LED 0", b"LED 1"):
                raise OSError("connected, but not running the LED sketch")
            return answer == b"LED 1"
        except (OSError, termios.error) as e:  # serial.SerialException is an OSError
            if link:
                link.close()
            link = None
            if isinstance(e, termios.error):  # cable pulled out
                raise OSError("connection lost")
            raise


class Handler(BaseHTTPRequestHandler):
    timeout = 5

    def log_message(self, *a):
        pass

    def reply(self, code, body, kind="application/json"):
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def led(self, command=""):
        try:
            self.reply(200, json.dumps({"on": led(command)}).encode())
        except OSError as e:
            self.reply(503, json.dumps({"error": f"ESP32: {e}"}).encode())

    def do_GET(self):
        if self.path == "/":
            self.reply(200, PAGE, "text/html; charset=utf-8")
        elif self.path == "/led":
            self.led()
        else:
            self.reply(404, b"{}")

    def do_POST(self):
        command = self.rfile.read(1).decode("latin-1") if self.headers.get("Content-Length") == "1" else ""
        if self.path != "/led" or command not in ("0", "1"):
            return self.reply(400, b'{"error": "send 0 or 1 to /led"}')
        self.led(command)


if __name__ == "__main__":
    ThreadingHTTPServer(("0.0.0.0", 8080), Handler).serve_forever()
