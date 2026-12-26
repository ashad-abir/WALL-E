#!/usr/bin/env python3
"""Runs led.py's web server against a fake ESP32; needs python3-serial, no board."""
import json
import os
import pty
import threading
import tty
import urllib.error
import urllib.request

master, slave = pty.openpty()
tty.setraw(master)
tty.setraw(slave)
os.environ["LED_PORT"] = os.ttyname(slave)
import led

state = [0]
silent = False


def esp32():
    while True:
        for c in os.read(master, 64).decode():
            if c in "01":
                state[0] = int(c)
            elif c == "\n" and not silent:
                os.write(master, b"LED %d\r\n" % state[0])


def call(body=None, path="/led"):
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{server.server_port}{path}", body) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


threading.Thread(target=esp32, daemon=True).start()
server = led.ThreadingHTTPServer(("127.0.0.1", 0), led.Handler)
threading.Thread(target=server.serve_forever, daemon=True).start()

assert call(path="/")[0] == 200
for body, on in ((None, False), (b"1", True), (None, True), (b"0", False), (None, False)):
    code, answer = call(body)
    assert (code, json.loads(answer)) == (200, {"on": on}), (body, code, answer)
    assert state[0] == on
for bad in (b"2", b"11", b""):
    assert call(bad)[0] == 400, bad
silent = True
assert call(b"1")[0] == 503
silent = False
assert call(b"1")[0] == 200  # recovers
led.link.reset_input_buffer = lambda: led.termios.tcflush(slave_gone, led.termios.TCIFLUSH)
slave_gone = os.open("/dev/null", os.O_RDONLY)  # makes tcflush fail like a pulled cable
assert call()[0] == 503
assert call()[0] == 200  # recovers
os.environ["LED_PORT"] = "/dev/nothing*"
led.link.close()
led.link = None
assert call() == (503, b'{"error": "ESP32: not plugged in or has no power"}')
print("OK")
