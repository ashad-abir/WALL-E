#!/usr/bin/env python3
"""Tests for wall_e.py in a simulated room; no ROS or robot needed.

python3 test_wall_e.py          run the tests
python3 test_wall_e.py --serve  open the web page on http://localhost:8099 with a simulated robot (PIN 1234)
"""
import base64
import gzip
import http.client
import contextlib
import importlib.util
import io
import json
import math
import os
import pty
import random
import select
import sys
import threading
import time
import tty
import unittest
import urllib.error
import urllib.request

import wall_e

FRONT = 30  # degrees; the simulated lidar is mounted rotated, to prove front_deg is honoured
# Walls and boxes as line segments, metres
BOX = lambda x, y, w, h: [((x, y), (x + w, y)), ((x + w, y), (x + w, y + h)), ((x + w, y + h), (x, y + h)), ((x, y + h), (x, y))]
ROOM = BOX(0, 0, 6, 5) + BOX(2.5, 1.8, 0.6, 0.6) + BOX(4.2, 3.4, 0.8, 0.5)


class Sim:
    def __init__(self, walls=ROOM, pose=(1.0, 1.0, 0.3)):
        self.walls, (self.x, self.y, self.yaw) = walls, pose
        self.seen = {}
        self.tracks = [[0, 0, 0.0], [0, 0, 0.0]]  # speed, last direction, seconds stopped

    def ray(self, angle):
        dx, dy, best = math.cos(angle), math.sin(angle), math.inf
        for (ax, ay), (bx, by) in self.walls:
            ex, ey = bx - ax, by - ay
            det = ex * dy - ey * dx
            if abs(det) < 1e-9:
                continue
            t = (ex * (ay - self.y) - ey * (ax - self.x)) / det
            u = (dx * (ay - self.y) - dy * (ax - self.x)) / det
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        return best

    def scan(self, step=1):
        beams = []
        for deg in range(-180, 180, step):
            hidden = (deg - 150) % 360 <= 125  # the real mask: 150 deg round the back to -85 deg
            r = math.inf if hidden else self.ray(self.yaw + math.radians(deg - FRONT))
            beams.append((math.radians(deg), r if 0.15 < r < 12 else math.inf))
            if r < 12:
                a = self.yaw + math.radians(deg - FRONT)
                self.seen[(int((self.x + r * math.cos(a)) * 20), int((self.y + r * math.sin(a)) * 20))] = 100
        return beams

    def motor(self, track, target, dt):
        """The ESP32 sketch: cap 100, 0 to 100 in 0.25 s, 0.3 s rest before reversing, instant stop."""
        speed, last, rest = track
        target = max(-100, min(100, target))
        way = (target > 0) - (target < 0)
        if way == 0 or speed * way < 0:
            track[:] = 0, (speed > 0) - (speed < 0) or last, 0.0 if speed else rest + dt
        elif speed == 0 and way == -last and rest < 0.3:
            track[2] += dt
        else:
            track[0] = way * min(abs(speed) + 400 * dt, abs(target))
        return (speed + track[0]) / 2 if track[0] else 0

    def move(self, left, right, dt, grip=1.0):
        left, right = (self.motor(t, v, dt) for t, v in zip(self.tracks, (left, right)))
        v, w = (left + right) / 2 / 255 * 0.5, (right - left) / 255 * 0.5 / 0.2 * grip
        self.yaw += w * dt
        self.x += v * math.cos(self.yaw) * dt
        self.y += v * math.sin(self.yaw) * dt

    def clearance(self):
        return min(self.ray(math.radians(d)) for d in range(0, 360, 5))


def ready(front=FRONT):
    robot = wall_e.Robot({**wall_e.DEFAULTS, "front_deg": front, "pin": "1234"})
    robot.on_link("ok", 0)
    robot.on_scan(Sim().scan(), 0)
    return robot


class Driving(unittest.TestCase):
    def test_explores_without_hitting_anything(self):
        for yaw in (0.0, 0.9, 2.2, 3.5, 5.0):
            sim, robot = Sim(pose=(1.0, 1.0, yaw)), ready()
            self.assertIsNone(robot.start_auto("me", 0))
            closest, cells = 9, set()
            for i in range(1, 3000):  # 5 minutes
                now = i * 0.1
                robot.on_link("ok", now)
                robot.page_at = now
                robot.on_scan(sim.scan(3), now)
                sim.move(*robot.tick(now), 0.1)
                closest = min(closest, sim.clearance())
                cells.add((int(sim.x), int(sim.y)))
            self.assertEqual(robot.mode, "auto", robot.note)
            self.assertGreater(closest, 0.18, f"start yaw {yaw}")
            self.assertGreater(len(cells), 8, f"start yaw {yaw} stayed in one corner")

    def test_turns_out_of_a_wall_with_slipping_tracks(self):
        sim, robot = Sim(pose=(5.45, 2.0, 0.0)), ready()  # 0.55 m from the wall, facing it
        robot.start_auto("me", 0)
        for i in range(1, 150):
            now = i * 0.1
            robot.on_link("ok", now)
            robot.page_at = now
            robot.on_scan(sim.scan(3), now)
            out = robot.tick(now)
            self.assertLessEqual(max(map(abs, out)), wall_e.MAX_PWM)
            sim.move(*out, 0.1, grip=0.4)  # skidding tracks turn much less than their speed suggests
        self.assertEqual(robot.mode, "auto", robot.note)
        self.assertGreater(sim.clearance(), 0.18)
        self.assertGreater(math.cos(sim.yaw - math.pi), -0.7, "still facing the wall")

    def test_no_echo_ahead_is_not_free_space(self):
        robot = ready()
        robot.on_scan([(a, math.inf) for a, _ in robot.scan], 0)
        self.assertEqual(robot.look()[0], 0.0)
        robot.on_scan([], 0)
        self.assertEqual(robot.look()[0], 0.0)

    def test_boxed_in_gives_up(self):
        robot = ready()
        robot.start_auto("me", 0)
        for i in range(1, 200):
            now = i * 0.1
            robot.on_link("ok", now)
            robot.page_at = now
            robot.on_scan([(math.radians(d), 0.3) for d in range(-180, 180)], now)
            out = robot.tick(now)
        self.assertEqual((robot.mode, out), ("manual", (0, 0)))
        self.assertIn("way out", robot.note)

    def test_auto_stops_when_something_is_lost(self):
        for lost in ("scan_at", "link_at", "page_at"):
            robot = ready()
            robot.start_auto("me", 0)
            self.assertNotEqual(robot.tick(0.1), (0, 0))
            for name in ("scan_at", "link_at", "page_at"):
                setattr(robot, name, 0 if name == lost else 5)
            self.assertEqual((robot.tick(5), robot.mode), ((0, 0), "manual"), lost)

    def test_auto_needs_front_lidar_and_esp32(self):
        self.assertIn("front", ready(None).start_auto("me", 0))
        self.assertIn("ESP32", ready().start_auto("me", 5))
        robot = ready()
        robot.link_at = 5
        self.assertIn("lidar", robot.start_auto("me", 5))
        self.assertIn("lidar", robot.start_auto("me", 5, sent=1))  # not hidden by a slow connection
        self.assertIn("front", ready(None).start_auto("me", 0, sent=-5))
        self.assertEqual(robot.mode, "manual")

    def test_manual_hold_to_drive_and_mode_switch(self):
        robot = ready()
        robot.drive(100, 100, 0)
        self.assertEqual(robot.tick(0.3), (100, 100))
        self.assertEqual(robot.tick(0.6), (0, 0))
        robot.drive(100, 100, 1)
        robot.stop()
        self.assertEqual(robot.tick(1), (0, 0))
        robot.start_auto("me", 0)
        robot.drive(-200, -200, 0)
        self.assertNotEqual(robot.tick(0), (-200, -200))
        robot.stop()
        self.assertEqual(robot.tick(0), (0, 0))

    def test_wifi_page_takes_over(self):
        robot = ready()
        robot.start_auto("me", 0)
        robot.on_link("W", 0)
        self.assertEqual((robot.mode, robot.tick(0)), ("manual", (0, 0)))


class Turning(unittest.TestCase):
    """The heading from a simulated MPU6050 with an offset, noise and a tilted mounting."""
    OFFSET = (-7.9, 1.5, 2.0)  # measured on the real board, 2026-12-29
    TILT = math.radians(20)    # rolled around its x axis

    def setUp(self):
        self.h, self.ms, self.now, self.rng = wall_e.Heading(), 2**32 - 5000, 0.0, random.Random(1)

    def feed(self, seconds, rate=0.0, driving=False, noise=0.1, keep=lambda i: True):
        up = (0.0, math.sin(self.TILT), math.cos(self.TILT))
        for i in range(round(seconds * 100)):
            self.ms, self.now = (self.ms + 10) & 0xFFFFFFFF, self.now + 0.01
            noises = noise if isinstance(noise, tuple) else (noise,) * 3
            gyro = [rate * u + o + self.rng.gauss(0, n) for u, o, n in zip(up, self.OFFSET, noises)]
            acc = [1.08 * u + self.rng.gauss(0, 0.01) for u in up]
            v = [round(a * 16384) for a in acc] + [round(g * 65.5) for g in gyro]
            line = b"I %d %d %d %d %d %d %d %d" % (self.ms, *v, (self.ms + sum(v)) & 255)
            if keep(i):
                self.assertTrue(self.h.read(line, driving, self.now))

    def degrees(self):
        return math.degrees(self.h.yaw)

    def test_vibration_of_the_parked_robot(self):
        self.feed(3, noise=(0.25, 1.62, 0.15))  # as measured on the real robot
        self.assertEqual(self.h.status(self.now), 0)
        self.feed(3, 90, driving=True)
        self.assertAlmostEqual(self.degrees(), 270, delta=3)

    def test_offset_measured_during_a_slow_turn_is_corrected(self):
        self.feed(1.5, 6)
        self.assertGreater(abs(self.h.offset[2] - self.OFFSET[2]), 4)
        self.feed(12)
        before = self.degrees()
        self.feed(60)
        self.assertAlmostEqual(self.degrees(), before, delta=1)
        self.feed(2, 6)  # a short slow turn is still a turn
        self.assertAlmostEqual(self.degrees(), before + 12, delta=1)

    def test_turns_are_measured_and_parking_does_not_drift(self):
        self.assertEqual(self.h.status(0), "no data")
        self.feed(0.5)
        self.assertEqual(self.h.status(self.now), "keep the robot still")
        self.feed(1)
        self.feed(3, 90, driving=True)           # left; the ESP32's clock wraps around here
        self.assertAlmostEqual(self.degrees(), 270, delta=2)
        self.feed(1, -90, driving=True)
        self.assertAlmostEqual(self.degrees(), 180, delta=2)
        before = self.degrees()
        self.feed(600)
        self.assertAlmostEqual(self.degrees(), before, delta=1)
        self.feed(1, 60)                         # turned by hand
        self.assertTrue(self.h.turning(self.now))
        self.assertAlmostEqual(self.degrees(), before + 60, delta=2)

    def test_slow_steady_turn_is_not_taken_for_an_offset(self):
        self.feed(1.5)
        self.feed(9, 10)
        self.assertAlmostEqual(self.degrees(), 90, delta=2)

    def test_lost_and_damaged_lines(self):
        self.feed(1.5)
        self.feed(3, 60, driving=True, keep=lambda i: i % 10 < 7)
        self.assertAlmostEqual(self.degrees(), 180, delta=3)
        for bad in (b"I 1 2 3", b"I 100 0 0 16384 0 0 0 1", b"I a b c d e f g h", b"I "):
            self.assertFalse(self.h.read(bad, False, self.now))

    def test_restart_of_the_esp32_does_not_jump(self):
        self.feed(1.5)
        self.feed(1, 90, driving=True)
        before = self.degrees()
        self.ms = 0
        self.feed(0.01, 90, driving=True)
        self.assertAlmostEqual(self.degrees(), before, delta=0.1)
        self.assertEqual(self.h.status(self.now + 1), "no data")
        self.assertFalse(self.h.turning(self.now + 1))

    def test_scan_during_a_turn_is_straightened(self):
        # Turning left at 100 deg/s, seen by a lidar that measures from +180 to -180 degrees in 0.135 s.
        for i in range(30):
            self.h.yaw = math.radians(100 * i * 0.01)
            self.h.note(50 + i * 0.01)
        sim, seen, still = Sim(), [], []
        for i in range(360):
            a = math.radians(i - 180)
            still.append(sim.ray(sim.yaw + a))
            seen.append(sim.ray(sim.yaw + a + math.radians(100 * 0.135 * (359 - i) / 360)))
        better = self.h.straighten(seen, math.radians(1), 50.0, 0.135)
        wrong = lambda scan: sum(abs(a - b) > 0.1 for a, b in zip(scan, still) if math.isfinite(a))
        self.assertGreater(wrong(seen), 100)
        self.assertLess(wrong(better), 15)
        self.assertGreater(sum(map(math.isfinite, better)), 335)
        self.assertIs(self.h.straighten(seen, math.radians(1), 60.0, 0.135), seen)  # no readings then

    def test_shaking_is_not_standing_still(self):
        self.feed(5, noise=5)
        self.assertEqual(self.h.status(self.now), "keep the robot still")


@unittest.skipUnless(importlib.util.find_spec("serial"), "needs python3-serial")
class Usb(unittest.TestCase):
    def test_reads_turns_and_keeps_commanding(self):
        robot, turns = ready(), []
        robot.link_at = -1e9
        ours, port = pty.openpty()
        tty.setraw(port)
        threading.Thread(target=wall_e.serial_loop, daemon=True,
                         args=(robot, os.ttyname(port), lambda: turns.append(1))).start()
        got, start = b"", time.monotonic()
        with contextlib.redirect_stdout(io.StringIO()):
            for i in range(200):
                v = (0, 0, 16384, 0, 0, 0)
                os.write(ours, b"I %d %d %d %d %d %d %d %d\r\n" % (i * 10, *v, (i * 10 + sum(v)) & 255))
                if i % 10 == 0:
                    os.write(ours, b"ok 0 0\r\n")
                time.sleep(0.01)
                if select.select([ours], [], [], 0)[0]:
                    got += os.read(ours, 4096)
        seconds, now = time.monotonic() - start, time.monotonic()
        self.assertAlmostEqual(got.count(b"D 0 0\n"), seconds * 10, delta=4)
        self.assertGreaterEqual(got.count(b"G\n"), 3)
        self.assertEqual(robot.heading.status(now), 0.0)
        self.assertLess(now - robot.link_at, 0.5)
        self.assertGreater(len(turns), 50)


class Web(unittest.TestCase):
    def setUp(self):
        self.robot, self.camera = ready(), wall_e.Camera()
        now = time.monotonic()
        self.robot.on_link("ok", now + 60)
        self.robot.scan_at = now + 60
        self.server = wall_e.make_server(self.robot, 0, "127.0.0.1", camera=self.camera)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()

    def call(self, path, body=None, pin="1234"):
        req = urllib.request.Request(f"http://127.0.0.1:{self.server.server_port}{path}",
                                     None if body is None else json.dumps(body).encode(), {"X-Pin": pin})
        try:
            with urllib.request.urlopen(req) as r:
                return r.status
        except urllib.error.HTTPError as e:
            e.close()
            return e.code

    def test_pin_and_stop(self):
        self.assertEqual(self.call("/auto", {"id": "a"}, "0000"), 403)
        self.assertEqual(self.robot.mode, "manual")
        self.assertEqual(self.call("/state", pin=""), 403)
        self.assertEqual(self.call("/auto", {"id": "a"}), 200)
        self.assertEqual(self.robot.mode, "auto")
        self.assertEqual(self.call("/stop", {}, "0000"), 200)
        self.assertEqual(self.robot.mode, "manual")

    def test_camera(self):
        self.assertFalse(self.camera.wanted(time.monotonic()))
        self.assertEqual(self.call("/camera/0", pin="0000"), 403)
        self.assertFalse(self.camera.wanted(time.monotonic()))
        self.assertEqual(self.call("/camera/0"), 503)  # nothing comes
        self.assertTrue(self.camera.wanted(time.monotonic()))
        threading.Timer(0.3, self.camera.put, [b"first"]).start()
        self.assertEqual(self.call("/camera/0"), 200)  # waits for it
        self.assertEqual(self.call("/camera/1"), 503)  # and never repeats one
        self.camera.put(b"second")
        self.camera.put(b"third")
        self.assertEqual(self.camera.get(1), (3, b"third"))
        for path in ("/camera/", "/camera/x", "/camera/-1"):
            self.assertEqual(self.call(path), 503, path)

    def test_find_object(self):
        find = lambda: self.robot.snapshot(time.monotonic())["find"]
        self.assertIsNone(find())                             # detect.py doesn't run
        self.assertEqual(self.call("/find", {"on": True}), 400)
        self.robot.finder = finder = wall_e.Finder("ball")
        self.assertEqual(find(), {"name": "ball", "on": False})
        self.assertEqual(self.call("/find", {"on": True}, "0000"), 403)
        self.assertEqual(self.call("/find", {"on": 1}), 400)
        self.assertEqual(self.call("/find", {"on": True}), 200)
        self.assertEqual(find()["state"], "starting")
        good = {"state": "maybe", "angle": 5.0, "boxes": [[0.3, 0.1, 0.1, 0.2, 0.2]]}
        finder.put(json.dumps(good), time.monotonic())
        self.assertEqual(find()["state"], "maybe")
        with contextlib.redirect_stdout(io.StringIO()):
            for wrong in ("{", "[1]", "5", "null", "{}", json.dumps({**good, "boxes": []}),
                          json.dumps({**good, "angle": None}), json.dumps({**good, "state": "x"})):
                finder.put(wrong, time.monotonic())
                self.assertEqual(self.call("/state"), 200, wrong)
                self.assertEqual(find()["angle"], 5.0, wrong)
        finder.put('{"state": "nothing", "angle": null, "boxes": []}', time.monotonic())
        self.assertEqual(find()["state"], "nothing")
        self.assertEqual(finder.status(time.monotonic() + 6)["state"], "no answer")
        self.assertEqual(self.call("/find", {"on": False}), 200)
        self.assertEqual(find(), {"name": "ball", "on": False})

    def test_late_and_reordered_commands(self):
        robot, now = self.robot, time.monotonic() - 0.1
        send = lambda left, sent: self.call("/drive", {"l": left, "r": left, "t": sent * 1000})
        self.assertEqual(send(90, now), 200)
        self.assertEqual(robot.tick(time.monotonic()), (90, 90))
        self.assertEqual(send(0, now + 0.02), 200)            # released
        self.assertEqual(send(90, now + 0.01), 200)           # an older one arrives after that
        self.assertEqual(robot.tick(time.monotonic()), (0, 0))
        self.assertEqual(send(90, now - 0.5), 409)            # too late to act on
        self.assertEqual(robot.tick(time.monotonic()), (0, 0))
        self.assertEqual(self.call("/drive", {"l": 90, "r": 90, "t": "nan"}), 200)
        self.assertEqual(robot.tick(time.monotonic()), (0, 0))
        sent = time.monotonic()
        self.assertEqual(self.call("/stop", {}), 200)
        self.assertEqual(send(90, sent), 200)                 # sent before STOP, arrives after it
        self.assertEqual(robot.tick(time.monotonic()), (0, 0))
        self.assertEqual(self.call("/auto", {"id": "a", "t": sent * 1000}), 409)
        self.assertEqual(self.call("/auto", {"id": "a", "t": "nan"}), 409)
        self.assertEqual(robot.mode, "manual")
        self.assertEqual(send(90, time.monotonic()), 200)     # a new press works
        self.assertEqual(robot.tick(time.monotonic()), (90, 90))
        self.assertEqual(robot.tick(time.monotonic() + 0.6), (0, 0))

    def test_one_connection_for_many_requests(self):
        link = http.client.HTTPConnection("127.0.0.1", self.server.server_port, timeout=5)

        def ask(method, path, body=None, pin="1234", **headers):
            link.request(method, path, body, {"X-Pin": pin, **headers})
            r = link.getresponse()
            return r.status, r.read(), r.headers
        self.assertEqual(ask("GET", "/state")[0], 200)
        first = link.sock
        self.assertEqual(ask("POST", "/drive", '{"l": 1, "r": 1}', "0000")[0], 403)
        self.assertEqual(ask("POST", "/stop", '{"x": 1}', "")[0], 200)
        self.assertEqual(ask("POST", "/stop")[0], 200)
        self.assertEqual(ask("POST", "/drive", "no json")[0], 400)
        self.robot.map = {"d": "A" * 60000}
        status, body, headers = ask("GET", "/map", **{"Accept-Encoding": "gzip"})
        self.assertEqual((status, headers["Content-Encoding"]), (200, "gzip"))
        self.assertLess(len(body), 1000)
        self.assertEqual(json.loads(gzip.decompress(body)), self.robot.map)
        self.assertIs(link.sock, first)                       # still the same connection
        self.robot.start_auto("a", time.monotonic())
        self.assertEqual(ask("POST", "/stop", "x" * 5000)[0], 400)
        self.assertEqual(self.robot.mode, "manual")           # stops whatever comes with it
        self.assertIsNone(link.sock)                          # closed: the body was not read
        link.close()

    def test_bad_input(self):
        for path, body in (("/drive", {"l": 999, "r": 0}), ("/drive", {"l": 1}), ("/drive", [1]),
                           ("/front", {"deg": "nan"}), ("/speed", {"v": None})):
            self.assertEqual(self.call(path, body), 400, (path, body))
        self.assertEqual(self.call("/state"), 200)


def serve():
    sim, robot, camera = Sim(), ready(None), wall_e.Camera()
    robot.finder = wall_e.Finder("bottle")
    pictures = [open(name, "rb").read() for name in sys.argv[2:]]  # optional JPEG files for the camera
    threading.Thread(target=wall_e.make_server(robot, 8099, "127.0.0.1", camera=camera).serve_forever, daemon=True).start()
    print("http://localhost:8099  PIN 1234", flush=True)
    n = 0
    while True:
        now = time.monotonic()
        robot.on_link("ok", now)
        robot.on_scan(sim.scan(), now)
        sim.move(*robot.tick(now), 0.1)
        robot.pose = (sim.x, sim.y, sim.yaw - math.radians(FRONT))
        if n % 20 == 0:
            w, h = 140, 120
            grid = bytearray(b"\xff" * (w * h))
            for (cx, cy), v in list(sim.seen.items()):
                if 0 <= cx + 10 < w and 0 <= cy + 10 < h:
                    grid[(cy + 10) * w + cx + 10] = v
            robot.map = {"w": w, "h": h, "res": 0.05, "ox": -0.5, "oy": -0.5, "d": base64.b64encode(grid).decode()}
            robot.map_id += 1
        robot.heading.yaw, robot.heading.offset, robot.heading.at = sim.yaw, (0, 0, 0), now
        if pictures:
            camera.put(pictures[n % len(pictures)])
        x = 0.5 + 0.4 * math.sin(n / 20)  # a pretend object that moves through the picture
        robot.finder.put(json.dumps({"state": "found" if x > 0.5 else "maybe", "angle": round(math.degrees(math.atan(1.2 * (0.5 - x))), 1),
                          "boxes": [[0.8 if x > 0.5 else 0.3, x - 0.03, 0.5, x + 0.03, 0.58]]}), now)
        n += 1
        time.sleep(0.1)


if __name__ == "__main__":
    serve() if "--serve" in sys.argv else unittest.main()
