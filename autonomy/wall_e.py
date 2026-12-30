#!/usr/bin/env python3
"""WALL-E driver: manual and autonomous driving with a live map at http://<pi-ip>:8080.

Lidar scan + SLAM map in (ROS 2), "D <left> <right>" motor commands out (USB to the ESP32).
The ESP32's MPU6050 tells SLAM how far the robot turned; lidar matching finds the rest.
Robot and the web server hold no ROS code, so test_wall_e.py can run them in a simulated room.
"""
import base64
import bisect
import collections
import gzip
import hmac
import json
import math
import os
import secrets
import sys
import termios
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "config.json")
DEFAULTS = {
    "front_deg": None,    # lidar angle that points out of the robot's front; set from the web page
    "half_width": 0.20,   # m, half the robot's width plus a margin
    "stop_dist": 0.50,    # m from the lidar: closer than this ahead means turn on the spot
    "slow_dist": 1.00,    # m: closer than this ahead means slow down and steer away
    "resume_dist": 0.80,  # m of free space ahead needed to stop turning
    "detect": {},         # settings for finding an object, see detect.py, such as {"object": "sports ball"}
    "camera": {},         # extra camera_ros settings for the launch file, such as {"orientation": 180}
}
MANUAL_TIMEOUT = 0.5  # s without a held button
MAX_AGE = 0.5         # s: a drive command that took longer to arrive is ignored
SCAN_TIMEOUT = 0.5    # s without a lidar scan
PAGE_TIMEOUT = 3.0    # s without the page that started autonomous mode
LOOK_TIMEOUT = 5.0    # s without an answer from detect.py
LINK_TIMEOUT = 1.0    # s without an answer from the ESP32
STUCK_TIME = 15.0     # s of turning without finding a way out
MAX_PWM = 100         # the ESP32 sketch caps speed here too (MAX_SPEED), to protect the motor driver
SLOW_PWM = 70         # near obstacles; leaves the outer track room to speed up when steering


def log(text):
    now = time.time()
    print(time.strftime("%H:%M:%S", time.localtime(now)) + f".{int(now * 1000) % 1000:03d} {text}", flush=True)


def load_config(path=CONFIG):
    cfg = dict(DEFAULTS)
    try:
        with open(path) as f:
            cfg.update(json.load(f))
    except FileNotFoundError:
        pass
    if not cfg.get("pin"):
        cfg["pin"] = f"{secrets.randbelow(10**8):08d}"
        save_config(cfg, path)
    return cfg


def save_config(cfg, path=CONFIG):
    tmp = path + ".tmp"
    with open(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w") as f:
        json.dump(cfg, f, indent=2)
    os.replace(tmp, path)


class Heading:
    """How far the robot has turned, from the MPU6050 on the ESP32.

    Whenever the robot stands still, the gyro's own offset is measured again, and gravity shows
    which way is up. So the board may be mounted at any angle.
    """
    STILL = 1.0        # s of standing still per measurement
    MAX_NOISE = 3.0    # deg/s: more than this is moving. The parked robot itself vibrates by 1.6
    MAX_OFFSET = 40.0  # deg/s: more than this is no offset
    MAX_CHANGE = 2.0   # deg/s: a bigger jump of the offset is a slow turn, not drift...
    AGREE = 10         # ...unless this many measurements in a row agree: then the old offset was wrong

    def __init__(self):
        self.yaw, self.rate = 0.0, 0.0  # rad since the start, left is positive; deg/s
        self.at = -1e9
        self.offset = self.up = None    # None until measured
        self.ms, self.still = None, []
        self.seen = collections.deque(maxlen=self.AGREE)  # the last measurements in a row
        self.past = collections.deque(maxlen=200)  # (clock time, yaw) of the last seconds

    def note(self, clock):
        self.past.append((clock, self.yaw))

    def straighten(self, ranges, step, start, seconds):
        """The scan as if every beam had been measured at its start, when the robot turned meanwhile.

        A scan takes over 0.1 s, so a fast turn smears it by many degrees. The A1 measures from the
        last beam to the first one (rplidar_ros reverses them).
        """
        past = list(self.past)
        if len(past) < 2 or past[0][0] > start or start + seconds - past[-1][0] > 0.05:
            return ranges
        times, n = [t for t, _ in past], len(ranges)

        def yaw(t):
            i = min(max(bisect.bisect(times, t), 1), len(past) - 1)
            (t0, y0), (t1, y1) = past[i - 1], past[i]
            return y0 + (y1 - y0) * min(1, (t - t0) / max(t1 - t0, 1e-6))

        first, turned = yaw(start), [math.inf] * n
        for i, r in enumerate(ranges):
            if math.isfinite(r):
                k = round(i + (yaw(start + seconds * (n - 1 - i) / n) - first) / step)
                k %= round(math.tau / step)
                if k < n:
                    turned[k] = min(turned[k], r)
        return turned

    def read(self, line, driving, now):
        """Takes one "I ..." line from the ESP32. False if it is damaged."""
        try:
            ms, *v, check = map(int, line.split()[1:])
        except ValueError:
            return False
        if len(v) != 6 or (ms + sum(v)) & 255 != check:
            return False
        self.add(ms, [a / 16384 for a in v[:3]], [g / 65.5 for g in v[3:]], driving, now)
        return True

    def add(self, ms, acc, gyro, driving, now):
        """acc in g, gyro in deg/s, ms from the ESP32's clock."""
        dt = None if self.ms is None else ((ms - self.ms) & 0xFFFFFFFF) / 1000
        self.ms, self.at = ms, now
        if dt is None or not 0 < dt < 0.5:  # first reading, a long gap or the ESP32 restarted
            self.rate, self.still = 0.0, []
            return
        self.still = [] if driving else self.still + [(dt, acc, gyro)]
        if driving:
            self.seen.clear()
        if sum(s[0] for s in self.still) >= self.STILL:
            self.measure()
            self.still = []
        if self.offset is None:
            return
        rate = sum((g - o) * u for g, o, u in zip(gyro, self.offset, self.up))
        if not driving and abs(rate) < 0.5:
            rate = 0.0  # parked: no drift
        self.yaw += math.radians((rate + self.rate) / 2 * dt)
        self.rate = rate

    def measure(self):
        n = len(self.still)
        acc = [sum(s[1][i] for s in self.still) / n for i in range(3)]
        gyro = [sum(s[2][i] for s in self.still) / n for i in range(3)]
        noise = max(math.sqrt(sum((s[2][i] - gyro[i]) ** 2 for s in self.still) / n) for i in range(3))
        g = math.hypot(*acc)
        if n < 20 or noise > self.MAX_NOISE or not 0.8 < g < 1.2 or max(map(abs, gyro)) > self.MAX_OFFSET:
            self.seen.clear()
            return
        self.seen.append(gyro)
        agree = len(self.seen) == self.AGREE and all(max(v) - min(v) < 0.5 for v in zip(*self.seen))
        if self.offset and not agree and max(abs(a - b) for a, b in zip(gyro, self.offset)) > self.MAX_CHANGE:
            return
        self.offset, self.up = gyro, [a / g for a in acc]

    def turning(self, now):
        return abs(self.rate) > 3 and now - self.at < 0.5

    def status(self, now):
        """Degrees turned, or why there are none."""
        if now - self.at > 0.5:
            return "no data"
        return "keep the robot still" if self.offset is None else round(math.degrees(self.yaw), 1)


class Camera:
    """The newest JPEG picture. Pages ask for one at a time, so a slow connection skips pictures."""

    def __init__(self):
        self.new = threading.Condition()
        self.jpeg, self.id, self.asked_at = b"", 0, -1e9

    def put(self, jpeg):
        with self.new:
            self.jpeg, self.id = jpeg, self.id + 1
            self.new.notify_all()

    def wanted(self, now):
        return now - self.asked_at < 5

    def get(self, after, wait=2.0):
        """(id, jpeg) of the next picture after that id, or None when none came."""
        with self.new:
            self.asked_at = time.monotonic()
            if self.new.wait_for(lambda: self.id != after, wait) and self.jpeg:
                return self.id, self.jpeg


class Finder:
    """The object that detect.py looks for, and what it saw last. It only looks while this is on."""

    def __init__(self, name):
        self.name, self.on = name, False
        self.seen, self.at = None, -1e9

    def switch(self, on, now):
        if on != self.on:
            self.on, self.seen, self.at = on, None, now

    def put(self, text, now):
        """Takes a message from detect.py. A wrong one is ignored: it must never stop the driving."""
        try:
            seen = json.loads(text)
            if seen["state"] != "nothing":
                box = [float(v) for v in seen["boxes"][0]]
                if seen["state"] not in ("maybe", "found") or len(box) != 5 or not math.isfinite(seen["angle"]):
                    raise ValueError("unknown contents")
        except (ValueError, KeyError, TypeError, IndexError) as e:
            log(f"ignored a wrong message from detect.py: {e!r}")
            return
        self.seen, self.at = seen, now

    def status(self, now):
        if not self.on:
            return {"name": self.name, "on": False}
        if now - self.at > LOOK_TIMEOUT:
            return {"name": self.name, "on": True, "state": "no answer"}
        return {"name": self.name, "on": True, **(self.seen or {"state": "starting"})}


class Robot:
    """Decides the track speeds. All times are time.monotonic() seconds."""

    def __init__(self, cfg, save=lambda cfg: None):
        self.cfg, self.save = cfg, save
        self.lock = threading.RLock()
        self.mode, self.note = "manual", "Ready"
        self.speed = MAX_PWM
        self.manual, self.manual_at = (0, 0), -1e9
        self.sent_at = -1e9                 # when the newest drive command or STOP was sent
        self.scan, self.scan_at = [], -1e9  # [(lidar angle in rad, range or inf)]
        self.link_at = self.page_at = -1e9
        self.owner = None                   # id of the page that started autonomous mode
        self.turn, self.turn_at = 0, 0.0    # 1 = left, -1 = right, 0 = not turning
        self.out, self.ahead = (0, 0), 0.0
        self.pose, self.map, self.map_id = (0.0, 0.0, 0.0), None, 0
        self.heading = Heading()
        self.finder = None                  # a Finder when detect.py runs

    # inputs
    def on_scan(self, beams, now):
        with self.lock:
            self.scan, self.scan_at = beams, now

    def on_link(self, line, now):
        with self.lock:
            self.link_at = now
            if line == "W" and self.mode == "auto":
                self.stop("Stopped: someone is driving from the ESP32 Wi-Fi page")
            elif line == "W":
                self.note = "Ignored: the ESP32 Wi-Fi page has control"

    def drive(self, left, right, now, sent=None):
        """False when the command is too old to act on. A slow network can deliver commands late, all at
        once or in the wrong order, and none of them may move the robot after a newer one or a STOP."""
        sent = now if sent is None else sent
        with self.lock:
            if abs(now - sent) > MAX_AGE:
                log(f"ignored a drive command that took {now - sent:.1f} s")
                return False
            if self.mode == "manual" and sent >= self.sent_at:
                self.sent_at = sent
                self.manual, self.manual_at = (left, right), now
            return True

    def stop(self, note="Stopped", now=None):
        with self.lock:
            if now is not None:
                self.sent_at = max(self.sent_at, now)
            self.mode, self.note, self.owner, self.turn = "manual", note, None, 0
            self.manual = (0, 0)

    def start_auto(self, owner, now, sent=None):
        """Returns why autonomous mode can't start, or None when it did."""
        sent = now if sent is None else sent
        with self.lock:
            problem = self.problem(now)
            if not problem and self.cfg["front_deg"] is None:
                problem = "Set the robot's front first"
            # Late, or STOP was pressed since.
            if not problem and not (abs(now - sent) <= MAX_AGE and sent >= self.sent_at):
                problem = "Slow connection: Autonomous did not start. Press it again"
            if problem:
                return problem
            self.mode, self.note, self.owner = "auto", "Exploring", owner
            self.page_at, self.turn, self.manual = now, 0, (0, 0)

    def set_front(self, deg):
        with self.lock:
            self.stop("Front direction saved")
            self.cfg["front_deg"] = round((deg + 180) % 360 - 180, 1)
            self.save(self.cfg)

    def problem(self, now):
        if now - self.link_at > LINK_TIMEOUT:
            return "ESP32 is not answering on USB"
        if now - self.scan_at > SCAN_TIMEOUT:
            return "No lidar data"

    # output
    def tick(self, now):
        with self.lock:
            self.out = self._auto(now) if self.mode == "auto" else (0, 0)
            if self.mode == "manual" and any(self.manual):
                if now - self.manual_at <= MANUAL_TIMEOUT:
                    self.out = self.manual
                else:
                    self.manual, self.note = (0, 0), "Motors stopped: the connection is too slow"
                    log(f"motors stopped: no drive command for {now - self.manual_at:.2f} s")
            return self.out

    def look(self):
        """(free metres ahead, left openness, right openness) from the last scan."""
        front, half = math.radians(self.cfg["front_deg"] or 0), self.cfg["half_width"]
        ahead, seen, total, left, right = 12.0, 0, 0, [], []
        for angle, r in self.scan:
            a = math.remainder(angle - front, math.tau)
            ok = math.isfinite(r) and r > 0
            if abs(a) < math.radians(25):
                total += 1
                seen += ok
            if not ok:
                continue
            x, y = r * math.cos(a), r * math.sin(a)
            if x > 0 and abs(y) <= half:
                ahead = min(ahead, x)
            if math.radians(20) < abs(a) < math.radians(90):
                (left if a > 0 else right).append(min(r, 4.0))
        # Glass, black surfaces and objects under 0.15 m return nothing: no echo is not free space.
        if seen < 0.3 * max(total, 1) or total == 0:
            ahead = 0.0
        return ahead, sum(left) / max(len(left), 1), sum(right) / max(len(right), 1)

    def _auto(self, now):
        problem = self.problem(now)
        if now - self.page_at > PAGE_TIMEOUT:
            problem = "the web page that started it lost its connection"
        if problem:
            self.stop("Stopped: " + problem)
            return 0, 0

        self.ahead, left, right = self.look()
        speed = self.speed
        if not self.turn and self.ahead < self.cfg["stop_dist"]:
            self.turn, self.turn_at = (1 if left >= right else -1), now
        if self.turn:
            if self.ahead >= self.cfg["resume_dist"]:
                self.turn = 0
            elif now - self.turn_at > STUCK_TIME:
                self.stop("Stopped: could not find a way out")
                return 0, 0
            else:
                self.note = "Obstacle: turning " + ("left" if self.turn > 0 else "right")
                # Short bursts with pauses, so SLAM can follow the rotation without odometry.
                if (now - self.turn_at) % 0.5 < 0.3:
                    return -speed * self.turn, speed * self.turn
                return 0, 0
        if self.ahead >= self.cfg["slow_dist"]:
            self.note = "Exploring"
            return speed, speed
        self.note = "Obstacle ahead: slowing and steering"
        steer = max(-0.4, min(0.4, (left - right) / max(left + right, 0.1)))
        return round(SLOW_PWM * (1 - steer)), round(SLOW_PWM * (1 + steer))

    def snapshot(self, now):
        with self.lock:
            self.ahead = self.look()[0]
            pts = [[round(a, 3), round(r, 2)] for a, r in self.scan if math.isfinite(r) and r > 0]
            return {"mode": self.mode, "note": self.note, "problem": self.problem(now), "out": self.out,
                    "ahead": round(self.ahead, 2), "front": self.cfg["front_deg"], "speed": self.speed,
                    "half": self.cfg["half_width"], "stop": self.cfg["stop_dist"],
                    "t": round(now * 1000), "pts": pts, "pose": self.pose, "map_id": self.map_id,
                    "heading": self.heading.status(now),
                    "find": self.finder and self.finder.status(now)}


def make_server(robot, port=8080, host="0.0.0.0", page="page.html", camera=None):
    with open(os.path.join(HERE, page), "rb") as f:
        page = f.read()

    class Handler(BaseHTTPRequestHandler):
        # Connections stay open, because opening one for every request costs an extra round trip.
        protocol_version = "HTTP/1.1"
        disable_nagle_algorithm = True
        timeout = 5  # s without a request before the connection is closed

        def log_message(self, *a):
            pass

        def reply(self, code, body, kind="application/json", **headers):
            if not isinstance(body, bytes):
                body = json.dumps(body).encode()
                if len(body) > 1000 and "gzip" in self.headers.get("Accept-Encoding", ""):
                    body, headers["Content-Encoding"] = gzip.compress(body, 5), "gzip"
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            if self.close_connection:
                self.send_header("Connection", "close")
            for name, value in headers.items():
                self.send_header(name, value)
            self.end_headers()
            self.wfile.write(body)

        def allowed(self):
            if hmac.compare_digest(self.headers.get("X-Pin", "").encode(), robot.cfg["pin"].encode()):
                return True
            time.sleep(1)
            self.reply(403, {"error": "Wrong PIN"})
            return False

        def do_GET(self):
            if self.path == "/":
                return self.reply(200, page, "text/html; charset=utf-8")
            if not self.allowed():
                return
            if self.path == "/state":
                return self.reply(200, robot.snapshot(time.monotonic()))
            if self.path == "/map":
                return self.reply(200, robot.map)
            if self.path.startswith("/camera/"):  # the id of the last picture the page has
                after = self.path[len("/camera/"):]
                got = camera.get(int(after)) if camera and after.isdecimal() and len(after) < 10 else None
                if got:
                    return self.reply(200, got[1], "image/jpeg", Picture=str(got[0]))
                return self.reply(503, {"error": "No camera picture"})
            self.reply(404, {"error": "not found"})

        def do_POST(self):
            now = time.monotonic()
            sent = lambda: float(q["t"]) / 1000 if "t" in q else None
            if self.path == "/stop":  # anyone may stop the robot, and nothing comes before it
                robot.stop(now=now)
            size = self.headers.get("Content-Length", "0")
            if not size.isdecimal() or len(size) > 3 or "Transfer-Encoding" in self.headers:
                self.close_connection = True  # an unread body would be taken for the next request
                return self.reply(400, {"error": "bad length"})
            body = self.rfile.read(int(size))
            if self.path == "/stop":
                return self.reply(200, {})
            if not self.allowed():
                return
            try:
                q = json.loads(body)
                if self.path == "/drive":
                    left, right = int(q["l"]), int(q["r"])
                    if max(abs(left), abs(right)) > 255:
                        raise ValueError("speed out of range")
                    if not robot.drive(left, right, now, sent()):
                        return self.reply(409, {"error": "Slow connection: WALL-E ignored a late command"})
                elif self.path == "/auto":
                    problem = robot.start_auto(str(q["id"]), now, sent())
                    if problem:
                        return self.reply(409, {"error": problem})
                elif self.path == "/alive":
                    with robot.lock:
                        if robot.owner == str(q["id"]):
                            robot.page_at = now
                elif self.path == "/speed":
                    robot.speed = max(80, min(MAX_PWM, int(q["v"])))
                elif self.path == "/find":
                    if not robot.finder or not isinstance(q["on"], bool):
                        raise ValueError("can't look for objects")
                    robot.finder.switch(q["on"], now)
                elif self.path == "/front":
                    deg = float(q["deg"])
                    if not math.isfinite(deg):
                        raise ValueError("bad angle")
                    robot.set_front(deg)
                else:
                    return self.reply(404, {"error": "not found"})
            except (ValueError, KeyError, TypeError, OverflowError) as e:
                return self.reply(400, {"error": str(e)})
            self.reply(200, {})

    class Server(ThreadingHTTPServer):
        daemon_threads = True

        def handle_error(self, request, client_address):
            if not isinstance(sys.exc_info()[1], ConnectionError):  # a page that went away is no error
                super().handle_error(request, client_address)

    return Server((host, port), Handler)


def serial_loop(robot, port, on_turn=lambda: None):
    """Send the track speeds 10 times a second and read the MPU6050; reopen the port when the
    cable comes back. on_turn is called after new MPU6050 readings."""
    import serial
    while True:
        try:
            link = serial.Serial(None, 115200, timeout=0.02, write_timeout=0.2)
            link.dtr = link.rts = False  # these lines reset the ESP32 on some boards
            link.port = port
            link.open()
            buf, last, out, send_at, ask_at = b"", None, (0, 0), 0, 0
            while True:
                now = time.monotonic()
                if now >= send_at:
                    send_at = now + 0.1
                    out = robot.tick(now)
                    link.write(b"D %d %d\n" % out)
                if now >= ask_at:  # keeps the MPU6050 readings coming
                    ask_at = now + 0.5
                    link.write(b"G\n")
                buf = (buf + link.read(max(1, link.in_waiting)))[-4096:]
                *lines, buf = buf.split(b"\n")
                now, turned = time.monotonic(), False
                for line in lines:
                    if line.startswith(b"I "):
                        turned = robot.heading.read(line, any(out), now) or turned
                        continue
                    if line.startswith((b"ok", b"W")):
                        robot.on_link(line.strip().decode(errors="replace"), now)
                    if (out, line) != last:  # log what was sent and how the ESP32 answered
                        last = out, line
                        log(f"motors {out[0]} {out[1]}: ESP32 says {line.strip()!r}")
                if turned:
                    on_turn()
        except (OSError, termios.error) as e:  # serial.SerialException is an OSError
            print(f"ESP32 link on {port}: {e}; retrying", flush=True)
            robot.stop("Stopped: ESP32 USB link lost")
            time.sleep(1)


def main():
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

    rclpy.init()
    node = Node("wall_e")
    robot, camera = Robot(load_config(), save_config), Camera()
    slam_scan = node.create_publisher(LaserScan, "scan_slam", qos_profile_sensor_data)
    moved_at, scans = [time.monotonic()], [0]

    def on_scan(m):
        now = time.monotonic()
        robot.on_scan([(m.angle_min + i * m.angle_increment,
                        r if m.range_min < r < m.range_max else math.inf)
                       for i, r in enumerate(m.ranges)], now)
        # SLAM adds every scan to its graph, so feed it only while moving (and to start the map).
        scans[0] += 1
        if any(robot.out) or robot.heading.turning(now):  # also when turned by hand
            moved_at[0] = now
        if scans[0] < 50 or now - moved_at[0] < 2:
            if robot.heading.turning(now):
                m.ranges = robot.heading.straighten(m.ranges, m.angle_increment,
                                                    m.header.stamp.sec + m.header.stamp.nanosec / 1e9, m.scan_time)
            slam_scan.publish(m)

    def on_map(m):
        i = m.info
        data = base64.b64encode(m.data.tobytes()).decode()  # 255 = unknown
        with robot.lock:
            new = {"w": i.width, "h": i.height, "res": i.resolution,
                   "ox": i.origin.position.x, "oy": i.origin.position.y, "d": data}
            if new != robot.map:  # pages only load it again when it changed
                robot.map = new
                robot.map_id += 1

    tf = Buffer()
    TransformListener(tf, node)

    def on_pose():
        try:
            t = tf.lookup_transform("map", "laser", rclpy.time.Time()).transform
        except TransformException:
            return
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        robot.pose = (t.translation.x, t.translation.y, yaw)

    # SLAM starts its search from this: the turn from the MPU6050, and no movement, which the lidar
    # matching has to find. Without the MPU6050 the last heading stays, so SLAM works as before.
    turn_out, turn_lock, turn_at = TransformBroadcaster(node), threading.Lock(), [-1e9]

    def send_turn():
        with turn_lock:
            t, clock = TransformStamped(), node.get_clock().now()
            robot.heading.note(clock.nanoseconds / 1e9)
            t.header.stamp = clock.to_msg()
            t.header.frame_id, t.child_frame_id = "odom", "base_footprint"
            t.transform.rotation.z = math.sin(robot.heading.yaw / 2)
            t.transform.rotation.w = math.cos(robot.heading.yaw / 2)
            turn_out.sendTransform(t)
            turn_at[0] = time.monotonic()

    def send_turn_if_quiet():
        if time.monotonic() - turn_at[0] > 0.04:
            send_turn()

    # With detect.py the camera sends big pictures, and detect.py makes the small ones for the page.
    name = os.environ.get("WALLE_FIND")
    if name:
        robot.finder = Finder(name)
    pictures = "camera/small/compressed" if name else "camera/image_raw/compressed"
    listening = {}

    def listen(wanted, kind, topic, act, qos):
        if wanted and topic not in listening:
            listening[topic] = node.create_subscription(kind, topic, act, qos)
        elif not wanted and topic in listening:
            node.destroy_subscription(listening.pop(topic))

    def on_seen(m):
        robot.finder.put(m.data, time.monotonic())

    def camera_on_off():  # JPEGs are only made, and objects only looked for, while someone listens
        listen(camera.wanted(time.monotonic()), CompressedImage, pictures,
               lambda m: camera.put(bytes(m.data)), qos_profile_sensor_data)
        listen(robot.finder and robot.finder.on, String, "detections", on_seen, 1)

    node.create_timer(0.05, send_turn_if_quiet)
    node.create_timer(0.2, camera_on_off)
    node.create_subscription(LaserScan, "scan_filtered", on_scan, qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid, "map", on_map,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_timer(0.1, on_pose)
    port = os.environ.get("WALLE_ESP_PORT", "/dev/ttyACM0")
    threading.Thread(target=serial_loop, args=(robot, port, send_turn), daemon=True).start()
    threading.Thread(target=make_server(robot, camera=camera).serve_forever, daemon=True).start()
    print(f"Web page on port 8080, PIN {robot.cfg['pin']}", flush=True)
    rclpy.spin(node)


if __name__ == "__main__":
    main()
