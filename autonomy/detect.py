#!/usr/bin/env python3
"""Finds one kind of object in the camera picture, also far away. Started by wall_e.launch.py.

It looks at the whole picture made smaller (near objects), and at full-size pieces across the middle
(far objects, which are only a few pixels wide). Once it sees one, it mostly looks at that place only.
It also makes the small pictures for the web page.

python3 detect.py photo.jpg    try it on a photo: prints what it finds and how long it takes,
                               and saves photo.found.jpg
"""
import array
import importlib.util
import json
import math
import os
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULTS = {
    "object": "bottle",       # one of the names in the model's metadata.yaml
    "model": "yolo26n",       # folder in models/
    "maybe": 0.15,            # score from which there might be an object
    "sure": 0.4,              # score from which it is one, when seen in two of three looks
    "middle": 0.5,            # height of the horizon in the picture: 0 is the top, 1 the bottom
    "fov": 62.2,              # degrees the camera sees from left to right
    "threads": 1,             # processor cores to use. More is faster, but needs more power and leaves
                              # less for the map: the Pi has 4, and the rest of WALL-E needs about 2
}
FOLLOW = 3  # looks at the object's place only, between two looks at everything
LOOK_TIME = 1 / 3  # s for one look at least: faster ones only cost power
PAGE_WIDTH, PAGE_QUALITY = 480, 50  # about 15 KB a picture, for slow Wi-Fi


def settings(path=os.path.join(HERE, "config.json")):
    """DEFAULTS plus "detect" in config.json. Raises ValueError when detection can't work."""
    cfg = dict(DEFAULTS)
    try:
        with open(path) as f:
            cfg.update(json.load(f).get("detect") or {})
    except FileNotFoundError:
        pass
    except (ValueError, TypeError, AttributeError) as e:
        raise ValueError(f"config.json has a mistake: {e}")
    for name in ("ncnn", "cv2"):
        if not importlib.util.find_spec(name):
            raise ValueError(f"the Python package {name} is not installed")
    for name in ("maybe", "sure", "middle", "fov", "threads"):
        if isinstance(cfg[name], bool) or not isinstance(cfg[name], (int, float)):
            raise ValueError(f'"{name}" must be a number')
    if not 0 < cfg["maybe"] <= cfg["sure"] <= 1 or not 0 <= cfg["middle"] <= 1:
        raise ValueError('"maybe", "sure" and "middle" must be between 0 and 1, and "maybe" not above "sure"')
    if not 0 < cfg["fov"] < 180 or not 1 <= cfg["threads"] <= 4:
        raise ValueError('"fov" must be between 0 and 180, and "threads" between 1 and 4')
    names = model_info(cfg["model"])["names"]
    if cfg["object"] not in names.values():
        raise ValueError(f'the model does not know "{cfg["object"]}", only: {", ".join(names.values())}')
    return cfg


def model_info(model):
    import yaml
    folder = os.path.join(HERE, "models", str(model))
    for file in ("metadata.yaml", "model.ncnn.param", "model.ncnn.bin"):
        if not os.path.exists(os.path.join(folder, file)):
            raise ValueError(f"{folder}/{file} is missing")
    with open(os.path.join(folder, "metadata.yaml")) as f:
        return yaml.safe_load(f)


def pieces(width, height, w, h, middle=0.5):
    """(x, y, width, height) of each part of the picture to look at: all of it, then full-size pieces
    across the middle, which overlap so that an object on a border is whole in one of them."""
    parts = [(0, 0, width, height)]
    if width > 1.3 * w:
        n = math.ceil((width - w) / (w * 0.85)) + 1
        y = round(min(max(middle * height - h / 2, 0), max(height - h, 0)))
        parts += [(round(i * (width - w) / (n - 1)), y, w, min(h, height)) for i in range(n)]
    return parts


def around(box, width, height, w, h):
    """The full-size piece around a box, or the whole picture when the object is too big for that."""
    left, top, right, bottom = box[1] * width, box[2] * height, box[3] * width, box[4] * height
    if width <= w or right - left > 0.6 * w or bottom - top > 0.6 * h:
        return 0, 0, width, height
    x = min(max((left + right - w) / 2, 0), width - w)
    return round(x), round(min(max((top + bottom - h) / 2, 0), max(height - h, 0))), w, min(h, height)


def merge(boxes):
    """Keeps the best box of each object. Boxes are (score, left, top, right, bottom)."""
    kept = []
    for b in sorted(boxes, reverse=True):
        size = (b[3] - b[1]) * (b[4] - b[2])
        for k in kept:
            w, h = min(b[3], k[3]) - max(b[1], k[1]), min(b[4], k[4]) - max(b[2], k[2])
            # Half of the smaller one: an object cut by the border of a piece counts as the same.
            if w > 0 and h > 0 and w * h > 0.5 * min(size, (k[3] - k[1]) * (k[4] - k[2])):
                break
        else:
            kept.append(b)
    return kept


class Detector:
    def __init__(self, cfg):
        import ncnn
        self.ncnn, self.cfg = ncnn, cfg
        info = model_info(cfg["model"])
        self.h, self.w = info["imgsz"]
        self.row = 4 + next(i for i, name in info["names"].items() if name == cfg["object"])
        self.net = ncnn.Net()
        # One core per piece. Cores that share a piece wait for each other all the time, which gets many
        # times slower as soon as the map and the camera need some of them.
        self.net.opt.num_threads = 1
        self.pool = ThreadPoolExecutor(int(cfg["threads"]))
        folder = os.path.join(HERE, "models", cfg["model"])
        if self.net.load_param(f"{folder}/model.ncnn.param") or self.net.load_model(f"{folder}/model.ncnn.bin"):
            raise RuntimeError(f"could not load {folder}")

    def look(self, picture, near=None):
        """[(score, left, top, right, bottom)], best first; the places are parts of 1 of the picture.
        With near, a box from the last look, it only looks around that."""
        height, width = picture.shape[:2]
        parts = ([around(near, width, height, self.w, self.h)] if near else
                 pieces(width, height, self.w, self.h, self.cfg["middle"]))
        scales = [min(self.w / w, self.h / h, 1) for _, _, w, h in parts]
        results = self.pool.map(self._run, [picture[y:y + h, x:x + w] for x, y, w, h in parts], scales)
        found = []
        for (x, y, _, _), scale, boxes in zip(parts, scales, results):
            for score, *box in boxes:
                left, top, right, bottom = (v / scale for v in box)
                found.append((score, max(x + left, 0) / width, max(y + top, 0) / height,
                              min(x + right, width) / width, min(y + bottom, height) / height))
        return merge(found)

    def _run(self, part, scale):
        import cv2
        import numpy as np
        if scale < 1:
            part = cv2.resize(part, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        full = np.full((self.h, self.w, 3), 114, np.uint8)
        full[:part.shape[0], :part.shape[1]] = part[:self.h, :self.w]
        planes = np.ascontiguousarray(full[..., ::-1].transpose(2, 0, 1), np.float32) / 255
        run = self.net.create_extractor()
        run.input("in0", self.ncnn.Mat(planes))
        out = np.array(run.extract("out0")[1])  # centre x, centre y, width, height, then a score per name
        out = out[:, out[self.row] >= self.cfg["maybe"]]
        return [(float(c[self.row]), float(c[0] - c[2] / 2), float(c[1] - c[3] / 2),
                 float(c[0] + c[2] / 2), float(c[1] + c[3] / 2)) for c in out.T]


class Sight:
    """What the last looks together say: nothing, maybe or found."""

    def __init__(self, cfg):
        self.cfg, self.last = cfg, []

    def add(self, boxes):
        self.last = (self.last + [boxes[0][0] if boxes else 0])[-3:]
        if boxes and sum(s >= self.cfg["sure"] for s in self.last) >= 2:
            state = "found"
        else:
            state = "maybe" if boxes else "nothing"
        return {"state": state, "angle": self.angle(boxes[0]) if boxes else None,
                "boxes": [[round(v, 4) for v in b] for b in boxes[:5]]}

    def angle(self, box):
        """Degrees from straight ahead of the camera; left is positive, like the lidar's angles."""
        aside = 1 - box[1] - box[3]  # -1 is the right edge, 1 the left edge
        return round(math.degrees(math.atan(aside * math.tan(math.radians(self.cfg["fov"] / 2)))), 1)


def small(jpeg):
    """A small JPEG for the web page, or None when the picture is damaged."""
    import cv2
    import numpy as np
    data = np.frombuffer(jpeg, np.uint8)
    picture = cv2.imdecode(data, cv2.IMREAD_REDUCED_COLOR_2)  # half size: much faster
    if picture is not None and picture.shape[1] < PAGE_WIDTH:
        picture = cv2.imdecode(data, cv2.IMREAD_COLOR)
    if picture is None:
        return None
    h, w = picture.shape[:2]
    if w > PAGE_WIDTH:
        picture = cv2.resize(picture, (PAGE_WIDTH, round(h * PAGE_WIDTH / w)), interpolation=cv2.INTER_AREA)
    return cv2.imencode(".jpg", picture, [cv2.IMWRITE_JPEG_QUALITY, PAGE_QUALITY])[1].tobytes()


def main():
    import cv2
    import numpy as np
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    cv2.setNumThreads(1)
    os.nice(10)  # the lidar, the map and the motors come first
    cfg = settings()
    detector, sight = Detector(cfg), Sight(cfg)
    rclpy.init()
    node = Node("detect")
    page = node.create_publisher(CompressedImage, "camera/small/compressed", qos_profile_sensor_data)
    result = node.create_publisher(String, "detections", 1)
    new, newest, camera = threading.Condition(), [None], [None]

    def on_picture(m):
        if result.get_subscription_count():
            with new:
                newest[0] = m.data
                new.notify()
        if page.get_subscription_count():
            jpeg = small(m.data)
            if jpeg:
                page.publish(CompressedImage(header=m.header, format="jpeg", data=array.array("B", jpeg)))

    def camera_on_off():  # the camera node only makes JPEGs while someone listens
        wanted = page.get_subscription_count() or result.get_subscription_count()
        if wanted and camera[0] is None:
            camera[0] = node.create_subscription(CompressedImage, "camera/image_raw/compressed", on_picture,
                                                 qos_profile_sensor_data)
        elif not wanted and camera[0] is not None:
            node.destroy_subscription(camera[0])
            camera[0] = None

    def look_loop():
        looks, busy, near, followed = 0, 0.0, None, 0
        while rclpy.ok():
            with new:
                if not new.wait_for(lambda: newest[0] is not None, 1):
                    sight.last, near = [], None  # switched off, or the camera stopped
                    continue
                jpeg, newest[0] = newest[0], None
            start = time.monotonic()
            picture = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            if picture is None:
                continue
            boxes = detector.look(picture, near)
            seen = sight.add(boxes)
            followed = followed + 1 if near else 0
            near = boxes[0] if boxes and followed < FOLLOW else None
            now = time.monotonic()
            seen["ms"] = round((now - start) * 1000)
            result.publish(String(data=json.dumps(seen)))
            looks, busy = looks + 1, busy + now - start
            if looks == 50:
                print(f"{looks} looks, {busy / looks * 1000:.0f} ms each", flush=True)
                looks, busy = 0, 0.0
            time.sleep(max(0, start + LOOK_TIME - time.monotonic()))

    def look():
        try:
            look_loop()
        except Exception:
            if rclpy.ok():
                sys.excepthook(*sys.exc_info())
                os._exit(1)  # the launch file starts it again

    node.create_timer(0.2, camera_on_off)
    looker = threading.Thread(target=look, daemon=True)
    looker.start()
    print(f'Ready to look for "{cfg["object"]}"', flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy._rclpy_pybind11.RCLError:
        if rclpy.ok():  # otherwise it was only switched off halfway through a picture
            raise
    looker.join(3)


def try_photo(path):
    import cv2
    detector = Detector(settings())
    picture = cv2.imread(path)
    if picture is None:
        sys.exit(f"Can't read {path}")
    height, width = picture.shape[:2]
    detector.look(picture)  # the first one is slower
    start = time.monotonic()
    for _ in range(5):
        boxes = detector.look(picture)
    print(f"{width}x{height}: {(time.monotonic() - start) / 5 * 1000:.0f} ms a look")
    for score, *box in boxes:
        left, top, right, bottom = (round(v * s) for v, s in zip(box, (width, height) * 2))
        print(f"{detector.cfg['object']} {score:.0%}, {right - left} pixels wide, "
              f"{Sight(detector.cfg).angle((score, *box))} degrees to the left")
        cv2.rectangle(picture, (left, top), (right, bottom), (0, 200, 255), 2)
    if not boxes:
        print(f"No {detector.cfg['object']} found")
    out = os.path.splitext(path)[0] + ".found.jpg"
    cv2.imwrite(out, picture)
    print("Saved", out)


if __name__ == "__main__":
    try_photo(sys.argv[1]) if len(sys.argv) > 1 else main()
