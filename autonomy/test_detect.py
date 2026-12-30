#!/usr/bin/env python3
"""Tests for detect.py; no ROS, camera or robot needed. The last ones need: pip install ncnn opencv-python-headless pyyaml"""
import importlib.util
import json
import os
import tempfile
import unittest

import detect

READY = all(importlib.util.find_spec(m) for m in ("ncnn", "cv2", "yaml"))


class Plan(unittest.TestCase):
    def test_pieces_cover_the_middle_at_full_size(self):
        for width, height in ((1640, 1232), (1296, 972), (2304, 1296)):
            whole, *parts = detect.pieces(width, height, 640, 480)
            self.assertEqual(whole, (0, 0, width, height))
            self.assertEqual((parts[0][0], parts[-1][0] + 640), (0, width))
            for a, b in zip(parts, parts[1:]):
                self.assertGreaterEqual(a[0] + 640 - b[0], 90)  # an object up to 90 pixels wide is whole in one
            for x, y, w, h in parts:
                self.assertEqual((y, w, h), ((height - 480) // 2, 640, 480))
        self.assertEqual(len(detect.pieces(640, 480, 640, 480)), 1)
        self.assertEqual(detect.pieces(1640, 1232, 640, 480, middle=1)[1][1], 752)  # stays in the picture

    def test_look_around_the_last_place(self):
        around = lambda *box: detect.around((0.5, *box), 1640, 1232, 640, 480)
        self.assertEqual(around(0.5, 0.5, 0.52, 0.6), (516, 438, 640, 480))
        self.assertEqual(around(0.0, 0.0, 0.02, 0.1), (0, 0, 640, 480))          # stays in the picture
        self.assertEqual(around(0.98, 0.9, 1.0, 1.0), (1000, 752, 640, 480))
        self.assertEqual(around(0.4, 0.2, 0.5, 0.8), (0, 0, 1640, 1232))         # too big for a piece
        self.assertEqual(detect.around((0.5, 0.5, 0.5, 0.6, 0.6), 640, 480, 640, 480), (0, 0, 640, 480))

    def test_merge_keeps_one_box_per_object(self):
        ball, cut, other = (0.9, 0.4, 0.4, 0.5, 0.5), (0.5, 0.4, 0.4, 0.44, 0.5), (0.3, 0.8, 0.4, 0.9, 0.5)
        self.assertEqual(detect.merge([other, cut, ball]), [ball, other])

    def test_found_needs_two_sure_looks(self):
        sight = detect.Sight(detect.DEFAULTS)
        sure, weak = [(0.8, 0.7, 0.5, 0.8, 0.6)], [(0.2, 0.1, 0.5, 0.2, 0.6)]
        states = [sight.add(b)["state"] for b in (sure, sure, weak, weak, [], sure, [], sure)]
        self.assertEqual(states, ["maybe", "found", "found", "maybe", "nothing", "maybe", "nothing", "found"])
        self.assertLess(sight.add(sure)["angle"], 0)     # on the right
        self.assertAlmostEqual(sight.add([(0.8, 0, 0, 0, 1)])["angle"], 31.1, 1)
        self.assertEqual(sight.add([(0.8, 0.4, 0, 0.6, 1)])["angle"], 0)


@unittest.skipUnless(READY, "needs ncnn, cv2 and yaml")
class Model(unittest.TestCase):
    def settings(self, text):
        with tempfile.NamedTemporaryFile("w", suffix=".json") as f:
            f.write(text)
            f.flush()
            return detect.settings(f.name)

    def test_settings(self):
        self.assertEqual(self.settings('{"pin": "1"}'), detect.DEFAULTS)
        self.assertEqual(self.settings('{"detect": {"object": "cup"}}')["object"], "cup")
        for wrong in ('{', '[]', '{"detect": 5}', '{"detect": {"object": "unicorn"}}', '{"detect": {"model": "x"}}',
                      '{"detect": {"maybe": 0.9}}', '{"detect": {"fov": "wide"}}', '{"detect": {"threads": 9}}'):
            with self.assertRaises(ValueError, msg=wrong):
                self.settings(wrong)

    def test_finds_a_small_drawn_ball(self):
        import cv2
        import numpy as np
        y, x = np.mgrid[0:1232, 0:1640].astype(np.float32)
        room = np.dstack([170 - y / 20, 175 - y / 20, 180 - y / 20])
        room[640:] = np.dstack([70 + y / 30, 90 + y / 30, 110 + y / 30])[640:]  # the floor
        cx, cy, r = 1300, 660, 22
        d = np.hypot(x - cx, y - cy)
        light = np.clip(1.1 - np.hypot(x - cx + 7, y - cy + 8) / (1.7 * r), 0.2, 1)[..., None]
        room = np.where((d < r)[..., None], np.array([30, 110, 245]) * light, room)
        jpeg = cv2.imencode(".jpg", room.astype(np.uint8))[1].tobytes()
        model = detect.Detector({**detect.DEFAULTS, "object": "sports ball"})
        picture = cv2.imdecode(np.frombuffer(jpeg, np.uint8), 1)
        boxes = model.look(picture)
        self.assertTrue(boxes)
        _, left, top, right, bottom = boxes[0]
        self.assertAlmostEqual((left + right) / 2 * 1640, cx, delta=6)
        self.assertAlmostEqual((top + bottom) / 2 * 1232, cy, delta=6)
        again = model.look(picture, boxes[0])
        self.assertAlmostEqual((again[0][1] + again[0][3]) / 2 * 1640, cx, delta=6)
        self.assertAlmostEqual((again[0][2] + again[0][4]) / 2 * 1232, cy, delta=6)
        page = cv2.imdecode(np.frombuffer(detect.small(jpeg), np.uint8), 1)
        self.assertEqual(page.shape[:2], (361, 480))
        self.assertIsNone(detect.small(b"broken"))


if __name__ == "__main__":
    unittest.main()
