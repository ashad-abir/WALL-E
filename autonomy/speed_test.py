#!/usr/bin/env python3
"""Temporary: shows where the time of one look goes on the Pi. Reads and changes nothing on the robot.
Takes under a minute: python3 speed_test.py"""
import os
import statistics
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import ncnn
import numpy as np

import detect


def timed(name, act, n=8):
    act()
    wall, cpu = [], time.process_time()
    for _ in range(n):
        start = time.perf_counter()
        act()
        wall.append((time.perf_counter() - start) * 1000)
    cpu = (time.process_time() - cpu) / n * 1000
    print(f"{name:44} median {statistics.median(wall):6.1f} ms   worst {max(wall):6.1f}   processor {cpu:6.1f}", flush=True)


def net(threads, **options):
    n = ncnn.Net()
    n.opt.num_threads = threads
    for key, value in options.items():
        setattr(n.opt, key, value)
    folder = os.path.join(detect.HERE, "models", "yolo26n")
    n.load_param(f"{folder}/model.ncnn.param")
    n.load_model(f"{folder}/model.ncnn.bin")
    return n


def run(n):
    e = n.create_extractor()
    e.input("in0", ncnn.Mat(planes))
    return np.array(e.extract("out0")[1])


def shell(command):
    print(f"$ {command}\n{subprocess.run(command, shell=True, capture_output=True, text=True).stdout.strip()}", flush=True)


shell("cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor | tr '\\n' ' '")
shell("grep -m1 Features /proc/cpuinfo; uptime; free -m | sed -n 2,3p; cat /sys/class/thermal/thermal_zone0/temp")
shell("top -b -n2 -d2 | awk '/^top/{n++} n==2' | head -20")
print("ncnn", ncnn.__version__, " cv2", cv2.__version__, " numpy", np.__version__, " cv2 threads", cv2.getNumThreads())
o = ncnn.Option()
print({k: getattr(o, k) for k in dir(o) if k.startswith("use_") and "vulkan" not in k})

rng = np.random.default_rng(0)
picture = cv2.resize(rng.integers(0, 255, (77, 103, 3), np.uint8), (1640, 1232), interpolation=cv2.INTER_CUBIC)
picture = cv2.add(picture, rng.integers(0, 8, picture.shape, np.uint8))
jpeg = cv2.imencode(".jpg", picture, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
part = picture[376:856, 500:1140]
planes = np.ascontiguousarray(part[..., ::-1].transpose(2, 0, 1), np.float32) / 255
print(f"JPEG {len(jpeg)} bytes")
timed("decode the big JPEG", lambda: cv2.imdecode(np.frombuffer(jpeg, np.uint8), 1))
timed("make the page's picture", lambda: detect.small(jpeg))
timed("encode the big JPEG (camera node's work)", lambda: cv2.imencode(".jpg", picture, [1, 85]))
timed("shrink the whole picture", lambda: cv2.resize(picture, (640, 481), interpolation=cv2.INTER_AREA))
timed("make the model's input", lambda: np.ascontiguousarray(part[..., ::-1].transpose(2, 0, 1), np.float32) / 255)
for threads in (1, 2, 3, 4):
    n = net(threads)
    timed(f"model, {threads} threads", lambda: run(n))
for key in ("use_fp16_arithmetic", "use_packing_layout", "use_winograd_convolution", "use_sgemm_convolution"):
    n = net(1, **{key: False})
    timed(f"model, 1 thread, {key} off", lambda: run(n), 4)
n = net(1)
for side in (2, 3, 4):
    with ThreadPoolExecutor(side) as pool:
        timed(f"4 pieces, {side} side by side", lambda: list(pool.map(run, [n] * 4)), 5)
os.nice(10)
timed("model, 1 thread, low priority", lambda: run(n))
look = detect.Detector(detect.DEFAULTS)
timed("one whole look", lambda: look.look(picture), 5)
