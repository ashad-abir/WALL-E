#!/usr/bin/env python3
"""Makes a models/ folder for detect.py from a YOLO model. Run it on a computer, not on the Pi:

pip install ultralytics
python3 export_model.py yolo26n.pt     the ready-made model, which knows 80 kinds of objects
python3 export_model.py best.pt ball   a model you trained yourself, saved as models/ball
"""
import os
import shutil
import sys

from ultralytics import YOLO

weights = sys.argv[1]
name = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(os.path.basename(weights))[0]
made = YOLO(weights).export(format="ncnn", imgsz=(480, 640), half=True)
to = os.path.join(os.path.dirname(os.path.abspath(__file__)), "models", name)
os.makedirs(to, exist_ok=True)
for file in ("metadata.yaml", "model.ncnn.param", "model.ncnn.bin"):
    shutil.copy(os.path.join(made, file), to)
print("Saved", to)
