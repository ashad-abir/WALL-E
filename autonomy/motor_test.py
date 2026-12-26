#!/usr/bin/env python3
"""Motor test page at http://<pi-ip>:8080: hold a button to run a track, 1 s at most per press. No lidar or ROS needed.

Needs the wall_e_crawler_usb sketch on the ESP32. Same PIN and safety stops as wall_e.py.
"""
import os
import threading

import wall_e

robot = wall_e.Robot(wall_e.load_config())
port = os.environ.get("WALLE_ESP_PORT", "/dev/ttyACM0")
threading.Thread(target=wall_e.serial_loop, args=(robot, port), daemon=True).start()
print(f"Motor test page on port 8080, PIN {robot.cfg['pin']}", flush=True)
wall_e.make_server(robot, page="motor_test.html").serve_forever()
