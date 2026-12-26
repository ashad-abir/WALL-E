#!/usr/bin/env python3
"""Republish /scan as /scan_filtered with blocked directions removed.

Sectors are in degrees in the lidar frame, as flat [start, end, start, end, ...] pairs;
a sector may wrap past 180. They are read from mask.json next to this file.

Calibrate: put the robot where nothing but the robot itself is within CAL_RANGE of the
lidar, then run `python3 scan_mask.py --calibrate` while the lidar is running.
"""
import json
import os
import sys
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def in_sector(deg, start, end):
    deg, start, end = deg % 360, start % 360, end % 360
    return start <= deg <= end if start <= end else deg >= start or deg <= end


MASK_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mask.json")
CAL_RANGE = 0.5   # metres: anything closer than this in most scans counts as the robot
CAL_SHARE = 0.8   # share of scans a beam must be blocked in
PAD = 3.0         # degrees added on each side of a blocked sector


def load_sectors():
    try:
        with open(MASK_FILE) as f:
            return [float(v) for v in json.load(f)["sectors"]]
    except FileNotFoundError:
        return [150.0, -85.0]  # first measurement, 2026-12-22


def blocked_sectors(scans):
    """Turn beams blocked in most scans into padded [start, end] degree sectors."""
    m = scans[0]
    n = len(m.ranges)
    hits = [0] * n
    for s in scans:
        for i, r in enumerate(s.ranges[:n]):
            hits[i] += 1 if (math.isfinite(r) and r < CAL_RANGE) else 0
    blocked = [h >= CAL_SHARE * len(scans) for h in hits]
    if all(blocked):
        raise SystemExit("every direction is blocked; move the robot into open space")
    start = blocked.index(False)  # walk the circle from an open beam so runs never wrap mid-list
    sectors, run = [], None
    for k in range(1, n + 1):
        i = (start + k) % n
        if blocked[i] and run is None:
            run = i
        elif not blocked[i] and run is not None:
            a = math.degrees(m.angle_min + run * m.angle_increment) - PAD
            b = math.degrees(m.angle_min + ((i - 1) % n) * m.angle_increment) + PAD
            sectors += [round(a, 1), round(b, 1)]
            run = None
    return sectors


def calibrate():
    rclpy.init()
    node = rclpy.create_node("scan_mask_calibrate")
    scans = []
    node.create_subscription(LaserScan, "scan", scans.append, qos_profile_sensor_data)
    end = node.get_clock().now().nanoseconds + 5e9
    while node.get_clock().now().nanoseconds < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if len(scans) < 10:
        raise SystemExit("no lidar scans on /scan; start the lidar first")
    sectors = blocked_sectors(scans)
    with open(MASK_FILE, "w") as f:
        json.dump({"sectors": sectors, "scans": len(scans)}, f)
    print(f"saved {len(sectors) // 2} blocked sectors to {MASK_FILE}: {sectors}")
    print("restart the SLAM launch to use them")


class ScanMask(Node):
    def __init__(self):
        super().__init__("scan_mask")
        # Measured 2026-12-22: robot parts at 0.15-0.42 m from 150 deg round the back to -85 deg.
        self.declare_parameter("sectors", load_sectors())
        self.pub = self.create_publisher(LaserScan, "scan_filtered", qos_profile_sensor_data)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.mask, self.key = [], None

    def on_scan(self, m):
        sectors = list(self.get_parameter("sectors").value)
        key = (m.angle_min, m.angle_increment, len(m.ranges), tuple(sectors))
        if key != self.key:  # rebuild only when the scan layout or the sectors change
            pairs = list(zip(sectors[0::2], sectors[1::2]))
            self.mask = [any(in_sector(math.degrees(m.angle_min + i * m.angle_increment), a, b)
                             for a, b in pairs) for i in range(len(m.ranges))]
            self.key = key
            self.get_logger().info(f"masking {sum(self.mask)} of {len(self.mask)} beams in {pairs}")
        m.ranges = [math.inf if hide else r for r, hide in zip(m.ranges, self.mask)]
        if m.intensities:
            m.intensities = [0.0 if hide else v for v, hide in zip(m.intensities, self.mask)]
        self.pub.publish(m)


def main():
    rclpy.init()
    rclpy.spin(ScanMask())


if __name__ == "__main__":
    assert in_sector(170, 150, -85) and in_sector(-90, 150, -85) and in_sector(-180, 150, -85)
    assert not in_sector(0, 150, -85) and not in_sector(-80, 150, -85) and not in_sector(149, 150, -85)
    calibrate() if "--calibrate" in sys.argv else main()
