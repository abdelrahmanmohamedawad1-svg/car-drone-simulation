#!/usr/bin/env python3
"""Capture LiDAR scans + D435i colour/depth images at several poses in the apartment.

Run while the apartment world is playing with the robot spawned (see ../../apartment_env/README.md):
    python3 presentation/capture_sensors.py
Writes presentation/data/<pose>.json (pose + scan) and <pose>_rgb.npy / <pose>_depth.npy.
The robot is teleported to each pose with the world's set_pose service.
"""
import json
import math
import subprocess
import time
from pathlib import Path

import numpy as np
from gz.msgs10.image_pb2 import Image
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.msgs10.odometry_pb2 import Odometry
from gz.transport13 import Node

OUT = Path(__file__).resolve().parent / "data"
WORLD = "apartment"
POSES = {                      # name: (x, y, yaw_deg)
    "living_room": (1.2, 3.3, 0),
    "corridor_boxes": (4.6, 5.2, 0),
    "kitchen": (8.0, 1.5, 45),
}

latest = {}


def cb(key):
    def f(m):
        latest[key] = m
    return f


def set_pose(x, y, yaw):
    qz, qw = math.sin(math.radians(yaw) / 2), math.cos(math.radians(yaw) / 2)
    req = (f'name: "car_drone", position: {{x: {x}, y: {y}, z: 0.13}}, '
           f'orientation: {{x: 0, y: 0, z: {qz}, w: {qw}}}')
    subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/set_pose", "--reqtype", "gz.msgs.Pose",
                    "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", req],
                   check=True, capture_output=True)


def wait_fresh(keys, after_sim_t, timeout=60):
    """Wait until every topic has a message stamped after after_sim_t."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        ok = True
        for k in keys:
            m = latest.get(k)
            if m is None or m.header.stamp.sec + m.header.stamp.nsec * 1e-9 <= after_sim_t:
                ok = False
        if ok:
            return True
        time.sleep(0.1)
    return False


def sim_now():
    m = latest.get("odom")
    return m.header.stamp.sec + m.header.stamp.nsec * 1e-9 if m else 0.0


def main():
    OUT.mkdir(exist_ok=True)
    node = Node()
    node.subscribe(LaserScan, "/car_drone/lidar/scan", cb("scan"))
    node.subscribe(Image, "/car_drone/d435i/image", cb("rgb"))
    node.subscribe(Image, "/car_drone/d435i/depth_image", cb("depth"))
    node.subscribe(Odometry, "/car_drone/odometry", cb("odom"))
    t0 = time.monotonic()
    while "odom" not in latest and time.monotonic() - t0 < 10:
        time.sleep(0.1)
    if "odom" not in latest:
        raise SystemExit("No /car_drone/odometry - is the apartment world playing with the robot spawned?")
    for name, (x, y, yaw) in POSES.items():
        print(f"{name}: teleport to ({x}, {y}), yaw {yaw} deg", flush=True)
        set_pose(x, y, yaw)
        time.sleep(0.5)
        t_set = sim_now() + 0.5          # let it settle 0.5 sim-s, then take fresh data
        if not wait_fresh(["scan", "rgb", "depth", "odom"], t_set):
            raise SystemExit(f"Timed out waiting for sensor data at {name}")
        s, o = latest["scan"], latest["odom"]
        q = o.pose.orientation
        rec = {"name": name, "x": o.pose.position.x, "y": o.pose.position.y,
               "yaw": math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
               "angle_min": s.angle_min, "angle_step": s.angle_step,
               "range_min": s.range_min, "range_max": s.range_max, "ranges": list(s.ranges)}
        (OUT / f"{name}.json").write_text(json.dumps(rec))
        rgb, dep = latest["rgb"], latest["depth"]
        np.save(OUT / f"{name}_rgb.npy",
                np.frombuffer(rgb.data, np.uint8).reshape(rgb.height, rgb.width, 3))
        np.save(OUT / f"{name}_depth.npy",
                np.frombuffer(dep.data, np.float32).reshape(dep.height, dep.width))
        print(f"   saved: pose ({rec['x']:.2f}, {rec['y']:.2f}, {math.degrees(rec['yaw']):.0f} deg), "
              f"{len(rec['ranges'])} LiDAR beams, {rgb.width}x{rgb.height} images", flush=True)
    set_pose(*POSES["living_room"])
    print("Done. Back at the living-room start pose.")


if __name__ == "__main__":
    main()
