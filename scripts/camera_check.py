#!/usr/bin/env python3
"""Does the software know where the camera really is?  (run on the robot or the laptop, robot standing still)

A wrong camera position or tilt in the robot model smears the furniture map: the floor is seen as
obstacles a little in front of the robot, and walls are drawn several times next to each other.
This check measures both with things that are always there:

  1. Floor  : fits a plane to the camera's floor points (in base_link). The floor must be flat at
              z = 0. A slope forward = pitch error, a slope sideways = roll error, an offset = height error.
  2. Walls  : compares the camera's points at the laser's height with the laser scan. If the camera
              is placed right, they lie on top of each other. The best rotation between them = yaw error.

Stand the robot still, about 1-2 m in front of a flat wall, with open floor in front of it.

  python3 scripts/camera_check.py [--seconds 5]
Needs /camera/points (depth_obstacles.py) and /scan_filtered (the laser).
"""
import argparse
import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_ros import Buffer, TransformListener


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Collect(Node):
    def __init__(self):
        super().__init__("camera_check")
        if os.environ.get("USE_SIM_TIME", "false").lower() == "true":
            self.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.clouds, self.scans = [], []
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PointCloud2, "/camera/points", self.clouds.append, 5)
        self.create_subscription(LaserScan, "/scan_filtered", self.scans.append, qos_profile_sensor_data)


def fit_floor(p):
    """Robust plane z = a*x + b*y + c through the floor points (a few rounds of fit + reject)."""
    q = p[(p[:, 2] < 0.15) & (p[:, 0] > 0.3) & (p[:, 0] < 2.5)]
    if len(q) < 50:
        return None
    keep = np.ones(len(q), bool)
    for _ in range(5):
        A = np.c_[q[keep, 0], q[keep, 1], np.ones(keep.sum())]
        coef, *_ = np.linalg.lstsq(A, q[keep, 2], rcond=None)
        res = np.abs(q[:, 2] - np.c_[q[:, 0], q[:, 1], np.ones(len(q))] @ coef)
        keep = res < max(0.02, 2.5 * np.median(res[keep]))
        if keep.sum() < 50:
            return None
    return coef, int(keep.sum()), float(np.median(res[keep]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=5.0)
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=["x"] + ros_args)
    n = Collect()
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    if not n.clouds:
        raise SystemExit("No /camera/points: is depth_obstacles.py running (camera container)?")
    pts = np.vstack([np.frombuffer(c.data, np.float32).reshape(-1, 3) for c in n.clouds])
    print(f"{len(n.clouds)} camera clouds, {len(pts)} points, {len(n.scans)} laser scans\n")

    # ---- 1. floor
    f = fit_floor(pts)
    if f is None:
        print("FLOOR : too few floor points in front of the robot (0.3-2.5 m). Face open floor.")
    else:
        (a, b, c), cnt, spread = f
        pitch, roll = math.degrees(math.atan(a)), math.degrees(math.atan(b))
        bad = abs(pitch) > 1.5 or abs(roll) > 1.5 or abs(c) > 0.02
        print(f"FLOOR : {cnt} points, spread {spread * 100:.1f} cm")
        print(f"        height at the robot {c * 100:+.1f} cm (want 0), slope forward {pitch:+.1f} deg, sideways {roll:+.1f} deg")
        print(f"        floor 2 m ahead appears {(c + 2 * a) * 100:+.1f} cm high "
              f"(points above min_height 5 cm become obstacles)")
        if bad:
            print("        -> camera tilt/height in the robot model is OFF. Positive forward slope: the camera points\n"
                  "           more downward than the model thinks (increase its pitch in the model), negative: less.")
        else:
            print("        -> OK")

    # ---- 2. walls vs laser
    if not n.scans:
        print("\nWALLS : no /scan_filtered")
    else:
        s = n.scans[-1]
        try:
            tf = n.tf_buffer.lookup_transform("base_link", s.header.frame_id, Time())
        except Exception as e:
            raise SystemExit(f"\nWALLS : no TF base_link -> {s.header.frame_id}: {e}")
        r = np.array(s.ranges)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > s.range_min) & (r < min(s.range_max, 3.0))
        L = np.c_[r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok]), np.zeros(ok.sum())]
        t = tf.transform.translation
        L = L @ quat_to_rot(tf.transform.rotation).T + [t.x, t.y, t.z]
        lz = float(np.median(L[:, 2]))
        C = pts[(np.abs(pts[:, 2] - lz) < 0.04) & (np.hypot(pts[:, 0], pts[:, 1]) < 3.0)]
        if len(C) < 30 or len(L) < 30:
            print(f"\nWALLS : too few camera points at the laser height ({lz * 100:.0f} cm). Face a wall 1-2 m away.")
        else:
            def med_dist(yaw):
                cy, sy = math.cos(yaw), math.sin(yaw)
                P = C[:, :2] @ np.array([[cy, sy], [-sy, cy]])
                d = np.sqrt(((P[:, None, :] - L[None, :, :2]) ** 2).sum(-1)).min(1)
                return float(np.median(d))
            yaws = np.radians(np.arange(-10, 10.01, 0.25))
            ds = [med_dist(y) for y in yaws]
            best = int(np.argmin(ds))
            print(f"\nWALLS : {len(C)} camera points at the laser height ({lz * 100:.0f} cm)")
            print(f"        median gap camera -> laser: {ds[len(ds) // 2] * 100:.1f} cm as it is, "
                  f"{ds[best] * 100:.1f} cm if the camera were turned {math.degrees(yaws[best]):+.2f} deg")
            if ds[len(ds) // 2] > 0.05 or abs(math.degrees(yaws[best])) > 1.0:
                print("        -> camera position/yaw in the robot model is OFF: walls will be drawn twice / thick.")
            else:
                print("        -> OK: camera and laser see the walls in the same place")
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
