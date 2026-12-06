#!/usr/bin/env python3
"""Log the localization error continuously (simulation): once per second, the robot's estimate
(TF map -> base_link, from AMCL or the EKF) against its TRUE pose from Gazebo.

  loc_error_logger.py --out results/run/loc_error.csv [--world office] [--stop-file results/run/.running]
Columns: t_s, true_x, true_y, true_yaw, est_x, est_y, est_yaw, err_m, yaw_err_deg
"""
import argparse
import csv
import math
import os
import re
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))


def spawn(world):
    out = subprocess.run(["bash", os.path.join(HERE, "..", "rosbot.sh"), "worldinfo"],
                         env={**os.environ, "WORLD": world}, capture_output=True, text=True).stdout
    d = dict(re.findall(r"(ROSBOT_SPAWN_[XY])=([-\d.]+)", out))
    return float(d.get("ROSBOT_SPAWN_X", 0)), float(d.get("ROSBOT_SPAWN_Y", 0))


def true_pose(sx, sy):
    out = subprocess.run(["ign", "model", "-m", "rosbot", "-p"], capture_output=True, text=True, timeout=10).stdout
    nums = [list(map(float, m.split())) for m in re.findall(r"^\s*\[([-\d.e+]+ [-\d.e+]+ [-\d.e+]+)\]\s*$", out, re.M)]
    return (nums[0][0] - sx, nums[0][1] - sy, nums[1][2]) if len(nums) >= 2 else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--world", default=os.environ.get("WORLD", "office"))
    ap.add_argument("--stop-file", help="log while this file exists")
    ap.add_argument("--seconds", type=float, default=1e9)
    a = ap.parse_args()
    sx, sy = spawn(a.world)
    rclpy.init()
    n = Node("loc_error_logger")
    n.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    buf = Buffer()
    TransformListener(buf, n)
    t0 = time.monotonic()
    with open(a.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "true_x", "true_y", "true_yaw", "est_x", "est_y", "est_yaw", "err_m", "yaw_err_deg"])
        while time.monotonic() - t0 < a.seconds and (a.stop_file is None or os.path.exists(a.stop_file)):
            end = time.monotonic() + 1.0
            while time.monotonic() < end:
                rclpy.spin_once(n, timeout_sec=0.05)
            try:
                t = buf.lookup_transform("map", "base_link", Time())
            except Exception:
                continue
            tru = true_pose(sx, sy)
            if tru is None:
                continue
            q = t.transform.rotation
            est = (t.transform.translation.x, t.transform.translation.y,
                   math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            yaw_err = math.degrees((est[2] - tru[2] + math.pi) % (2 * math.pi) - math.pi)
            w.writerow([round(time.monotonic() - t0, 1), *[round(v, 3) for v in tru], *[round(v, 3) for v in est],
                        round(math.hypot(est[0] - tru[0], est[1] - tru[1]), 3), round(yaw_err, 1)])
            f.flush()
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
