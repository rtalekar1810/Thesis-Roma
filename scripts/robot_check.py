#!/usr/bin/env python3
"""Pre-flight check: is all the data the robot needs actually arriving?  (TARGET=robot ./rosbot.sh check)

Listens for a few seconds and reports PASS / WARN / FAIL for:
  laser        /scan_filtered        rate, number of valid ranges
  odometry     /odometry/filtered    rate
  TF           odom -> base_link (wheel odometry), map -> odom (SLAM / AMCL: localized?)
  camera       /camera/obstacles, /camera/points (small clouds from depth_obstacles.py), and
               base_link -> the depth camera frame (read from /realsense/d435/depth/camera_info;
               the RealSense driver and its position come from the robot's Husarion stack)
  clocks       age of each message on arrival. On the real robot the laptop and the Jetson have
               separate clocks; if they differ by more than ~0.2 s, TF lookups between them fail.
  Nav2         lifecycle state of bt_navigator / amcl

Raw depth images are deliberately NOT subscribed: they would pull ~9 MB/s over Wi-Fi.
Works in the simulation too (USE_SIM_TIME=true, the default there).

  python3 robot_check.py [--camera] [--seconds 6]
"""
import argparse
import math
import os
import statistics
import time

import rclpy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, LaserScan, PointCloud2
from tf2_ros import Buffer, TransformListener

GREEN, YELLOW, RED, END = "\033[32m", "\033[33m", "\033[31m", "\033[0m"


class Check(Node):
    def __init__(self, camera):
        super().__init__("robot_check")
        self.set_parameters([rclpy.parameter.Parameter(
            "use_sim_time", value=os.environ.get("USE_SIM_TIME", "true").lower() == "true")])
        self.stats = {}  # topic -> list of (arrival wall time, message age in s)
        self.extra = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.sub("/scan_filtered", LaserScan, qos_profile_sensor_data)
        self.sub("/odometry/filtered", Odometry, 10)
        if camera:
            self.sub("/camera/obstacles", PointCloud2, 5)
            self.sub("/camera/points", PointCloud2, 5)
            self.cam_frame = None  # small message (no image), safe over Wi-Fi
            self.create_subscription(CameraInfo, "/realsense/d435/depth/camera_info",
                                     lambda m: setattr(self, "cam_frame", m.header.frame_id), qos_profile_sensor_data)

    def sub(self, topic, mtype, qos):
        self.stats[topic] = []

        def cb(msg):
            age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-9
            self.stats[topic].append((time.monotonic(), age))
            if isinstance(msg, LaserScan):
                valid = sum(1 for r in msg.ranges if msg.range_min < r < msg.range_max)
                self.extra[topic] = f"{valid}/{len(msg.ranges)} valid ranges, frame {msg.header.frame_id}"
            elif isinstance(msg, PointCloud2):
                self.extra[topic] = f"{msg.width * msg.height} points, frame {msg.header.frame_id}"
        self.create_subscription(mtype, topic, cb, qos)

    def lifecycle(self, name):
        cli = self.create_client(GetState, f"/{name}/get_state")
        if not cli.wait_for_service(timeout_sec=2.0):
            return None
        fut = cli.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        return fut.result().current_state.label if fut.result() else None

    def tf(self, parent, child):
        try:
            t = self.tf_buffer.lookup_transform(parent, child, Time())
        except Exception:
            return None
        return t.transform


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", action="store_true", help="also check the camera clouds and camera TF")
    ap.add_argument("--seconds", type=float, default=6.0)
    args = ap.parse_args()
    rclpy.init()
    node = Check(args.camera)
    print(f"Listening for {args.seconds:.0f} s (clock: {'simulation' if node.get_parameter('use_sim_time').value else 'real'}) ...")
    end = time.monotonic() + args.seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)

    rows = []  # (status, item, detail)

    def add(status, item, detail):
        rows.append((status, item, detail))

    expected = {"/scan_filtered": 5.0, "/odometry/filtered": 10.0, "/camera/obstacles": 3.0, "/camera/points": 3.0}
    ages = []
    for topic, recs in node.stats.items():
        if not recs:
            add("FAIL", topic, "no messages")
            continue
        span = recs[-1][0] - recs[0][0]
        rate = (len(recs) - 1) / span if span > 0 else 0.0
        med_age = statistics.median(a for _, a in recs)
        ages.append(med_age)
        status = "PASS" if rate >= expected[topic] else "WARN"
        add(status, topic, f"{rate:.1f} Hz (want >= {expected[topic]:.0f}), age {med_age:+.2f} s; {node.extra.get(topic, '')}")

    if ages:
        worst = max(ages, key=abs)
        if abs(worst) <= 0.25:
            add("PASS", "clocks", f"messages arrive {worst:+.2f} s old: laptop and robot clocks agree")
        elif abs(worst) <= 1.0:
            add("WARN", "clocks", f"messages arrive {worst:+.2f} s old: slow Wi-Fi or clocks slightly apart")
        else:
            add("FAIL", "clocks", f"messages arrive {worst:+.2f} s old: laptop and robot clocks differ. "
                "Sync them (e.g. chrony/NTP on both, or 'sudo date -s' on the Jetson) before driving")

    t = node.tf("odom", "base_link")
    add("PASS" if t else "FAIL", "TF odom -> base_link",
        f"robot at ({t.translation.x:.2f}, {t.translation.y:.2f}) in odom" if t else "missing: robot driver / EKF not running")
    t = node.tf("map", "odom")
    add("PASS" if t else "WARN", "TF map -> odom",
        "present (SLAM or AMCL is localizing)" if t else "missing: start SLAM, or set '2D Pose Estimate' in RViz for AMCL")
    if args.camera:
        cam_frame = node.cam_frame or "camera_depth_optical_frame"
        if node.cam_frame is None:
            add("FAIL", "RealSense camera_info", "no /realsense/d435/depth/camera_info: RealSense driver not running?")
        t = node.tf("base_link", cam_frame)
        if t:
            q = t.rotation
            # optical frame: z forward. Its forward axis in base_link = third column of R.
            fx = 2 * (q.x * q.z + q.w * q.y)
            fz = 1 - 2 * (q.x * q.x + q.y * q.y)
            tilt = math.degrees(math.atan2(-fz, fx))
            add("PASS", f"TF base_link -> {cam_frame}",
                f"camera at x={t.translation.x:.2f} y={t.translation.y:.2f} z={t.translation.z:.2f} m, "
                f"looking {tilt:.0f} deg down (compare with your measurement)")
        else:
            add("FAIL", f"TF base_link -> {cam_frame}", "missing: the robot model in the Husarion stack does not place the camera")

    for name in ("bt_navigator", "amcl"):
        state = node.lifecycle(name)
        if state is None:
            add("WARN" if name == "amcl" else "FAIL", f"Nav2 {name}",
                "not found" + (" (normal while mapping with SLAM)" if name == "amcl" else ""))
        else:
            add("PASS" if state == "active" else "WARN", f"Nav2 {name}", state)

    colour = {"PASS": GREEN, "WARN": YELLOW, "FAIL": RED}
    print()
    for status, item, detail in rows:
        print(f"  {colour[status]}{status:4}{END}  {item:26} {detail}")
    fails = sum(1 for r in rows if r[0] == "FAIL")
    warns = sum(1 for r in rows if r[0] == "WARN")
    print(f"\n{fails} FAIL, {warns} WARN. " + ("Ready." if not fails else "Fix the FAIL lines before driving."))
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(1 if fails else 0)


if __name__ == "__main__":
    main()
