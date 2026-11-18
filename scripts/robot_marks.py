#!/usr/bin/env python3
"""Tape marks on the floor = the "true position" on the real robot (there is no Gazebo to ask).

  robot_marks.py record [--file maps/robot/marks.json]
      Run while MAPPING. Drive the robot to a spot, stick a tape cross on the floor under the
      robot's centre, with one arm pointing the way the robot faces, type a name, press Enter.
      The robot's position in the map is saved for that mark. The first mark must be "start".
  robot_marks.py initpose [NAME] [--file ...]
      Run in NAVIGATION, with the robot standing on mark NAME (default "start"), facing along the
      tape arm. Tells AMCL where the robot is (instead of clicking '2D Pose Estimate' in RViz).
  robot_marks.py list [--file ...]

The map frame is the frame of the SLAM map that is being built, so marks recorded while mapping
are in exactly the frame of the saved map.
"""
import argparse
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

DEFAULT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "maps", "robot", "marks.json")


def load(path):
    return json.load(open(path)) if os.path.exists(path) else []


class Pose(Node):
    def __init__(self):
        super().__init__("robot_marks")
        self.set_parameters([rclpy.parameter.Parameter(
            "use_sim_time", value=os.environ.get("USE_SIM_TIME", "false").lower() == "true")])
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)

    def spin_for(self, s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def pose(self):
        """Average of a few readings of map -> base_link (the robot must stand still)."""
        xs, ys, ss, cs = [], [], [], []
        for _ in range(10):
            self.spin_for(0.2)
            try:
                t = self.buf.lookup_transform("map", "base_link", Time())
            except Exception:
                continue
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            xs.append(t.transform.translation.x); ys.append(t.transform.translation.y)
            ss.append(math.sin(yaw)); cs.append(math.cos(yaw))
        if not xs:
            return None
        n = len(xs)
        return sum(xs) / n, sum(ys) / n, math.atan2(sum(ss) / n, sum(cs) / n)

    def set_initial(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.05 ** 2     # tape mark: about 5 cm
        m.pose.covariance[35] = math.radians(5) ** 2                # and 5 degrees
        self.spin_for(1.0)                                          # let AMCL's subscription connect
        for _ in range(3):
            m.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(m)
            self.spin_for(0.5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["record", "initpose", "list"])
    ap.add_argument("name", nargs="?", default="start")
    ap.add_argument("--file", default=DEFAULT)
    a = ap.parse_args()
    path = os.path.abspath(a.file)
    marks = load(path)

    if a.cmd == "list":
        for m in marks:
            print(f"  {m['name']:20s} x={m['x']:7.3f}  y={m['y']:7.3f}  heading={math.degrees(m['yaw']):6.1f} deg")
        print(f"{len(marks)} marks in {path}")
        return

    rclpy.init()
    node = Pose()
    if a.cmd == "initpose":
        mk = next((m for m in marks if m["name"] == a.name), None)
        if mk is None:
            raise SystemExit(f"No mark '{a.name}' in {path}. Record it while mapping: robot_marks.py record")
        node.set_initial(mk["x"], mk["y"], mk["yaw"])
        print(f"Initial pose sent: robot on mark '{a.name}' ({mk['x']:.2f}, {mk['y']:.2f}), "
              f"heading {math.degrees(mk['yaw']):.0f} deg")
    else:
        if marks:
            print(f"{len(marks)} marks already in {path} (new ones are added; same name = replaced).")
        print("For every mark: stop the robot, stick a tape CROSS on the floor under the robot's centre,\n"
              "with one arm pointing the way the robot faces. Then type a name and press Enter.\n"
              "The FIRST mark must be 'start' (where the navigation test begins). Empty name = finish.\n")
        while True:
            try:
                name = input("Mark name (Enter = finish): ").strip()
            except EOFError:
                break
            if not name:
                break
            p = node.pose()
            if p is None:
                print("  No map -> base_link position yet (is SLAM running?). Not saved.")
                continue
            marks = [m for m in marks if m["name"] != name]
            marks.append(dict(name=name, x=round(p[0], 3), y=round(p[1], 3), yaw=round(p[2], 4)))
            os.makedirs(os.path.dirname(path), exist_ok=True)
            json.dump(marks, open(path, "w"), indent=1)
            print(f"  saved '{name}': x={p[0]:.2f} y={p[1]:.2f} heading={math.degrees(p[2]):.0f} deg "
                  f"({len(marks)} marks)")
        if not any(m["name"] == "start" for m in marks):
            print("WARNING: no mark called 'start' yet - the test needs one.")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
