#!/usr/bin/env python3
"""Drive a tour of goals with Nav2 and check every goal against the TRUE position (simulation).

After each goal it records:
  - what Nav2 reported (SUCCEEDED / ABORTED / CANCELED / TIMEOUT)
  - where the robot really is (Gazebo) and where it thinks it is (map -> base_link from AMCL)
  - localization error = distance between the two, and the true distance to the goal
  - screenshots of RViz and Gazebo
Nav2's "succeeded" alone is not trusted (problem F-08 in docs/thesis_log.md).

  goal_tour.py --out results/run_x [--goals "x,y;x,y"] [--timeout 240]
Goals are in the learned-map frame. Defaults per world (ROSBOT_WORLD_NAME, set by rosbot.sh).

Real robot (no Gazebo):
  goal_tour.py --out results/run_x --marks maps/robot/marks.json
The goals are the tape marks recorded while mapping (scripts/robot_marks.py), then back to 'start'.
Before each goal it waits for Enter (so a person is ready at the emergency stop). After each goal
you measure where the robot's centre stopped relative to the tape cross (cm forward / left along
the cross's arms); that measurement is the true position.
"""
import argparse
import csv
import json
import math
import os
import re
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from screenshot import grab  # noqa: E402

WORLD = os.environ.get("ROSBOT_WORLD_NAME") or os.environ.get("WORLD", "lab")   # set by rosbot.sh, or WORLD=office
if "ROSBOT_SPAWN_X" not in os.environ and WORLD in ("lab", "office"):
    # not started from full_test.sh: ask rosbot.sh for this room's spawn point (else the "true" pose is shifted)
    _info = subprocess.run(["bash", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rosbot.sh"),
                            "worldinfo"], env={**os.environ, "WORLD": WORLD}, capture_output=True, text=True).stdout
    os.environ.update(re.findall(r"(ROSBOT_SPAWN_[XY])=([-\d.]+)", _info))
SPAWN = (float(os.environ.get("ROSBOT_SPAWN_X", 0)), float(os.environ.get("ROSBOT_SPAWN_Y", 0)))
TOURS = {  # (name, x, y) in the learned-map frame
    "lab": [("storage room", 0.5, 4.8), ("desk corner", 7.0, 4.4),
            ("aisle by the robot cell", 6.1, -0.6), ("back to start", 0.0, 0.0)],
    "office": [("meeting room", 5.8, 3.0), ("manager's office", 6.5, -3.25), ("back to start", 0.0, 0.0)],
    "husarion_world": [("point B", 9.0, -5.0), ("back to start", 0.0, 0.0)],
}
STATUS = {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED", GoalStatus.STATUS_ABORTED: "ABORTED",
          GoalStatus.STATUS_CANCELED: "CANCELED"}


def measured_pose(mark):
    """Real robot: true position = tape mark + the offset the person measures (in the mark's own axes)."""
    print(f"    Measure where the robot's CENTRE stopped relative to the tape cross '{mark['name']}':")
    while True:
        a = input("    forward_cm left_cm  (Enter = exactly on the cross, ? = not near the mark): ").strip()
        if a == "?":
            return None
        try:
            f, l = (0.0, 0.0) if not a else map(float, a.replace(",", " ").split())
            break
        except ValueError:
            print("    two numbers please, e.g.  12 -4   (12 cm ahead of the cross, 4 cm to its right)")
    c, s = math.cos(mark["yaw"]), math.sin(mark["yaw"])
    f, l = f / 100, l / 100
    return mark["x"] + c * f - s * l, mark["y"] + s * f + c * l, None


def true_pose():
    """Robot pose in the learned-map frame, from Gazebo (= world pose minus the spawn point)."""
    out = subprocess.run(["ign", "model", "-m", "rosbot", "-p"], capture_output=True, text=True, timeout=15).stdout
    # lines like "    [2.634920 7.532170 -0.000000]" (position, then roll pitch yaw); skips "Model: [332]"
    nums = [list(map(float, m.split())) for m in re.findall(r"^\s*\[([-\d.e+]+ [-\d.e+]+ [-\d.e+]+)\]\s*$", out, re.M)]
    if len(nums) < 2:
        return None
    x, y = nums[0][0], nums[0][1]
    yaw = nums[1][2]
    return x - SPAWN[0], y - SPAWN[1], yaw


class Tour(Node):
    def __init__(self):
        super().__init__("goal_tour")
        self.set_parameters([rclpy.parameter.Parameter(
            "use_sim_time", value=os.environ.get("USE_SIM_TIME", "true").lower() == "true")])
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")

    def spin_for(self, s):
        end = time.monotonic() + s
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def estimate(self):
        try:
            t = self.tf_buffer.lookup_transform("map", "base_link", Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def go(self, x, y, timeout, yaw=None):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        est = self.estimate()
        if yaw is None:
            yaw = math.atan2(y - est[1], x - est[0]) if est else 0.0
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        fut = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=15.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            return "REJECTED"
        res = handle.get_result_async()
        end = time.monotonic() + timeout
        while not res.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.2)
        if not res.done():
            cf = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cf, timeout_sec=5.0)
            return "TIMEOUT"
        return STATUS.get(res.result().status, f"STATUS_{res.result().status}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--goals", help='"x,y;x,y" in the map frame (default: the tour for this world)')
    ap.add_argument("--timeout", type=float, default=240.0, help="seconds per goal")
    ap.add_argument("--marks", help="real robot: tape marks file (goals = the marks, truth = your measurement)")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    marks = {}
    if args.marks:
        ml = json.load(open(args.marks))
        marks = {m["name"]: m for m in ml}
        if "start" not in marks or len(ml) < 2:
            raise SystemExit(f"{args.marks} needs a mark called 'start' and at least one other mark")
        goals = [(m["name"], m["x"], m["y"]) for m in ml if m["name"] != "start"] + \
                [("start", marks["start"]["x"], marks["start"]["y"])]
    else:
        goals = ([(f"goal {i + 1}", *map(float, g.split(","))) for i, g in enumerate(args.goals.split(";"))]
                 if args.goals else TOURS.get(WORLD, TOURS["lab"]))

    rclpy.init()
    node = Tour()
    print("Waiting for Nav2 ...", flush=True)
    node.nav.wait_for_server()
    node.spin_for(2.0)
    rows = []
    for i, (name, gx, gy) in enumerate(goals, 1):
        print(f"[{i}/{len(goals)}] {name} ({gx:.1f}, {gy:.1f}) ...", flush=True)
        if marks:
            a = input("    Emergency stop in reach? Enter = drive, s = skip this goal, q = end the tour: ").strip().lower()
            if a == "q":
                break
            if a == "s":
                continue
        t0 = time.monotonic()
        status = node.go(gx, gy, args.timeout, marks[name]["yaw"] if marks else None)
        dur = time.monotonic() - t0
        node.spin_for(2.0)  # let the robot and AMCL settle
        print(f"    Nav2: {status}", flush=True)
        est = node.estimate()
        tru = measured_pose(marks[name]) if marks else true_pose()
        row = dict(goal=i, name=name, goal_x=gx, goal_y=gy, nav2=status, seconds=round(dur, 1))
        if est and tru:
            row.update(est_x=round(est[0], 3), est_y=round(est[1], 3), true_x=round(tru[0], 3), true_y=round(tru[1], 3),
                       loc_error_m=round(math.hypot(est[0] - tru[0], est[1] - tru[1]), 3),
                       true_dist_to_goal_m=round(math.hypot(gx - tru[0], gy - tru[1]), 3))
            row["really_arrived"] = row["true_dist_to_goal_m"] <= 0.30
        if marks:
            row["truth"] = "tape mark + measured offset"
            grab("RViz", os.path.join(args.out, f"goal{i}_rviz.png"))
        else:
            # point Gazebo's view at the robot, so the screenshot shows where it REALLY is
            # (GZ_FOLLOW=0: leave the view alone, e.g. while record_video.py records a top-down view)
            if os.environ.get("GZ_FOLLOW", "1") != "0":
                subprocess.run(["ign", "service", "-s", "/gui/move_to", "--reqtype", "ignition.msgs.StringMsg",
                               "--reptype", "ignition.msgs.Boolean", "--timeout", "3000", "--req", 'data: "rosbot"'],
                               capture_output=True, timeout=10)
            node.spin_for(3.0)
            for title, tag in (("RViz", "rviz"), ('"Gazebo"', "gazebo")):
                grab(title.strip('"'), os.path.join(args.out, f"goal{i}_{tag}.png"))
        rows.append(row)
        print("    Nav2: {nav2:9s} true ({true_x:.2f}, {true_y:.2f})  estimate ({est_x:.2f}, {est_y:.2f})  "
              "localization error {loc_error_m:.2f} m  really arrived: {really_arrived}".format(**row)
              if "true_x" in row else f"    Nav2: {status} (no pose available)", flush=True)

    with open(os.path.join(args.out, "tour.json"), "w") as f:
        json.dump(rows, f, indent=1)
    with open(os.path.join(args.out, "tour.csv"), "w", newline="") as f:
        keys = []
        for r in rows:
            keys += [k for k in r if k not in keys]
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
