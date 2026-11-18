#!/usr/bin/env python3
"""Autonomous frontier exploration for Phase 1 (map learning).

Reads the live SLAM map (/map), finds frontiers (known-free cells next to
unknown space), sends the robot to the best one with Nav2's NavigateToPose,
and repeats until no reachable frontier is left. Then it returns to the start
and (optionally) saves the map.

Usage: frontier_explorer.py [--save PATH_WITHOUT_EXT] [--min-frontier 0.5] [--goal-timeout 90]
"""
import argparse
import math
import os
import subprocess
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from scipy import ndimage
from tf2_ros import Buffer, TransformListener


class FrontierExplorer(Node):
    def __init__(self, args):
        super().__init__("frontier_explorer")
        # simulation clock by default; USE_SIM_TIME=false on the real robot
        self.set_parameters([rclpy.parameter.Parameter(
            "use_sim_time", value=os.environ.get("USE_SIM_TIME", "true").lower() == "true")])
        self.args = args
        self.map = None
        self.create_subscription(OccupancyGrid, "/map", self._on_map, 1)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.blacklist = []  # (x, y) goals that failed
        self.start_pose = None

    # ---------- inputs ----------
    def _on_map(self, msg):
        self.map = msg

    def robot_xy(self):
        try:
            t = self.tf_buffer.lookup_transform("map", "base_link", Time())
            return t.transform.translation.x, t.transform.translation.y
        except Exception:
            return None

    def slam_lag(self):
        """Age (sim s) of slam_toolbox's map->odom transform; None if not available."""
        try:
            t = self.tf_buffer.lookup_transform("map", "odom", Time())
        except Exception:
            return None
        return (self.get_clock().now() - Time.from_msg(t.header.stamp)).nanoseconds * 1e-9

    def wait_for_slam(self, max_lag=4.0, max_wait=180.0):
        """slam_toolbox can stall for a while under load. Goals sent meanwhile are
        planned on a stale pose (and Nav2 may even report them reached), so wait."""
        lag = self.slam_lag()
        if lag is not None and lag <= max_lag:
            return
        self.get_logger().warn(f"SLAM pose is stale ({lag if lag is None else round(lag, 1)} s), waiting ...")
        end = time.monotonic() + max_wait
        while time.monotonic() < end:
            self.spin_for(1.0)
            lag = self.slam_lag()
            if lag is not None and lag <= max_lag:
                self.get_logger().info("SLAM pose fresh again, continuing")
                return

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    # ---------- frontier detection ----------
    def find_frontiers(self):
        m = self.map
        info = m.info
        res = info.resolution
        grid = np.array(m.data, dtype=np.int16).reshape(info.height, info.width)
        free = grid == 0
        unknown = grid == -1
        occupied = grid > 50

        # free cells touching unknown space
        unk_nb = ndimage.binary_dilation(unknown, structure=np.ones((3, 3)))
        frontier = free & unk_nb
        # keep goals away from walls (robot radius + margin)
        clearance = int(math.ceil(0.35 / res))
        near_wall = ndimage.binary_dilation(occupied, iterations=clearance)
        frontier &= ~near_wall

        labels, n = ndimage.label(frontier, structure=np.ones((3, 3)))
        if n == 0:
            return []
        # distance from walls, used to pick the safest cell of each frontier
        dist_wall = ndimage.distance_transform_edt(~occupied)
        out = []
        min_cells = max(1, int(self.args.min_frontier / res))
        for idx in range(1, n + 1):
            rows, cols = np.nonzero(labels == idx)
            if len(rows) < min_cells:
                continue
            cr, cc = rows.mean(), cols.mean()
            # cell of the cluster closest to its centroid, weighted to stay off walls
            score = (rows - cr) ** 2 + (cols - cc) ** 2 - 4.0 * dist_wall[rows, cols]
            k = int(np.argmin(score))
            gx = info.origin.position.x + (cols[k] + 0.5) * res
            gy = info.origin.position.y + (rows[k] + 0.5) * res
            out.append((gx, gy, len(rows) * res))  # size in metres (approx length)
        return out

    def choose(self, frontiers, rxy):
        best, best_cost = None, float("inf")
        for gx, gy, size in frontiers:
            if any(math.hypot(gx - bx, gy - by) < 0.6 for bx, by in self.blacklist):
                continue
            d = math.hypot(gx - rxy[0], gy - rxy[1])
            if d < 0.4:  # already standing on it
                continue
            cost = d - 1.5 * min(size, 4.0)  # prefer near and large frontiers
            if cost < best_cost:
                best, best_cost = (gx, gy), cost
        return best

    # ---------- navigation ----------
    def go_to(self, x, y, yaw=None, timeout=90.0):
        rxy = self.robot_xy()
        if yaw is None and rxy is not None:
            yaw = math.atan2(y - rxy[1], x - rxy[0])
        yaw = yaw or 0.0
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        fut = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            return False
        res_fut = handle.get_result_async()
        start = time.monotonic()
        last_pos, last_move = self.robot_xy(), time.monotonic()
        while not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.2)
            now = time.monotonic()
            pos = self.robot_xy()
            if pos and last_pos and math.hypot(pos[0] - last_pos[0], pos[1] - last_pos[1]) > 0.2:
                last_pos, last_move = pos, now
            if now - start > timeout or now - last_move > 30.0:
                self.get_logger().warn("Goal taking too long / no progress, cancelling")
                cf = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cf, timeout_sec=5.0)
                return False
        return res_fut.result().status == GoalStatus.STATUS_SUCCEEDED

    # ---------- main loop ----------
    def run(self):
        log = self.get_logger()
        log.info("Waiting for Nav2 action server...")
        self.nav.wait_for_server()
        log.info("Waiting for /map and robot pose...")
        while self.map is None or self.robot_xy() is None:
            self.spin_for(0.5)
        self.start_pose = self.robot_xy()
        log.info(f"Start pose: ({self.start_pose[0]:.2f}, {self.start_pose[1]:.2f})")

        t0 = time.monotonic()
        visited, empty_rounds = 0, 0
        while rclpy.ok():
            self.spin_for(1.0)  # let the map update
            self.wait_for_slam()
            rxy = self.robot_xy()
            target = self.choose(self.find_frontiers(), rxy) if rxy else None
            if target is None:
                empty_rounds += 1
                if empty_rounds >= 3:
                    break
                log.info("No frontier found, re-checking...")
                self.spin_for(2.0)
                continue
            empty_rounds = 0
            # the same frontier again and again (e.g. goals that end instantly) -> give up on it
            self.recent = (getattr(self, "recent", []) + [target])[-3:]
            if len(self.recent) == 3 and all(math.hypot(t[0] - target[0], t[1] - target[1]) < 0.3 for t in self.recent):
                log.warn(f"  frontier ({target[0]:.2f}, {target[1]:.2f}) keeps coming back, blacklisting")
                self.blacklist.append(target)
                self.recent = []
                continue
            visited += 1
            log.info(f"[{visited}] Exploring frontier at ({target[0]:.2f}, {target[1]:.2f})")
            if not self.go_to(*target, timeout=self.args.goal_timeout):
                log.warn("  could not reach it, blacklisting")
                self.blacklist.append(target)

        mins = (time.monotonic() - t0) / 60
        log.info(f"Exploration complete: {visited} frontiers in {mins:.1f} min. Returning to start.")
        self.go_to(*self.start_pose, yaw=0.0, timeout=180)
        if self.args.save:
            self.spin_for(2.0)
            log.info(f"Saving map to {self.args.save}.yaml/.pgm")
            subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", self.args.save,
                            "--ros-args", "-p", f"use_sim_time:={os.environ.get('USE_SIM_TIME', 'true').lower()}"], check=False)
        log.info("Phase 1 done.")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--save", default="", help="map path without extension")
    p.add_argument("--min-frontier", type=float, default=0.5, help="min frontier length (m)")
    p.add_argument("--goal-timeout", type=float, default=90.0)
    args = p.parse_args()
    rclpy.init()
    node = FrontierExplorer(args)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
