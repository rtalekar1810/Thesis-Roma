#!/usr/bin/env python3
"""EKF localization on a known map: an alternative to AMCL (particle filter), for comparison.

State: robot pose (x, y, yaw) in the map frame + its 3x3 covariance P.
  PREDICT  with the wheel odometry (odom -> base_link from TF): the pose moves by the measured motion,
           and P grows with the distance driven and the angle turned.
  CORRECT  with the laser: the scan is matched to the map (search around the predicted pose for the
           pose where the scan points fall best onto the map's walls). The best-matching pose is a
           measurement z of the pose; a standard Kalman update combines it with the prediction.
           Bad matches (few scan points on walls, or too far from the prediction) are rejected.
Publishes map -> odom (like AMCL), /ekf_pose (PoseWithCovarianceStamped).
Start pose from /initialpose (RViz '2D Pose Estimate', rosbot.sh). Needs AMCL's tf_broadcast: false.

  ekf_localizer.py   (use_sim_time from USE_SIM_TIME, default true)
"""
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

# motion noise: std grows with distance driven / angle turned (like AMCL's alpha1..4)
A_TRANS, A_ROT_FROM_TRANS, A_ROT = 0.10, 0.05, 0.10
SIGMA_HIT = 0.05          # m, how close a scan point must be to a wall to count as a good fit
INLIER_DIST = 0.10        # m
MIN_INLIERS = 0.45        # fraction of scan points on walls needed to accept a match
N_BEAMS = 120             # scan points used for matching
CORRECT_EVERY_D, CORRECT_EVERY_A, CORRECT_EVERY_S = 0.05, 0.05, 1.0
GATE_CHI2 = 16.27         # 3 degrees of freedom, 99.9 %


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def tf_to_xyyaw(t):
    q = t.transform.rotation
    return (t.transform.translation.x, t.transform.translation.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


class EkfLocalizer(Node):
    def __init__(self):
        super().__init__("ekf_localizer")
        self.set_parameters([rclpy.parameter.Parameter(
            "use_sim_time", value=os.environ.get("USE_SIM_TIME", "true").lower() == "true")])
        self.buf = Buffer(cache_time=Duration(seconds=30))
        self.tl = TransformListener(self.buf, self)
        self.tfb = TransformBroadcaster(self)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/ekf_pose", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(LaserScan, "/scan_filtered", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.on_initial, 10)
        self.dist = None
        self.x = None                      # (x, y, yaw) in map
        self.P = np.diag([0.25, 0.25, 0.07])
        self.odom_prev = None              # odom -> base_link at the last step
        self.odom_at_corr = None
        self.t_corr = 0.0
        self.map_odom = None
        self.laser_in_base = None
        self.stats = dict(updates=0, rejected=0, ms=[])
        self.create_timer(0.05, self.publish_tf)
        self.create_timer(10.0, self.report)
        self.get_logger().info("EKF localizer: waiting for /map and an initial pose ...")

    # ------------------------------------------------------------------ inputs
    def on_map(self, m):
        g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        occ = g >= 65
        self.res = m.info.resolution
        self.ox, self.oy = m.info.origin.position.x, m.info.origin.position.y
        self.dist = np.minimum(distance_transform_edt(~occ) * self.res, 1.0).astype(np.float32)
        self.get_logger().info(f"map {m.info.width}x{m.info.height} @ {self.res:.3f} m, {occ.sum()} wall cells")

    def on_initial(self, m):
        p = m.pose.pose
        yaw = math.atan2(2 * (p.orientation.w * p.orientation.z + p.orientation.x * p.orientation.y),
                         1 - 2 * (p.orientation.y ** 2 + p.orientation.z ** 2))
        self.x = (p.position.x, p.position.y, yaw)
        c = m.pose.covariance
        self.P = np.diag([max(c[0], 0.01), max(c[7], 0.01), max(c[35], 0.005)])
        self.odom_prev = None
        self.get_logger().info(f"initial pose ({self.x[0]:.2f}, {self.x[1]:.2f}, {math.degrees(yaw):.0f} deg)")

    def odom_pose(self, stamp):
        try:
            return tf_to_xyyaw(self.buf.lookup_transform("odom", "base_link", stamp, Duration(seconds=0.1)))
        except Exception:
            try:
                return tf_to_xyyaw(self.buf.lookup_transform("odom", "base_link", Time()))
            except Exception:
                return None

    # ------------------------------------------------------------------ EKF
    def predict(self, odom_now):
        if self.odom_prev is None:
            self.odom_prev = odom_now
            self.odom_at_corr = odom_now
            return
        d = compose(inverse(self.odom_prev), odom_now)        # motion in the robot's own frame
        self.odom_prev = odom_now
        dx, dy, dth = d
        x, y, th = self.x
        c, s = math.cos(th), math.sin(th)
        self.x = (x + c * dx - s * dy, y + s * dx + c * dy, wrap(th + dth))
        F = np.array([[1, 0, -s * dx - c * dy], [0, 1, c * dx - s * dy], [0, 0, 1]])
        dist = math.hypot(dx, dy)
        st = A_TRANS * dist + 0.002
        sr = A_ROT * abs(dth) + A_ROT_FROM_TRANS * dist + 0.002
        G = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])        # robot-frame noise -> map frame
        Q = G @ np.diag([st ** 2, st ** 2, sr ** 2]) @ G.T
        self.P = F @ self.P @ F.T + Q

    def score(self, pts, poses):
        """mean fit of the scan points for each candidate pose (K,3) -> (K,), plus inlier fraction"""
        c, s = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
        mx = poses[:, 0:1] + c * pts[None, :, 0] - s * pts[None, :, 1]
        my = poses[:, 1:2] + s * pts[None, :, 0] + c * pts[None, :, 1]
        i = ((my - self.oy) / self.res).astype(np.int32)
        j = ((mx - self.ox) / self.res).astype(np.int32)
        h, w = self.dist.shape
        ok = (i >= 0) & (i < h) & (j >= 0) & (j < w)
        d = np.where(ok, self.dist[np.clip(i, 0, h - 1), np.clip(j, 0, w - 1)], 1.0)
        return np.exp(-d ** 2 / (2 * SIGMA_HIT ** 2)).mean(axis=1), (d < INLIER_DIST).mean(axis=1)

    def match(self, pts):
        """search around the predicted pose (window from P), coarse then fine"""
        sx = float(np.clip(3 * math.sqrt(self.P[0, 0]), 0.10, 0.50))
        sy = float(np.clip(3 * math.sqrt(self.P[1, 1]), 0.10, 0.50))
        sa = float(np.clip(3 * math.sqrt(self.P[2, 2]), 0.05, 0.35))
        best = np.array(self.x)
        for step_xy, step_a, wx, wy, wa in ((0.05, 0.025, sx, sy, sa), (0.0125, 0.006, 0.05, 0.05, 0.025)):
            gx = np.arange(-wx, wx + 1e-9, step_xy)
            gy = np.arange(-wy, wy + 1e-9, step_xy)
            ga = np.arange(-wa, wa + 1e-9, step_a)
            X, Y, A = np.meshgrid(gx, gy, ga, indexing="ij")
            cand = np.stack([X.ravel() + best[0], Y.ravel() + best[1], A.ravel() + best[2]], axis=1)
            sc, inl = self.score(pts, cand)
            k = int(np.argmax(sc))
            best, best_inl = cand[k], inl[k]
        return best, float(best_inl)

    def correct(self, pts):
        t0 = time.monotonic()
        z, inl = self.match(pts)
        self.stats["ms"].append((time.monotonic() - t0) * 1000)
        if inl < MIN_INLIERS:
            self.stats["rejected"] += 1
            return
        r = 0.02 / inl                                            # worse fit -> less trust
        R = np.diag([r ** 2, r ** 2, (0.6 * r) ** 2])
        v = np.array([z[0] - self.x[0], z[1] - self.x[1], wrap(z[2] - self.x[2])])
        S = self.P + R
        if float(v @ np.linalg.solve(S, v)) > GATE_CHI2 and self.stats["updates"] > 3:
            self.stats["rejected"] += 1
            return
        K = self.P @ np.linalg.inv(S)
        dx = K @ v
        self.x = (self.x[0] + dx[0], self.x[1] + dx[1], wrap(self.x[2] + dx[2]))
        self.P = (np.eye(3) - K) @ self.P
        self.P = (self.P + self.P.T) / 2
        self.stats["updates"] += 1

    def on_scan(self, scan):
        if self.dist is None or self.x is None:
            return
        stamp = Time.from_msg(scan.header.stamp)
        odom = self.odom_pose(stamp)
        if odom is None:
            return
        if self.laser_in_base is None:
            try:
                self.laser_in_base = tf_to_xyyaw(self.buf.lookup_transform("base_link", scan.header.frame_id, Time()))
            except Exception:
                return
        self.predict(odom)
        # correct only after some motion (or every second while standing), like AMCL's update_min_d/a
        moved = compose(inverse(self.odom_at_corr), odom)
        now = self.get_clock().now().nanoseconds * 1e-9
        if (math.hypot(moved[0], moved[1]) > CORRECT_EVERY_D or abs(moved[2]) > CORRECT_EVERY_A
                or now - self.t_corr > CORRECT_EVERY_S):
            r = np.asarray(scan.ranges, dtype=np.float32)
            a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
            ok = np.isfinite(r) & (r > max(scan.range_min, 0.15)) & (r < min(scan.range_max, 10.0))
            idx = np.flatnonzero(ok)
            if len(idx) >= 30:
                idx = idx[np.linspace(0, len(idx) - 1, min(N_BEAMS, len(idx))).astype(int)]
                lx, ly, lth = self.laser_in_base
                px = r[idx] * np.cos(a[idx] + lth)
                py = r[idx] * np.sin(a[idx] + lth)
                pts = np.stack([lx + px, ly + py], axis=1)
                self.correct(pts)
            self.odom_at_corr = odom
            self.t_corr = now
        self.map_odom = compose(self.x, inverse(odom))             # map -> odom = map->base * (odom->base)^-1
        self.publish_pose(scan.header.stamp)

    # ------------------------------------------------------------------ outputs
    def publish_tf(self):
        if self.map_odom is None:
            return
        t = TransformStamped()
        t.header.stamp = (self.get_clock().now() + Duration(seconds=0.2)).to_msg()   # like AMCL's transform_tolerance
        t.header.frame_id, t.child_frame_id = "map", "odom"
        t.transform.translation.x, t.transform.translation.y = self.map_odom[0], self.map_odom[1]
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.map_odom[2] / 2), math.cos(self.map_odom[2] / 2)
        self.tfb.sendTransform(t)

    def publish_pose(self, stamp):
        m = PoseWithCovarianceStamped()
        m.header.stamp, m.header.frame_id = stamp, "map"
        m.pose.pose.position.x, m.pose.pose.position.y = self.x[0], self.x[1]
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(self.x[2] / 2), math.cos(self.x[2] / 2)
        cov = [0.0] * 36
        cov[0], cov[1], cov[6], cov[7] = self.P[0, 0], self.P[0, 1], self.P[1, 0], self.P[1, 1]
        cov[5], cov[30], cov[35] = self.P[0, 2], self.P[2, 0], self.P[2, 2]
        m.pose.covariance = cov
        self.pose_pub.publish(m)

    def report(self):
        if self.x is None:
            return
        ms = self.stats["ms"]
        self.get_logger().info(
            f"pose ({self.x[0]:.2f}, {self.x[1]:.2f}, {math.degrees(self.x[2]):.0f} deg)  "
            f"std {math.sqrt(self.P[0, 0]):.3f}/{math.sqrt(self.P[1, 1]):.3f} m {math.degrees(math.sqrt(self.P[2, 2])):.1f} deg  "
            f"corrections {self.stats['updates']} rejected {self.stats['rejected']}  "
            f"match {np.mean(ms) if ms else 0:.0f} ms")
        self.stats["ms"] = []


def main():
    rclpy.init()
    n = EkfLocalizer()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
