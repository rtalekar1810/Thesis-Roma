#!/usr/bin/env python3
"""Hybrid localization: the precise EKF (ekf_localizer.py) for tracking, AMCL's particle filter as a second
opinion, and an integrity monitor that decides which one to trust.

Why: the EKF is about twice as precise as AMCL when it knows where it starts, but it keeps ONE Gaussian
and searches only +-0.5 m around it, so after a wrong start it stays lost without noticing (thesis Step 4.48,
F-36). AMCL keeps many hypotheses (particles) and recovers. AMCL keeps running anyway (tf_broadcast: false),
so its estimate /amcl_pose is available for free.

The monitor (every scan correction, about once per 5 cm or 1 s):
  1. EKF fit: inlier fraction f_ekf of the scan at the EKF pose (share of points < 10 cm from a mapped wall).
  2. Second opinions: AMCL's pose (/amcl_pose) and, if orb_relocalizer.py runs, the camera's ORB pose
     (/orb_pose). Each is brought to the current time with odometry, then refined with the same scan
     matcher in a +-0.3 m window; inlier fraction f at the refined pose.
  3. The two are competing hypotheses for the same scan. If they disagree by more than D_SWITCH and the
     other hypothesis explains the scan clearly better (f - f_ekf >= MARGIN) for N_CONFIRM checks in a
     row, the EKF is re-initialised at the refined AMCL pose with a fresh covariance ("relocalisation").
     This is a likelihood-ratio test between two hypotheses, made robust by asking for several checks in a row.
  4. Health: OK when f_ekf >= 0.6; SUSPECT when lower or while a switch is being confirmed;
     LOST when f_ekf < 0.45 for 10 checks in a row. Published on /localization_health (std_msgs/String,
     JSON) so that a navigation layer could stop instead of reporting a wrong "goal reached".
Publishes map -> odom and /ekf_pose like the EKF. Needs AMCL with tf_broadcast: false (rosbot.sh does that).

  hybrid_localizer.py   (use_sim_time from USE_SIM_TIME, default true)
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.time import Time
from std_msgs.msg import String

from ekf_localizer import EkfLocalizer, compose, inverse, wrap

D_SWITCH = 0.30          # m: hypotheses closer than this are "the same place"
MARGIN = 0.15            # AMCL hypothesis must explain this much more of the scan
N_CONFIRM = 3            # ... in this many checks in a row
F_OK, F_LOST, N_LOST = 0.60, 0.45, 10
REFINE_XY, REFINE_A = 0.30, 0.20
MAX_AGE = dict(amcl=5.0, orb=15.0)   # s: how long a hypothesis is used (odometry carries it forward)


class HybridLocalizer(EkfLocalizer):
    def __init__(self):
        super().__init__()
        self.hyp = {}                      # source -> (map -> odom implied by its last estimate, receive time)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", lambda m: self.on_hyp("amcl", m), 10)
        self.create_subscription(PoseWithCovarianceStamped, "/orb_pose", lambda m: self.on_hyp("orb", m), 10)
        self.health_pub = self.create_publisher(String, "/localization_health", 10)
        self.confirm = {}
        self.low = 0
        self.state = "OK"
        self.last = {}
        self.events = []
        self.get_logger().info("hybrid: EKF tracking + AMCL second opinion + integrity monitor")

    def on_initial(self, m):
        super().on_initial(m)
        self.hyp = {}                      # AMCL also restarts from this pose; forget old estimates
        self.confirm, self.low = {}, 0

    def on_hyp(self, src, m):
        p = m.pose.pose
        yaw = math.atan2(2 * (p.orientation.w * p.orientation.z + p.orientation.x * p.orientation.y),
                         1 - 2 * (p.orientation.y ** 2 + p.orientation.z ** 2))
        odom = self.odom_pose(Time.from_msg(m.header.stamp))
        if odom is not None:
            self.hyp[src] = (compose((p.position.x, p.position.y, yaw), inverse(odom)), time.monotonic())

    def refine(self, pts, centre):
        """same coarse-to-fine grid matcher as the EKF, in a fixed window around 'centre'"""
        best = np.array(centre, dtype=float)
        for step_xy, step_a, wx, wa in ((0.05, 0.025, REFINE_XY, REFINE_A), (0.0125, 0.006, 0.05, 0.025)):
            g = np.arange(-wx, wx + 1e-9, step_xy)
            ga = np.arange(-wa, wa + 1e-9, step_a)
            X, Y, A = np.meshgrid(g, g, ga, indexing="ij")
            cand = np.stack([X.ravel() + best[0], Y.ravel() + best[1], A.ravel() + best[2]], axis=1)
            sc, inl = self.score(pts, cand)
            k = int(np.argmax(sc))
            best, best_inl = cand[k], inl[k]
        return best, float(best_inl)

    def correct(self, pts):
        super().correct(pts)                                   # normal EKF step (may reject the match)
        _, f_ekf = self.score(pts, np.array([self.x]))
        f_ekf = float(f_ekf[0])
        rec = dict(f_ekf=round(f_ekf, 3))
        for src, (map_odom, t_rx) in list(self.hyp.items()):
            if self.odom_prev is None or time.monotonic() - t_rx > MAX_AGE[src]:
                continue
            here = compose(map_odom, self.odom_prev)            # the hypothesis, brought to now with odometry
            ref, f_src = self.refine(pts, here)
            gap = math.hypot(ref[0] - self.x[0], ref[1] - self.x[1])
            gap_a = abs(wrap(ref[2] - self.x[2]))
            rec.update({f"f_{src}": round(f_src, 3), f"gap_{src}_m": round(gap, 2)})
            if (gap > D_SWITCH or gap_a > 0.35) and f_src - f_ekf >= MARGIN:
                self.confirm[src] = self.confirm.get(src, 0) + 1
                if self.confirm[src] >= N_CONFIRM:
                    old = self.x
                    self.x = (float(ref[0]), float(ref[1]), float(wrap(ref[2])))
                    self.P = np.diag([0.05 ** 2, 0.05 ** 2, 0.03 ** 2])
                    self.confirm = {}
                    ev = dict(t=round(self.get_clock().now().nanoseconds * 1e-9, 1), source=src,
                              from_=[round(v, 2) for v in old], to=[round(v, 2) for v in self.x],
                              f_ekf=round(f_ekf, 2), f_new=round(f_src, 2))
                    self.events.append(ev)
                    self.get_logger().warn(f"RELOCALIZED by {src.upper()}: EKF ({old[0]:.2f}, {old[1]:.2f}) -> "
                                           f"({self.x[0]:.2f}, {self.x[1]:.2f}); scan fit {f_ekf:.2f} -> {f_src:.2f}")
                    f_ekf = f_src
                    break
            else:
                self.confirm[src] = 0
        self.low = self.low + 1 if f_ekf < F_LOST else 0
        self.state = ("LOST" if self.low >= N_LOST else
                      "SUSPECT" if (f_ekf < F_OK or any(self.confirm.values())) else "OK")
        rec.update(state=self.state, relocalizations=len(self.events))
        self.last = rec
        self.health_pub.publish(String(data=json.dumps(rec)))

    def report(self):
        super().report()
        if self.last:
            self.get_logger().info(f"health {self.last}")


def main():
    rclpy.init()
    n = HybridLocalizer()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
