#!/usr/bin/env python3
"""UKF localization on a known map: the EKF localizer (ekf_localizer.py) with the unscented transform.

Same inputs, outputs, scan matcher, noise values and chi^2 gate as the EKF, so the only difference is how
the Gaussian is pushed through the models (lecture L08-L09, scaled unscented transform, additive noise):

  sigma points   chi_0 = mu,  chi_i = mu +/- (sqrt((n + lambda) Sigma))_i   (Cholesky square root), n = 3
  weights        lambda = alpha^2 (n + kappa) - n,  w_m0 = lambda / (n + lambda),
                 w_c0 = w_m0 + (1 - alpha^2 + beta),  w_i = 1 / (2 (n + lambda))
                 alpha = 1, beta = 2 (Gaussian), kappa = 0  (the lecture's default choices)
  PREDICT        psi_i = g(chi_i, u)  (odometry motion: compose the pose with the measured motion)
                 mu' = sum w_m psi_i (yaw: circular mean),  Sigma' = sum w_c (psi_i - mu')(...)^T + Q
  CORRECT        Z_i = h(chi_i) = chi_i (the scan matcher measures the pose itself),
                 S = sum w_c (Z_i - z^)(...)^T + R,  Sigma_xz = sum w_c (chi_i - mu')(Z_i - z^)^T,
                 K = Sigma_xz S^-1,  mu = mu' + K (z - z^),  Sigma = Sigma' - K S K^T
Angle differences are always wrapped to (-pi, pi], and the yaw mean uses atan2(sum w sin, sum w cos).

For the thesis it also measures, at every prediction, how far the EKF's linearised prediction would have
been from the UKF's (mean and covariance), i.e. how much linearisation error there actually is.
Publishes map -> odom and /ekf_pose (same topic as the EKF, so the tools work unchanged).

  ukf_localizer.py   (use_sim_time from USE_SIM_TIME, default true)
"""
import math
import time

import numpy as np
import rclpy

from ekf_localizer import (A_ROT, A_ROT_FROM_TRANS, A_TRANS, GATE_CHI2, MIN_INLIERS, EkfLocalizer,
                           compose, inverse, wrap)

N = 3
ALPHA, BETA, KAPPA = 1.0, 2.0, 0.0
LAM = ALPHA ** 2 * (N + KAPPA) - N
WM = np.full(2 * N + 1, 1.0 / (2 * (N + LAM)))
WC = WM.copy()
WM[0] = LAM / (N + LAM)
WC[0] = WM[0] + (1 - ALPHA ** 2 + BETA)


def sigma_points(mu, P):
    L = np.linalg.cholesky((N + LAM) * P)
    pts = [np.array(mu, dtype=float)]
    for i in range(N):
        pts.append(np.array(mu) + L[:, i])
    for i in range(N):
        pts.append(np.array(mu) - L[:, i])
    pts = np.array(pts)
    pts[:, 2] = [wrap(a) for a in pts[:, 2]]
    return pts


def weighted_mean(pts):
    m = WM @ pts[:, :2]
    yaw = math.atan2(WM @ np.sin(pts[:, 2]), WM @ np.cos(pts[:, 2]))
    return np.array([m[0], m[1], yaw])


def deviations(pts, mean):
    d = pts - mean
    d[:, 2] = [wrap(a) for a in d[:, 2]]
    return d


class UkfLocalizer(EkfLocalizer):
    def __init__(self):
        super().__init__()
        self.lin = dict(dmean=[], dcov=[])
        self.get_logger().info(f"UKF: alpha={ALPHA} beta={BETA} kappa={KAPPA}, lambda={LAM}, "
                               f"w_m0={WM[0]:.3f} w_c0={WC[0]:.3f} w_i={WM[1]:.3f}")

    def motion_noise(self, d, yaw):
        dx, dy, dth = d
        dist = math.hypot(dx, dy)
        st = A_TRANS * dist + 0.002
        sr = A_ROT * abs(dth) + A_ROT_FROM_TRANS * dist + 0.002
        c, s = math.cos(yaw), math.sin(yaw)
        G = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        return G @ np.diag([st ** 2, st ** 2, sr ** 2]) @ G.T

    def predict(self, odom_now):
        if self.odom_prev is None:
            self.odom_prev = odom_now
            self.odom_at_corr = odom_now
            return
        d = compose(inverse(self.odom_prev), odom_now)
        self.odom_prev = odom_now
        mu, P = np.array(self.x), self.P
        chi = sigma_points(mu, P)
        psi = np.array([compose(tuple(p), d) for p in chi])
        mu_p = weighted_mean(psi)
        dev = deviations(psi, mu_p)
        Q = self.motion_noise(d, mu_p[2])
        P_p = (WC[:, None] * dev).T @ dev + Q

        # what the EKF would have predicted from the same belief (for the linearisation-error log)
        dx, dy, _ = d
        c, s = math.cos(mu[2]), math.sin(mu[2])
        mu_e = np.array(compose(tuple(mu), d))
        F = np.array([[1, 0, -s * dx - c * dy], [0, 1, c * dx - s * dy], [0, 0, 1]])
        P_e = F @ P @ F.T + self.motion_noise(d, mu[2])
        if math.hypot(dx, dy) > 1e-4 or abs(d[2]) > 1e-4:
            self.lin["dmean"].append(math.hypot(mu_p[0] - mu_e[0], mu_p[1] - mu_e[1]))
            self.lin["dcov"].append(np.linalg.norm(P_p - P_e) / max(np.linalg.norm(P_e), 1e-12))

        self.x = (float(mu_p[0]), float(mu_p[1]), float(wrap(mu_p[2])))
        self.P = (P_p + P_p.T) / 2

    def correct(self, pts):
        t0 = time.monotonic()
        z, inl = self.match(pts)
        self.stats["ms"].append((time.monotonic() - t0) * 1000)
        if inl < MIN_INLIERS:
            self.stats["rejected"] += 1
            return
        r = 0.02 / inl
        R = np.diag([r ** 2, r ** 2, (0.6 * r) ** 2])
        mu = np.array(self.x)
        chi = sigma_points(mu, self.P)
        Z = chi.copy()                                       # h(x) = x
        z_hat = weighted_mean(Z)
        dz = deviations(Z, z_hat)
        dx = deviations(chi, mu)
        S = (WC[:, None] * dz).T @ dz + R
        Pxz = (WC[:, None] * dx).T @ dz
        v = np.array([z[0] - z_hat[0], z[1] - z_hat[1], wrap(z[2] - z_hat[2])])
        if float(v @ np.linalg.solve(S, v)) > GATE_CHI2 and self.stats["updates"] > 3:
            self.stats["rejected"] += 1
            return
        K = Pxz @ np.linalg.inv(S)
        m = mu + K @ v
        self.x = (float(m[0]), float(m[1]), float(wrap(m[2])))
        P = self.P - K @ S @ K.T
        self.P = (P + P.T) / 2
        self.stats["updates"] += 1

    def report(self):
        super().report()
        if self.lin["dmean"]:
            dm, dc = np.array(self.lin["dmean"]), np.array(self.lin["dcov"])
            self.get_logger().info(
                f"UKF vs EKF prediction over {len(dm)} steps: mean differs by avg {dm.mean() * 1000:.3f} mm "
                f"(max {dm.max() * 1000:.3f} mm), covariance by avg {100 * dc.mean():.3f} % (max {100 * dc.max():.2f} %)")
            self.lin = dict(dmean=[], dcov=[])


def main():
    rclpy.init()
    n = UkfLocalizer()
    n.get_logger().info("(node name ekf_localizer kept so the launch and logging tools work unchanged)")
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
