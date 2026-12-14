#!/usr/bin/env python3
"""Visual relocalization with ORB features (after ORB-SLAM's relocalization; McGann 2023a, lecture L17).

Two modes:
  record      while the robot is well localized (Phase 1 / an unchanged-room tour), store KEYFRAMES:
              every 0.4 m or 20 deg of camera motion, the ORB features of the colour image, and for each
              feature its 3D position in the map frame (pixel -> depth -> camera frame -> TF map frame).
              Saved to <map>_orb.npz when the node stops (Ctrl+C / SIGTERM) and every 20 keyframes.
  relocalize  about once per second: ORB features of the current colour image are matched against the
              keyframe database, in two stages like ORB-SLAM's place recognition + pose solving:
                1. candidate selection: every query descriptor votes for the keyframes that contain a
                   close descriptor (Hamming distance < 50); the 3 keyframes with most votes are kept
                   (a brute-force stand-in for the bag-of-words database, fine for ~100 keyframes);
                2. per candidate: ratio-test matches (best < 0.8 x second best) give 2D (query pixel) -
                   3D (map point) pairs; solvePnPRansac finds the camera pose that reprojects the most
                   points within 4 px. A pose is accepted with >= 30 inliers and a plausible height
                   (the robot must stand on the floor: |z| < 0.15 m, roll/pitch < 10 deg).
              The robot pose (x, y, yaw) is published on /orb_pose (PoseWithCovarianceStamped, stamp =
              image time). hybrid_localizer.py checks it against the laser scan before using it.
Depth for a colour pixel: in the simulation the colour and depth cameras share one origin and orientation
(gz_sensor macros on the same link), so the colour ray is looked up in the depth image via the intrinsics.

  orb_relocalizer.py record     --db maps/xl/office_map_orb.npz
  orb_relocalizer.py relocalize --db maps/xl/office_map_orb.npz
"""
import argparse
import math
import os
import signal
import time

import cv2
import numpy as np
import rclpy
import rclpy.executors
from geometry_msgs.msg import PoseWithCovarianceStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

N_FEATURES = 1000
KF_DIST, KF_ANGLE = 0.4, math.radians(20)
VOTE_DIST, RATIO, N_CAND = 50, 0.8, 3
PNP_ERR, MIN_INLIERS = 4.0, 30
MAX_DEPTH = 8.0


def tf_matrix(t):
    q = t.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z]
    return T


def to_image(msg):
    if msg.encoding in ("rgb8", "bgr8"):
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(a, cv2.COLOR_RGB2GRAY if msg.encoding == "rgb8" else cv2.COLOR_BGR2GRAY)
    if msg.encoding in ("rgba8", "bgra8"):
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 4)
        return cv2.cvtColor(a, cv2.COLOR_RGBA2GRAY if msg.encoding == "rgba8" else cv2.COLOR_BGRA2GRAY)
    if msg.encoding in ("mono8",):
        return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width)
    raise ValueError(f"unsupported colour encoding {msg.encoding}")


def to_depth(msg):
    if msg.encoding == "32FC1":
        return np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)
    if msg.encoding in ("16UC1", "mono16"):
        return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width).astype(np.float32) * 0.001
    raise ValueError(f"unsupported depth encoding {msg.encoding}")


class OrbRelocalizer(Node):
    def __init__(self, mode, db):
        super().__init__("orb_relocalizer")
        self.set_parameters([rclpy.parameter.Parameter(
            "use_sim_time", value=os.environ.get("USE_SIM_TIME", "true").lower() == "true")])
        self.mode, self.db_path = mode, db
        self.orb = cv2.ORB_create(N_FEATURES)
        self.bf = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.buf = Buffer(cache_time=Duration(seconds=30))
        self.tl = TransformListener(self.buf, self, spin_thread=True)   # TF keeps arriving while a callback waits
        self.K_rgb = self.K_d = None
        for t in ("/camera/rgb/camera_info", "/camera/camera_info"):
            self.create_subscription(CameraInfo, t, lambda m: self.set_k("K_rgb", m), qos_profile_sensor_data)
        self.rgb_fov = math.radians(float(os.environ.get("ORB_RGB_FOV_DEG", "69")))   # fallback if no info arrives
        self.t_start = time.monotonic()
        self.create_subscription(CameraInfo, "/camera/stereo/camera_info", lambda m: self.set_k("K_d", m), qos_profile_sensor_data)
        sync = ApproximateTimeSynchronizer([Subscriber(self, Image, "/camera/rgb/color", qos_profile=qos_profile_sensor_data),
                                            Subscriber(self, Image, "/camera/stereo/image_raw", qos_profile=qos_profile_sensor_data)],
                                           queue_size=10, slop=0.05)
        sync.registerCallback(self.on_pair)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, "/orb_pose", 10)
        self.kf = []                 # list of dict(pose4x4, desc (N,32) uint8, pts (N,3) map)
        self.last_kf_T = None
        self.T_base_cam = None
        self.t_last = 0.0
        self.stats = dict(tries=0, ok=0, ms=[])
        self.why = dict(pairs=0, tf_at_stamp=0, tf_none=0, few_features=0, not_moved=0)
        if mode == "relocalize":
            d = np.load(db)
            self.db_desc, self.db_pts, self.db_kf = d["desc"], d["pts"], d["kf"]
            self.n_kf = int(self.db_kf.max()) + 1
            self.get_logger().info(f"loaded {self.n_kf} keyframes, {len(self.db_desc)} map points from {db}")
            self.create_timer(10.0, self.report)
        else:
            self.get_logger().info(f"recording keyframes to {db} (every {KF_DIST} m / {math.degrees(KF_ANGLE):.0f} deg)")
            self.create_timer(10.0, lambda: self.get_logger().info(f"{len(self.kf)} keyframes; images: {self.why}"))

    def set_k(self, name, m):
        if getattr(self, name) is None:
            setattr(self, name, np.array(m.k, dtype=np.float64).reshape(3, 3))

    # ------------------------------------------------------------------ geometry
    def features_3d(self, gray, depth):
        """ORB keypoints of the colour image with a valid depth -> (desc, uv (N,2), xyz_cam (N,3))"""
        kps, desc = self.orb.detectAndCompute(gray, None)
        if desc is None or not kps:
            return None, None, None
        uv = np.array([k.pt for k in kps], dtype=np.float64)
        Kc, Kd = self.K_rgb, self.K_d
        xn = (uv[:, 0] - Kc[0, 2]) / Kc[0, 0]                      # colour ray (normalised)
        yn = (uv[:, 1] - Kc[1, 2]) / Kc[1, 1]
        ud = np.round(Kd[0, 0] * xn + Kd[0, 2]).astype(int)        # same ray in the depth image
        vd = np.round(Kd[1, 1] * yn + Kd[1, 2]).astype(int)
        h, w = depth.shape
        ok = (ud >= 0) & (ud < w) & (vd >= 0) & (vd < h)
        z = np.zeros(len(uv))
        z[ok] = depth[vd[ok], ud[ok]]
        ok &= np.isfinite(z) & (z > 0.35) & (z < MAX_DEPTH)
        xyz = np.stack([xn * z, yn * z, z], axis=1)
        return desc[ok], uv[ok], xyz[ok]

    def cam_in_map(self, frame, stamp):
        try:
            return tf_matrix(self.buf.lookup_transform("map", frame, stamp, Duration(seconds=0.3)))
        except Exception:
            self.why["tf_at_stamp"] += 1
        try:                                    # the robot moves < 2 cm between the image and the latest TF
            return tf_matrix(self.buf.lookup_transform("map", frame, Time()))
        except Exception:
            self.why["tf_none"] += 1
            return None

    # ------------------------------------------------------------------ callbacks
    def on_pair(self, rgb, dep):
        if self.K_rgb is None and time.monotonic() - self.t_start > 5.0:
            f = (rgb.width / 2) / math.tan(self.rgb_fov / 2)       # pinhole from the sensor's field of view
            self.K_rgb = np.array([[f, 0, rgb.width / 2], [0, f, rgb.height / 2], [0, 0, 1]])
            self.get_logger().warn(f"no colour camera_info: using fx = fy = {f:.1f} from the {math.degrees(self.rgb_fov):.0f} deg FOV")
        if self.K_rgb is None or self.K_d is None:
            return
        now = time.monotonic()
        if self.mode == "relocalize" and now - self.t_last < 1.0:
            return
        if self.mode == "record" and now - self.t_last < 0.2:
            return
        self.t_last = now
        self.why["pairs"] += 1
        frame = dep.header.frame_id
        if self.T_base_cam is None:
            try:
                self.T_base_cam = tf_matrix(self.buf.lookup_transform("base_link", frame, Time()))
            except Exception:
                return
        gray, depth = to_image(rgb), to_depth(dep)
        if self.mode == "record":
            self.record(gray, depth, frame, Time.from_msg(dep.header.stamp))
        else:
            self.relocalize(gray, depth, dep.header.stamp)

    def record(self, gray, depth, frame, stamp):
        T = self.cam_in_map(frame, stamp)
        if T is None:
            return
        if self.last_kf_T is not None:
            d = np.linalg.norm(T[:3, 3] - self.last_kf_T[:3, 3])
            ang = math.acos(np.clip((np.trace(self.last_kf_T[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1))
            if d < KF_DIST and ang < KF_ANGLE:
                self.why["not_moved"] += 1
                return
        desc, uv, xyz = self.features_3d(gray, depth)
        if desc is None or len(desc) < 40:
            self.why['few_features'] += 1
            return
        pts = (T[:3, :3] @ xyz.T).T + T[:3, 3]
        self.kf.append(dict(T=T, desc=desc, pts=pts))
        self.last_kf_T = T
        self.get_logger().info(f"keyframe {len(self.kf)}: {len(desc)} features at ({T[0, 3]:.2f}, {T[1, 3]:.2f})")
        if len(self.kf) % 20 == 0:
            self.save()

    def save(self):
        if not self.kf:
            return
        desc = np.vstack([k["desc"] for k in self.kf])
        pts = np.vstack([k["pts"] for k in self.kf]).astype(np.float32)
        kf = np.concatenate([np.full(len(k["desc"]), i, np.int32) for i, k in enumerate(self.kf)])
        poses = np.stack([k["T"] for k in self.kf])
        np.savez_compressed(self.db_path, desc=desc, pts=pts, kf=kf, poses=poses)
        self.get_logger().info(f"saved {len(self.kf)} keyframes ({len(desc)} points) to {self.db_path}")

    def relocalize(self, gray, depth, stamp):
        t0 = time.monotonic()
        self.stats["tries"] += 1
        kps, desc = self.orb.detectAndCompute(gray, None)
        if desc is None or len(kps) < 50:
            return
        uv = np.array([k.pt for k in kps], dtype=np.float64)
        # 1. candidate keyframes by voting
        m1 = self.bf.match(desc, self.db_desc)
        votes = np.bincount([self.db_kf[m.trainIdx] for m in m1 if m.distance < VOTE_DIST], minlength=self.n_kf)
        cands = [int(c) for c in np.argsort(votes)[::-1][:N_CAND] if votes[c] >= 15]
        best = None
        for c in cands:
            idx = np.flatnonzero(self.db_kf == c)
            pairs = self.bf.knnMatch(desc, self.db_desc[idx], k=2)
            good = [p[0] for p in pairs if len(p) == 2 and p[0].distance < RATIO * p[1].distance]
            if len(good) < MIN_INLIERS:
                continue
            obj = self.db_pts[idx[[g.trainIdx for g in good]]].astype(np.float64)
            img = uv[[g.queryIdx for g in good]]
            ok, rvec, tvec, inl = cv2.solvePnPRansac(obj, img, self.K_rgb, None, reprojectionError=PNP_ERR,
                                                     iterationsCount=300, confidence=0.99, flags=cv2.SOLVEPNP_EPNP)
            if not ok or inl is None or len(inl) < MIN_INLIERS:
                continue
            if best is None or len(inl) > best[0]:
                best = (len(inl), rvec, tvec, c, len(good))
        self.stats["ms"].append((time.monotonic() - t0) * 1000)
        if best is None:
            return
        n_in, rvec, tvec, c, n_good = best
        R, _ = cv2.Rodrigues(rvec)
        T_map_cam = np.eye(4)
        T_map_cam[:3, :3] = R.T
        T_map_cam[:3, 3] = (-R.T @ tvec).ravel()
        T = T_map_cam @ np.linalg.inv(self.T_base_cam)              # map -> base_link
        roll = math.atan2(T[2, 1], T[2, 2])
        pitch = -math.asin(np.clip(T[2, 0], -1, 1))
        if abs(T[2, 3]) > 0.15 or abs(roll) > math.radians(10) or abs(pitch) > math.radians(10):
            self.get_logger().info(f"rejected implausible pose (z {T[2, 3]:.2f} m, roll {math.degrees(roll):.0f}, "
                                   f"pitch {math.degrees(pitch):.0f} deg; {n_in} inliers)")
            return
        yaw = math.atan2(T[1, 0], T[0, 0])
        self.stats["ok"] += 1
        m = PoseWithCovarianceStamped()
        m.header.stamp, m.header.frame_id = stamp, "map"
        m.pose.pose.position.x, m.pose.pose.position.y = float(T[0, 3]), float(T[1, 3])
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        s = 0.05 * 60.0 / max(n_in, 30)                             # more inliers -> smaller uncertainty
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = s * s, s * s, (0.6 * s) ** 2
        m.pose.covariance = cov
        self.pub.publish(m)
        self.get_logger().info(f"ORB pose ({T[0, 3]:.2f}, {T[1, 3]:.2f}, {math.degrees(yaw):.0f} deg): keyframe {c}, "
                               f"{n_in}/{n_good} inliers")

    def report(self):
        ms = self.stats["ms"]
        self.get_logger().info(f"relocalization: {self.stats['ok']} poses from {self.stats['tries']} images, "
                               f"{np.mean(ms) if ms else 0:.0f} ms per image")
        self.stats["ms"] = []


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["record", "relocalize"])
    ap.add_argument("--db", required=True)
    a = ap.parse_args()
    rclpy.init()
    n = OrbRelocalizer(a.mode, a.db)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    if a.mode == "record":
        n.save()
        n.get_logger().info(f"{len(n.kf)} keyframes recorded")
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
