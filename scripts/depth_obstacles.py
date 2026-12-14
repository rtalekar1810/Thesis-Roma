#!/usr/bin/env python3
"""Depth image -> obstacle point clouds (Luxonis OAK-D or RealSense D435, in Gazebo or real).

A 2D lidar only sees one slice (13 cm high on the ROSbot), so table tops, chair seats and
anything lower than the lidar are invisible to it. This node turns the depth image into 3D
points, expresses them in base_link (z = height above the floor) and splits them by height:

  /camera/obstacles   points from MIN_H up to NAV_MAX_H (the robot's height + margin)
                      -> Nav2 costmaps mark these (the robot could hit them)
  /camera/clearing    floor points (below MIN_H)
                      -> Nav2 costmaps raytrace to them to clear space that is now free
  /camera/points      every point up to MAP_MAX_H incl. floor (decimated)
                      -> furniture_mapper.py (3D furniture map) and new_object_detector.py

All clouds: sensor_msgs/PointCloud2, x/y/z float32, frame base_link, stamp = depth image stamp.

Input topics (parameters depth_topic / info_topic, set by rosbot.sh and launch/robot_camera.launch.py):
  OAK-D:  /camera/stereo/image_raw, /camera/stereo/camera_info   (min_range 0.35)
  D435:   /camera/depth/image_rect_raw, /camera/depth/camera_info (min_range 0.28, the defaults)
Depth images may be 32FC1 (metres, Gazebo) or 16UC1 (millimetres, depthai_ros_driver / realsense2_camera).
"""
import os

# One thread is plenty for these small arrays; multithreaded BLAS otherwise spins on
# every core and starves SLAM / Nav2 / Gazebo.
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from tf2_ros import Buffer, TransformListener


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def make_cloud(pts, frame, stamp):
    msg = PointCloud2()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    msg.height, msg.width = 1, len(pts)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate("xyz")]
    msg.is_bigendian, msg.point_step, msg.row_step = False, 12, 12 * len(pts)
    msg.is_dense = True
    msg.data = np.ascontiguousarray(pts, dtype=np.float32).tobytes()
    return msg


def voxel_downsample(pts, size):
    if len(pts) == 0:
        return pts
    k = np.floor(pts / size).astype(np.int64) + (1 << 20)   # shift to positive
    key = (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]       # one int64 per voxel: fast 1-D unique
    _, idx = np.unique(key, return_index=True)
    return pts[idx]


def flying_pixels(d, ratio, min_jump):
    """Boolean mask of 'flying' pixels in a depth image d (NaN = no depth).

    A pixel is flying when, along a row or a column, it jumps by more than t = max(ratio * depth, min_jump)
    to BOTH neighbours, and on at least one side the neighbour continues flat (its own step to the next
    pixel is < 1/3 of the jump): the pixel hangs between two surfaces. A real edge pixel jumps on one side
    only; a steep but smooth surface (the floor far ahead, seen at a flat angle) changes evenly, so it is
    kept. A missing neighbour counts as a jump, so single valid pixels inside a hole are removed too.
    """
    t = np.maximum(ratio * d, min_jump)
    pad = np.pad(d, 2, mode="edge")  # image border: compare with itself (no jump)
    c = pad[2:-2, 2:-2]

    def nb(dy, dx):
        return pad[2 + dy:pad.shape[0] - 2 + dy, 2 + dx:pad.shape[1] - 2 + dx]

    def side(n1, n2):  # (jumps to the neighbour, the neighbour continues flat beyond it)
        miss = np.isnan(n1)
        jump = miss | (np.abs(c - n1) > t)
        flat = miss | (np.abs(n1 - n2) < np.abs(c - n1) / 3)   # NaN n2 -> False: unknown, not flat
        return jump, flat

    out = np.zeros(d.shape, bool)
    for (a1, a2), (b1, b2) in ((((0, -1), (0, -2)), ((0, 1), (0, 2))), (((-1, 0), (-2, 0)), ((1, 0), (2, 0)))):
        ja, fa = side(nb(*a1), nb(*a2))
        jb, fb = side(nb(*b1), nb(*b2))
        out |= ja & jb & (fa | fb)
    return np.isfinite(d) & out


class DepthObstacles(Node):
    def __init__(self):
        super().__init__("depth_obstacles")
        P = self.declare_parameter
        self.depth_topic = P("depth_topic", "/camera/depth/image_rect_raw").value
        self.info_topic = P("info_topic", "/camera/depth/camera_info").value
        self.base_frame = P("base_frame", "base_link").value
        self.stride = P("stride", 0).value             # use every Nth pixel; 0 = auto (~320 columns)
        self.min_range = P("min_range", 0.28).value    # camera minimum depth (D435 0.28, OAK-D 0.35)
        self.max_range = P("max_range", 3.0).value     # depth error grows ~ range^2; trust 3 m
        self.min_h = P("min_height", 0.03).value       # below this = floor (real camera: 0.05)
        self.nav_max_h = P("nav_max_height", 0.40).value
        self.map_max_h = P("map_max_height", 1.0).value
        self.voxel = P("voxel", 0.04).value            # downsampling for the published clouds
        self.rate = P("rate", 10.0).value              # max processed frames per second
        self.depth_scale = P("depth_scale", 0.001).value  # for 16UC1 images (mm)
        # Flying-pixel filter (real cameras): at an object's edge the D435 often returns depths between
        # the object and the wall behind it; those points hang in the air and become speckles in the map.
        # A pixel is dropped when its depth jumps by more than edge_ratio * depth to BOTH neighbours in a row
        # or BOTH in a column (a true edge pixel jumps on one side only). 0 = off.
        self.edge_ratio = P("edge_ratio", 0.08).value
        self.edge_min = P("edge_min_jump", 0.05).value  # m, never call a jump smaller than this an edge
        self.dropped = 0

        self.K = None
        self.rays = None
        self.cam_tf = None  # (R, t) camera optical frame -> base_link
        self.last_t = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.depth_topic, self.on_depth, qos_profile_sensor_data)
        self.pub_obs = self.create_publisher(PointCloud2, "/camera/obstacles", 5)
        self.pub_clear = self.create_publisher(PointCloud2, "/camera/clearing", 5)
        self.pub_pts = self.create_publisher(PointCloud2, "/camera/points", 5)
        self.frames = 0
        self.create_timer(10.0, self.report)
        self.get_logger().info(f"Waiting for {self.depth_topic} and {self.info_topic} ...")

    def on_info(self, msg):
        if self.K is None:
            self.K = np.array(msg.k).reshape(3, 3)
            self.get_logger().info(f"Camera {msg.width}x{msg.height}, fx={self.K[0, 0]:.1f}, frame {msg.header.frame_id}")

    def report(self):
        if self.frames:
            self.get_logger().info(f"{self.frames / 10.0:.1f} depth frames/s processed, "
                                   f"{self.dropped / self.frames:.0f} flying pixels dropped per frame")
        self.frames = 0
        self.dropped = 0

    def camera_to_base(self, frame):
        if self.cam_tf is None:
            try:  # the camera is bolted on: the transform is static, look it up once
                tf = self.tf_buffer.lookup_transform(self.base_frame, frame, Time())
            except Exception:
                return None
            t = tf.transform.translation
            self.cam_tf = (quat_to_rot(tf.transform.rotation), np.array([t.x, t.y, t.z]))
            self.get_logger().info(f"Camera at ({t.x:.3f}, {t.y:.3f}, {t.z:.3f}) in {self.base_frame}. Publishing clouds.")
        return self.cam_tf

    def on_depth(self, img):
        if self.K is None:
            return
        now = Time.from_msg(img.header.stamp).nanoseconds * 1e-9
        if self.last_t is not None and 0 <= now - self.last_t < 1.0 / self.rate:
            return
        tf = self.camera_to_base(img.header.frame_id)
        if tf is None:
            return
        self.last_t = now

        if img.encoding == "32FC1":
            depth = np.frombuffer(img.data, np.float32).reshape(img.height, img.width)
        elif img.encoding in ("16UC1", "mono16"):
            depth = np.frombuffer(img.data, np.uint16).reshape(img.height, img.width) * self.depth_scale
        else:
            self.get_logger().warn(f"Unsupported depth encoding {img.encoding}", once=True)
            return
        s = self.stride or max(1, img.width // 320)
        d = depth[::s, ::s].astype(np.float32)
        if self.rays is None or self.rays.shape[:2] != d.shape:
            # unit-depth ray for every kept pixel (pinhole model)
            v, u = np.mgrid[0:img.height:s, 0:img.width:s]
            fx, fy, cx, cy = self.K[0, 0], self.K[1, 1], self.K[0, 2], self.K[1, 2]
            self.rays = np.dstack([(u - cx) / fx, (v - cy) / fy, np.ones_like(u, float)]).astype(np.float32)

        ok = np.isfinite(d) & (d >= self.min_range) & (d <= self.max_range)
        if self.edge_ratio > 0:
            # only pixels WITHOUT depth count as holes; pixels beyond max_range are real surfaces
            fly = flying_pixels(np.where(np.isfinite(d) & (d > 0), d, np.nan), self.edge_ratio, self.edge_min)
            self.dropped += int(fly.sum())
            ok &= ~fly
        p_cam = self.rays[ok] * d[ok][:, None]
        R, t = tf
        p = p_cam @ R.T + t  # base_link; z = height above floor
        z = p[:, 2]
        p = p[(z > -0.10) & (z <= self.map_max_h)]
        z = p[:, 2]

        obstacles = voxel_downsample(p[(z >= self.min_h) & (z <= self.nav_max_h)], self.voxel)
        floor = voxel_downsample(p[z < self.min_h], self.voxel * 2)
        everything = voxel_downsample(p, self.voxel)

        stamp = img.header.stamp
        self.pub_obs.publish(make_cloud(obstacles, self.base_frame, stamp))
        self.pub_clear.publish(make_cloud(floor, self.base_frame, stamp))
        self.pub_pts.publish(make_cloud(everything, self.base_frame, stamp))
        self.frames += 1


def main():
    rclpy.init()
    node = DepthObstacles()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
