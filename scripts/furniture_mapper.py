#!/usr/bin/env python3
"""Build a 3D furniture map from the depth camera while SLAM runs, and project it to 2D.

The lidar map only contains what crosses the lidar's 13 cm slice: a table is 4 dots, a desk
is 2 side panels, an office chair is 1 dot. This node keeps a 3D voxel grid (log-odds,
MIN_H..MAX_H high) in the SLAM 'map' frame:
  - every camera point inside the height band is a HIT in its voxel
  - every voxel a camera ray passes through is a MISS (free space)
Working in 3D matters: a ray to the floor UNDER a table carves the low voxels but not the
table top above them, so tables come out as their full footprint, not as empty space.

The 2D 'furniture map' marks a cell occupied if any voxel in its column is occupied, so a
table becomes a solid rectangle and a chair becomes its seat/base outline.

Subscribes: /camera/points (base_link, from depth_obstacles.py), TF map->base_link
Publishes:  /furniture_map  nav_msgs/OccupancyGrid  (add it in RViz)
Service:    /furniture_mapper/save  std_srvs/Trigger  -> writes <save_path>.pgm/.yaml
Params:     save_path (e.g. maps/office_map_furniture), autosave_s (0 = off)
"""
import math
import os

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np  # noqa: E402
import sys  # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # height_map.py next to this file
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

HIT, MISS = 0.85, -0.4      # log-odds update per observation
LO_MIN, LO_MAX = -2.0, 3.5  # clamping keeps the map able to change (e.g. a chair is moved)
OCC_T, FREE_T = 1.2, -0.3   # voxel occupied above OCC_T (>= 2 net hits), seen-free below FREE_T


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tf_to_rt(tf):
    t = tf.transform.translation
    return quat_to_rot(tf.transform.rotation), np.array([t.x, t.y, t.z])


def save_pgm_map(path_base, occ, free, res, ox, oy):
    """Write a nav2 map_server map (row 0 = top). occ/free: bool [ny, nx] with y up."""
    img = np.full(occ.shape, 205, np.uint8)
    img[free] = 254
    img[occ] = 0
    img = img[::-1]
    h, w = img.shape
    with open(path_base + ".pgm", "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode() + img.tobytes())
    with open(path_base + ".yaml", "w") as f:
        f.write(f"image: {os.path.basename(path_base)}.pgm\nmode: trinary\nresolution: {res}\n"
                f"origin: [{ox:.3f}, {oy:.3f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")


def remove_small_blobs(occ, min_cells):
    """Drop 8-connected groups of occupied cells smaller than min_cells (isolated speckles)."""
    if min_cells <= 1:
        return occ
    out = occ.copy()
    todo = set(zip(*np.nonzero(occ)))
    while todo:
        start = todo.pop()
        blob, stack = [start], [start]
        while stack:
            y, x = stack.pop()
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    nb = (y + dy, x + dx)
                    if nb in todo:
                        todo.remove(nb)
                        blob.append(nb)
                        stack.append(nb)
        if len(blob) < min_cells:
            ys, xs = zip(*blob)
            out[list(ys), list(xs)] = False
    return out


class FurnitureMapper(Node):
    def __init__(self):
        super().__init__("furniture_mapper")
        P = self.declare_parameter
        self.res = P("resolution", 0.05).value
        size = P("size", 40.0).value               # m, square grid centred on the map origin
        self.min_h = P("min_height", 0.03).value
        self.max_h = P("max_height", 1.0).value    # furniture band: floor .. a bit above desks
        self.max_rays = P("max_rays", 1500).value
        self.rate = P("rate", 5.0).value
        self.camera_frame = P("camera_frame", "camera_depth_optical_frame").value
        self.save_path = P("save_path", "").value
        autosave = P("autosave_s", 0.0).value
        # Blob cleanup: occupied areas smaller than this many cells (5 cm each) are treated as noise
        # and left out of the 2D map. Real furniture covers more; thin legs are in the laser map anyway.
        self.min_blob = P("min_blob_cells", 4).value

        self.n = int(size / self.res)
        self.nz = int(math.ceil((self.max_h - self.min_h) / self.res))
        self.ox = self.oy = -size / 2
        self.lo = np.zeros((self.n, self.n, self.nz), np.float32)  # [iy, ix, iz]
        self.seen = np.zeros((self.n, self.n), bool)
        self.cam_in_base = None
        self.pending = []
        self.last_t = None
        self.frames = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PointCloud2, "/camera/points", self.on_cloud, 5)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(OccupancyGrid, "/furniture_map", qos)
        self.create_service(Trigger, "~/save", self.on_save)
        self.create_timer(0.02, self.process_pending)
        self.create_timer(2.0, self.publish)
        if autosave > 0 and self.save_path:
            self.create_timer(autosave, lambda: self.save(quiet=True, voxels=False))
        self.get_logger().info(f"3D furniture grid {self.n}x{self.n}x{self.nz} @ {self.res} m, "
                               f"band {self.min_h}-{self.max_h} m. Waiting for /camera/points ...")

    # ---------- input ----------
    def on_cloud(self, msg):
        self.pending.append(msg)
        self.pending = self.pending[-4:]

    def process_pending(self):
        still = []
        for msg in self.pending:
            stamp = Time.from_msg(msg.header.stamp)
            if self.tf_buffer.can_transform("map", msg.header.frame_id, stamp):
                self.integrate(msg, self.tf_buffer.lookup_transform("map", msg.header.frame_id, stamp))
            else:
                still.append(msg)
        if still:
            latest = max(Time.from_msg(m.header.stamp) for m in still)
            still = [m for m in still if latest - Time.from_msg(m.header.stamp) < Duration(seconds=0.5)]
        self.pending = still

    def integrate(self, msg, tf):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        if self.last_t is not None and 0 <= t - self.last_t < 1.0 / self.rate:
            return
        if self.cam_in_base is None:
            # The camera frame's name depends on the driver (our launch file: camera_depth_optical_frame;
            # the Husarion RealSense: e.g. d435_depth_optical_frame). Try the configured one, then any
            # *depth_optical_frame in TF.
            names = [self.camera_frame] + sorted(
                f.split()[1] for f in self.tf_buffer.all_frames_as_string().splitlines()
                if f.startswith("Frame ") and f.split()[1].endswith("depth_optical_frame"))
            for name in names:
                try:
                    self.cam_in_base = tf_to_rt(self.tf_buffer.lookup_transform(msg.header.frame_id, name, Time()))[1]
                    self.get_logger().info(f"Camera frame: {name}. Building the furniture map.")
                    break
                except Exception:
                    continue
            if self.cam_in_base is None:
                self.get_logger().warn(
                    f"No camera frame in TF (tried {names}). Set -p camera_frame:=<frame of the depth image>.",
                    throttle_duration_sec=10.0)
                return
        self.last_t = t
        pts = np.frombuffer(msg.data, np.float32).reshape(-1, 3)
        if len(pts) == 0:
            return
        if len(pts) > self.max_rays:
            pts = pts[np.random.default_rng().choice(len(pts), self.max_rays, replace=False)]
        R, tr = tf_to_rt(tf)
        p = pts @ R.T + tr                      # map frame, z = height
        o = R @ self.cam_in_base + tr           # camera position in map frame

        # --- misses: sample each ray from the camera to 7 cm before its end point
        v = p - o
        L = np.linalg.norm(v, axis=1)
        step = self.res * 0.6
        steps = np.arange(step, L.max(), step)
        if len(steps):
            frac = steps[None, :] / L[:, None]                        # [rays, samples]
            keep = steps[None, :] < (L[:, None] - 0.07)
            s = o + v[:, None, :] * frac[..., None]                   # sample points
            s = s[keep]
            self.update(s, MISS, mark_seen=True)
        # --- hits: end points inside the height band
        self.update(p, HIT)
        self.frames += 1

    def update(self, pts, delta, mark_seen=False):
        ix = np.floor((pts[:, 0] - self.ox) / self.res).astype(np.int64)
        iy = np.floor((pts[:, 1] - self.oy) / self.res).astype(np.int64)
        iz = np.floor((pts[:, 2] - self.min_h) / self.res).astype(np.int64)
        ok = (ix >= 0) & (iy >= 0) & (ix < self.n) & (iy < self.n)
        if mark_seen:
            self.seen[iy[ok], ix[ok]] = True
        ok &= (iz >= 0) & (iz < self.nz)
        if not ok.any():
            return
        flat = np.unique((iy[ok] * self.n + ix[ok]) * self.nz + iz[ok])  # each voxel once per frame
        lo = self.lo.reshape(-1)
        lo[flat] = np.clip(lo[flat] + delta, LO_MIN, LO_MAX)

    # ---------- output ----------
    def grid2d(self):
        occ = remove_small_blobs((self.lo > OCC_T).any(axis=2), self.min_blob)
        free = self.seen & ~occ
        return occ, free

    def bbox(self, occ, free):
        ys, xs = np.nonzero(occ | free)
        if len(xs) == 0:
            return None
        m = 10
        return (max(ys.min() - m, 0), min(ys.max() + m + 1, self.n),
                max(xs.min() - m, 0), min(xs.max() + m + 1, self.n))

    def publish(self):
        occ, free = self.grid2d()
        bb = self.bbox(occ, free)
        if bb is None:
            return
        y0, y1, x0, x1 = bb
        data = np.full((y1 - y0, x1 - x0), -1, np.int8)
        data[free[y0:y1, x0:x1]] = 0
        data[occ[y0:y1, x0:x1]] = 100
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = self.res
        msg.info.width, msg.info.height = int(x1 - x0), int(y1 - y0)
        msg.info.origin.position.x = float(self.ox + x0 * self.res)
        msg.info.origin.position.y = float(self.oy + y0 * self.res)
        msg.info.origin.orientation.w = 1.0
        msg.data = data.reshape(-1).tolist()
        self.pub.publish(msg)

    def save(self, quiet=False, voxels=True):
        if not self.save_path:
            return False, "no save_path parameter set"
        occ, free = self.grid2d()
        bb = self.bbox(occ, free)
        if bb is None:
            return False, "nothing mapped yet"
        y0, y1, x0, x1 = bb
        os.makedirs(os.path.dirname(os.path.abspath(self.save_path)), exist_ok=True)
        save_pgm_map(self.save_path, occ[y0:y1, x0:x1], free[y0:y1, x0:x1], self.res,
                     self.ox + x0 * self.res, self.oy + y0 * self.res)
        if voxels:  # the full 3D grid is ~50 MB: only on explicit / final saves
            np.savez_compressed(self.save_path + "_voxels.npz", lo=self.lo, seen=self.seen, res=self.res,
                                origin=[self.ox, self.oy, self.min_h])
            try:  # the same map coloured by height (light = low, dark = high), for looking at
                import height_map
                img, _ = height_map.height_image(self.lo, self.seen, self.res, self.min_h, occ2d=occ)
                if img is not None:
                    height_map.write_png(self.save_path + "_height.png", img)
            except Exception as e:  # a picture must never break saving the map
                self.get_logger().warn(f"height picture not written: {e}")
        txt = f"saved {self.save_path}.yaml ({int(occ.sum())} occupied cells, {self.frames} frames)"
        if not quiet:
            self.get_logger().info(txt)
        return True, txt

    def on_save(self, req, resp):
        resp.success, resp.message = self.save()
        return resp


def main():
    rclpy.init()
    node = FurnitureMapper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.save_path and node.frames:
            node.save()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
