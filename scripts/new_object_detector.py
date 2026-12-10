#!/usr/bin/env python3
"""Detect objects that are NOT in the learned map (Phase 2).

Compares each laser scan (and, with --camera, the depth-camera points from depth_obstacles.py)
with the static map from Phase 1. Laser points that
fall far from any mapped obstacle belong to something new. Those points are
clustered into objects, tracked over time and classified as STATIC (e.g. a chair
that was placed) or MOVING (e.g. a person walking).

With --camera the depth-camera points between 3 cm and 1 m high are added to the laser points,
so objects the 13 cm lidar slice misses (low boxes, chair seats, table tops) are detected too.
Use it with the merged lidar+furniture map, otherwise known desks would look "new".

Publishes:
  /new_objects          visualization_msgs/MarkerArray  (add it in RViz)
Writes:
  results/new_objects.json   summary of every object seen (updated every few seconds)
"""
import argparse
import json
import math
import os
import time

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np  # noqa: E402
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
from sensor_msgs.msg import LaserScan, PointCloud2
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

MAP_DIST = 0.40         # m: a point this far from any mapped obstacle is "new"
CLUSTER_GAP = 0.45      # m: points closer than this belong to the same object (joins chair legs)
MIN_POINTS = 3          # min points for a cluster to count
MATCH_DIST = 0.6        # m: associate a detection with an existing track
MATURE_HITS = 30        # a static track seen this often is "settled": it never turns moving ...
MATURE_MATCH = 0.35     # ... and only detections this close still belong to it
CONFIRM_HITS = 8        # detections before a track is reported
CLASSIFY_S = 2.0        # s: observe this long before deciding static / moving
MOVING_SPEED = 0.20     # m/s: average speed above this ...
MOVING_DISP = 0.60      # m: ... AND net displacement above this => MOVING
MOVING_LOST_S = 2.0     # drop a moving track after not seeing it this long
MAX_RANGE = 6.0         # m: ignore far, noisy points
CAM_MIN_H, CAM_MAX_H = 0.06, 1.0  # m: camera points in this height band are used. 6 cm, not 3:
#   when the robot brakes/accelerates it pitches a little and far floor points rise by a few cm
CAM_MAX_RANGE = 2.0     # m: camera depth noise and pitch errors grow with range
CAM_PERSIST = 2         # a camera cell must appear in >= 2 of the last 3 frames (kills flicker)
CAM_MAX_AGE = 0.3       # s: fuse a camera frame with scans at most this far apart in time


class Track:
    _next = 1

    def __init__(self, x, y, size, t):
        self.id = Track._next
        Track._next += 1
        self.x, self.y, self.size = x, y, size
        self.first_seen = self.last_seen = t
        self.hits = 1
        self.history = [(t, x, y)]
        self.reported = False
        self.moving_logged = False
        self.kind = "unknown"

    def update(self, x, y, size, t):
        a = 0.5
        self.x, self.y = a * x + (1 - a) * self.x, a * y + (1 - a) * self.y
        self.size = 0.8 * self.size + 0.2 * size
        self.last_seen = t
        self.hits += 1
        self.history.append((t, x, y))
        self.history = [h for h in self.history if t - h[0] < 4.0]
        t0, x0, y0 = self.history[0]
        if self.mature:
            return  # settled static objects stay static (a passer-by must not drag them along)
        if t - t0 >= CLASSIFY_S:
            disp = math.hypot(x - x0, y - y0)
            if disp > MOVING_DISP and disp / (t - t0) > MOVING_SPEED:
                self.kind = "moving"
            elif self.kind == "unknown":
                self.kind = "static"

    @property
    def mature(self):
        return self.kind == "static" and self.hits >= MATURE_HITS

    @property
    def speed(self):
        if len(self.history) < 2:
            return 0.0
        (t0, x0, y0), (t1, x1, y1) = self.history[0], self.history[-1]
        return math.hypot(x1 - x0, y1 - y0) / max(t1 - t0, 1e-3)


class NewObjectDetector(Node):
    def __init__(self, use_camera=False):
        super().__init__("new_object_detector")
        # simulation clock by default; USE_SIM_TIME=false on the real robot
        self.set_parameters([rclpy.parameter.Parameter(
            "use_sim_time", value=os.environ.get("USE_SIM_TIME", "true").lower() == "true")])
        self.dist_map = None
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(LaserScan, "/scan_filtered", self.on_scan, qos_profile_sensor_data)
        self.use_camera = use_camera
        self.cam = None  # (time, Nx2 map-frame points) of the latest camera frame
        self.cam_hist = []  # cell keys of the last 3 camera frames
        if use_camera:
            self.create_subscription(PointCloud2, "/camera/points", self.on_scan, 5)
        self.pub = self.create_publisher(MarkerArray, "/new_objects", 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tracks = []
        self.archive = []  # moving tracks that left
        self.pending = []  # scans waiting for their TF
        self.create_timer(0.02, self.process_pending)
        out_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results")
        os.makedirs(out_dir, exist_ok=True)
        self.out_file = os.path.abspath(os.path.join(out_dir, "new_objects.json"))
        self.create_timer(3.0, self.write_summary)
        self.get_logger().info("Waiting for /map (learned map) ..." + (" [lidar + camera]" if use_camera else " [lidar]"))

    def on_map(self, msg):
        info = msg.info
        grid = np.array(msg.data, dtype=np.int16).reshape(info.height, info.width)
        occupied = grid > 50
        # distance (m) from every cell to the nearest mapped obstacle
        self.dist_map = ndimage.distance_transform_edt(~occupied) * info.resolution
        self.known = grid >= 0
        self.info = info
        self.get_logger().info(f"Map received: {info.width}x{info.height} @ {info.resolution} m. Detecting...")

    def on_scan(self, scan):
        # A scan usually arrives a few ms before the TF for its timestamp, so queue it
        # and process it from a timer once the transform is available.
        if self.dist_map is None:
            return
        self.pending.append(scan)
        self.pending = self.pending[-8:]

    def process_pending(self):
        still = []
        for scan in self.pending:
            stamp = Time.from_msg(scan.header.stamp)
            if self.tf_buffer.can_transform("map", scan.header.frame_id, stamp):
                tf = self.tf_buffer.lookup_transform("map", scan.header.frame_id, stamp)
                (self.process_cloud if isinstance(scan, PointCloud2) else self.process)(scan, tf)
            else:
                still.append(scan)
        # drop scans whose TF never arrived (older than 0.5 s vs the newest scan)
        if still:
            latest = max(Time.from_msg(s.header.stamp) for s in still)
            still = [s for s in still if (latest - Time.from_msg(s.header.stamp)) < Duration(seconds=0.5)]
        self.pending = still

    def process(self, scan, tf):
        t = Time.from_msg(scan.header.stamp).nanoseconds * 1e-9
        tr, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

        r = np.array(scan.ranges)
        ang = scan.angle_min + np.arange(len(r)) * scan.angle_increment
        valid = np.isfinite(r) & (r > scan.range_min) & (r < min(scan.range_max, MAX_RANGE))
        r, ang = r[valid], ang[valid]
        px = tr.x + r * np.cos(ang + yaw)
        py = tr.y + r * np.sin(ang + yaw)
        if self.cam is not None and abs(self.cam[0] - t) < CAM_MAX_AGE and len(self.cam[1]):
            px = np.concatenate([px, self.cam[1][:, 0]])
            py = np.concatenate([py, self.cam[1][:, 1]])

        info = self.info
        cx = ((px - info.origin.position.x) / info.resolution).astype(int)
        cy = ((py - info.origin.position.y) / info.resolution).astype(int)
        inside = (cx >= 0) & (cy >= 0) & (cx < info.width) & (cy < info.height)
        new = np.zeros(len(px), dtype=bool)
        new[inside] = (self.dist_map[cy[inside], cx[inside]] > MAP_DIST) & self.known[cy[inside], cx[inside]]

        detections = self.cluster(px, py, new)
        self.associate(detections, t)
        self.publish(scan.header.stamp)

    def process_cloud(self, msg, tf):
        """Camera points (base_link) -> map-frame xy, kept until the next scan fuses them."""
        pts = np.frombuffer(msg.data, np.float32).reshape(-1, 3)
        pts = pts[(pts[:, 2] >= CAM_MIN_H) & (pts[:, 2] <= CAM_MAX_H)
                  & (np.hypot(pts[:, 0], pts[:, 1]) <= CAM_MAX_RANGE)]
        tr, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        xy = np.column_stack([tr.x + c * pts[:, 0] - s * pts[:, 1], tr.y + s * pts[:, 0] + c * pts[:, 1]])
        # one point per 5 cm cell, so dense camera data doesn't swamp the lidar points
        k = np.floor(xy / 0.05).astype(np.int64) + (1 << 30)
        keys, idx = np.unique((k[:, 0] << 32) | k[:, 1], return_index=True)
        xy = xy[idx]
        # temporal consistency: keep cells also seen in the previous frames (noise flickers, objects don't)
        self.cam_hist = (self.cam_hist + [keys])[-3:]
        if len(self.cam_hist) >= CAM_PERSIST:
            count = sum(np.isin(keys, h).astype(int) for h in self.cam_hist)
            xy = xy[count >= CAM_PERSIST]
        else:
            xy = xy[:0]
        self.cam = (Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, xy)

    @staticmethod
    def cluster(px, py, new):
        """Euclidean clustering of the 'new' points (joins e.g. the 4 legs of a chair)."""
        idx = np.nonzero(new)[0]
        if len(idx) < MIN_POINTS:
            return []
        pts = np.column_stack([px[idx], py[idx]])
        pairs = cKDTree(pts).query_pairs(CLUSTER_GAP, output_type="ndarray")
        n = len(pts)
        graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(n, n)) if len(pairs) \
            else coo_matrix((n, n))
        _, labels = connected_components(graph, directed=False)
        dets = []
        for lab in np.unique(labels):
            c = pts[labels == lab]
            if len(c) < MIN_POINTS:
                continue
            size = max(float(np.hypot(*(c.max(0) - c.min(0)))), 0.1)
            dets.append((float(c[:, 0].mean()), float(c[:, 1].mean()), size))
        return dets

    def associate(self, dets, t):
        used = set()
        for x, y, size in dets:
            best, bd = None, MATCH_DIST
            for tr in self.tracks:
                # A moving object gets at most one detection per scan; a static object may get
                # several (its parts, e.g. chair legs, can show up as separate clusters).
                if tr.id in used and tr.kind != "static":
                    continue
                d = math.hypot(tr.x - x, tr.y - y)
                if tr.mature and d > MATURE_MATCH:
                    continue
                if d < bd:
                    best, bd = tr, d
            if best is None:
                best = Track(x, y, size, t)
                self.tracks.append(best)
            else:
                best.update(x, y, size, t)
            used.add(best.id)
            if not best.reported and best.hits >= CONFIRM_HITS and best.kind == "static":
                # another view of an object we already know -> fold it in silently
                known = next((o for o in self.tracks if o is not best and o.reported and o.kind == "static"
                              and math.hypot(o.x - best.x, o.y - best.y) < 0.5), None)
                if known:
                    known.hits += best.hits
                    best.dead = True
                    continue
            if not best.reported and best.hits >= CONFIRM_HITS and best.kind != "unknown":
                best.reported = True
                self.get_logger().info(
                    f"NEW {best.kind.upper():6s} object #{best.id} at ({best.x:.2f}, {best.y:.2f}), "
                    f"size ~{best.size:.2f} m" + (f", speed {best.speed:.2f} m/s" if best.kind == "moving" else ""))
            elif best.reported and best.kind == "moving" and not best.moving_logged:
                # was first reported as static, has now started moving
                self.get_logger().info(f"Object #{best.id} is now MOVING ({best.speed:.2f} m/s)")
            if best.kind == "moving":
                best.moving_logged = True

        # drop stale tracks: unconfirmed noise quickly, moving objects after MOVING_LOST_S.
        # Static objects are kept (they are remembered even when out of view).
        keep = []
        for tr in self.tracks:
            age = t - tr.last_seen
            if getattr(tr, "dead", False):
                continue
            if not tr.reported and age > 1.0:
                continue
            if tr.kind == "moving" and age > MOVING_LOST_S:
                self.archive.append(tr)
                continue
            keep.append(tr)
        # merge static tracks that drifted onto each other
        merged = []
        for tr in keep:
            dup = next((m for m in merged if m.kind == tr.kind == "static"
                        and math.hypot(m.x - tr.x, m.y - tr.y) < 0.4), None)
            if dup:
                dup.hits += tr.hits
            else:
                merged.append(tr)
        self.tracks = merged

    def publish(self, stamp):
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for tr in self.tracks:
            if not tr.reported:
                continue
            moving = tr.kind == "moving"
            m = Marker()
            m.header.frame_id, m.header.stamp = "map", stamp
            m.ns, m.id, m.type = "objects", tr.id, Marker.CYLINDER
            m.pose.position.x, m.pose.position.y, m.pose.position.z = tr.x, tr.y, 0.25
            m.pose.orientation.w = 1.0
            d = max(tr.size, 0.25)
            m.scale.x, m.scale.y, m.scale.z = d, d, 0.5
            m.color.r, m.color.g, m.color.b, m.color.a = (1.0, 0.1, 0.1, 0.8) if moving else (1.0, 0.6, 0.0, 0.8)
            arr.markers.append(m)

            txt = Marker()
            txt.header = m.header
            txt.ns, txt.id, txt.type = "labels", tr.id, Marker.TEXT_VIEW_FACING
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = tr.x, tr.y, 0.8
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.3
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            txt.text = f"#{tr.id} {tr.kind}" + (f" {tr.speed:.1f}m/s" if moving else "")
            arr.markers.append(txt)

            if moving and len(tr.history) > 1:
                trail = Marker()
                trail.header = m.header
                trail.ns, trail.id, trail.type = "trails", tr.id, Marker.LINE_STRIP
                trail.pose.orientation.w = 1.0
                trail.scale.x = 0.05
                trail.color.r, trail.color.a = 1.0, 1.0
                trail.points = [Point(x=h[1], y=h[2], z=0.05) for h in tr.history]
                arr.markers.append(trail)
        self.pub.publish(arr)

    def write_summary(self):
        def row(tr, active):
            return {"id": tr.id, "type": tr.kind, "x": round(tr.x, 2), "y": round(tr.y, 2),
                    "size_m": round(tr.size, 2), "detections": tr.hits,
                    "first_seen_s": round(tr.first_seen, 1), "last_seen_s": round(tr.last_seen, 1),
                    "currently_tracked": active}
        objs = [row(t, True) for t in self.tracks if t.reported] + [row(t, False) for t in self.archive]
        with open(self.out_file, "w") as f:
            json.dump({"updated": time.strftime("%H:%M:%S"),
                       "static_count": sum(o["type"] == "static" for o in objs),
                       "moving_count": sum(o["type"] == "moving" for o in objs),
                       "objects": objs}, f, indent=2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", action="store_true", help="also use the depth-camera points (/camera/points)")
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = NewObjectDetector(use_camera=args.camera)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.write_summary()
        node.get_logger().info(f"Summary written to {node.out_file}")
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
