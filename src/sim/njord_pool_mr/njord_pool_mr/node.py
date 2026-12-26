"""Passive ROS 2 pool overlay. No command, clock or localization publishers."""

import json
from collections import deque
from math import atan2, cos, degrees, radians, sin
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from matplotlib.colors import to_rgb
from perception_interfaces.msg import BuoyDetection, BuoyDetectionArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from tf2_ros import (
    Buffer,
    StaticTransformBroadcaster,
    TransformException,
    TransformListener,
)
from visualization_msgs.msg import Marker, MarkerArray

from .model import BUOYS, COLORS, clearance, pose, read, rotation, scan, shape, validate


def transform(msg):
    q, p = msg.rotation, msg.translation
    return np.array([p.x, p.y, p.z]), Rotation.from_quat([q.x, q.y, q.z, q.w])


def append_cloud(msg, xyz):
    """Append to unorganized little-endian Livox data, retaining real point bytes."""
    if (
        msg.height != 1
        or msg.is_bigendian
        or msg.row_step != msg.width * msg.point_step
    ):
        raise ValueError("Unsupported cloud layout")
    extra = np.zeros(len(xyz), dtype=pc.dtype_from_fields(msg.fields, msg.point_step))
    for field, values in zip("xyz", xyz.T):
        extra[field] = values
    if "intensity" in extra.dtype.names:
        extra["intensity"] = 100
    msg.data.frombytes(extra.tobytes())
    msg.width += len(xyz)
    msg.row_step = msg.width * msg.point_step
    return msg


class Pool(Node):
    def __init__(self):
        super().__init__("pool_mr")

        def param(k, v):
            return self.declare_parameter(k, v).value

        pool = read(param("pool", ""))
        self.scene = read(param("scenario", ""))
        validate(pool, self.scene)
        self.size = np.array(pool["size"], float)
        self.preview = param("preview", True)
        self.frame = "mr_pool_preview" if self.preview else "pool"
        self.base = param("base_frame", "base_link")
        self.margin = param("margin", 1.5)
        self.radius = param("radius", 1.0)
        if not 0 < self.radius <= self.margin:
            raise ValueError("Require 0 < radius <= margin")
        path = param("log_path", "")
        self.log = Path(path).open("x", buffering=1) if path else None  # noqa: SIM115
        prefix = "/mr/preview" if self.preview else "/mr"
        self.markers = self.create_publisher(MarkerArray, prefix + "/markers", 1)
        self.cloud = self.create_publisher(PointCloud2, prefix + "/points", 1)
        self.dets = self.create_publisher(
            BuoyDetectionArray, prefix + "/buoy_detections_3d", 1
        )
        self.status = self.create_publisher(String, prefix + "/status", 1)
        if not self.preview:
            if pool["parent"] == "mr_preview":
                raise ValueError("Live mode requires surveyed pool YAML")
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.broadcaster = StaticTransformBroadcaster(self)
            tf = TransformStamped()
            tf.header.frame_id = pool["parent"]
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.child_frame_id = self.frame
            p, q = tf.transform.translation, tf.transform.rotation
            p.x, p.y, p.z = map(float, pool["origin"])
            half = radians(pool["yaw_deg"]) / 2
            q.z, q.w = sin(half), cos(half)
            self.broadcaster.sendTransform(tf)
            self.merged = self.create_publisher(PointCloud2, "/mr/merged_points", 1)
            self.pending = deque()
            self.create_timer(0.02, self.flush)
            self.create_subscription(
                PointCloud2, "/livox/lidar", self.merge, qos_profile_sensor_data
            )
        self.previous_pose = None
        self.start = None
        self.create_service(Trigger, prefix + "/restart", self.restart)
        self.create_timer(0.1, self.tick)

    def restart(self, request, response):
        self.start = self.get_clock().now()
        response.success = True
        return response

    def polygons(self, stamp):
        elapsed = max(0.0, (stamp - self.start).nanoseconds * 1e-9)
        return [shape(o, elapsed) for o in self.scene["objects"]]

    def merge(self, msg):
        self.pending.append(msg)
        self.flush()

    def flush(self):
        # GLIM often publishes poses just after their corresponding scan.
        while self.pending:
            msg = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            age = (self.get_clock().now() - stamp).nanoseconds
            if self.start and stamp >= self.start and -50_000_000 <= age < 500_000_000:
                try:
                    tf = self.buffer.lookup_transform(
                        self.frame, msg.header.frame_id, stamp
                    )
                    p, r = transform(tf.transform)
                    xyz = scan(self.polygons(stamp), p[:2])
                    if len(xyz):
                        append_cloud(msg, r.inv().apply(xyz - p))
                except TransformException as e:
                    if age < 150_000_000 and len(self.pending) < 4:
                        return
                    self.get_logger().warning(str(e), throttle_duration_sec=3.0)
                except ValueError as e:
                    self.get_logger().warning(str(e), throttle_duration_sec=3.0)
            self.merged.publish(self.pending.popleft())

    def report(self, **data):
        line = json.dumps(data, allow_nan=False)
        self.status.publish(String(data=line))
        if self.log:
            print(line, file=self.log)

    def tick(self):
        now = self.get_clock().now()
        if self.preview:
            xy = np.array([2.0, self.size[1] / 2])
            yaw = 0.0
            stamp = now
        else:
            try:
                tf = self.buffer.lookup_transform(self.frame, self.base, Time())
                stamp = Time.from_msg(tf.header.stamp)
                if not -50_000_000 <= (now - stamp).nanoseconds <= 500_000_000:
                    raise ValueError("Stale base TF")
                pos, rot = transform(tf.transform)
                xy = pos[:2]
                axis = rot.apply([1, 0, 0])
                yaw = atan2(axis[1], axis[0])
            except (TransformException, ValueError) as e:
                self.report(valid=False, reason=str(e))
                return
        if self.start is None or now < self.start:
            self.start = now
            self.previous_pose = None
        t = (now - self.start).nanoseconds * 1e-9
        polys = self.polygons(now)
        header = Header(stamp=now.to_msg(), frame_id=self.frame)
        markers = MarkerArray()

        def draw(kind, center, size, color, angle=0.0, label=""):
            m = Marker(header=header, id=len(markers.markers), type=kind, text=label)
            m.lifetime.nanosec = 400000000
            m.pose.position = Point(
                x=float(center[0]), y=float(center[1]), z=0.8 if label else 0.25
            )
            m.pose.orientation.z, m.pose.orientation.w = sin(angle / 2), cos(angle / 2)
            m.scale.x, m.scale.y = map(float, size)
            m.scale.z = 0.5
            m.color.r, m.color.g, m.color.b = to_rgb(color)
            m.color.a = 0.9
            markers.markers.append(m)
            return m

        edge = draw(Marker.LINE_STRIP, [0, 0], [0.06, 0], "cyan")
        w, h = self.size
        edge.points = [
            Point(x=float(x), y=float(y))
            for x, y in [(0, 0), (w, 0), (w, h), (0, h), (0, 0)]
        ]
        draw(Marker.ARROW, xy, [1, 0.3], "magenta", yaw)
        dets = BuoyDetectionArray(header=header)
        for obj in self.scene["objects"]:
            kind = obj["type"]
            center, angle = pose(obj, t)
            buoy = kind in BUOYS
            draw(
                Marker.CYLINDER if buoy else Marker.CUBE,
                center,
                obj.get("size", [0.45, 0.45]),
                COLORS[kind],
                angle,
            )
            draw(Marker.TEXT_VIEW_FACING, center, [0.1, 0.1], "white", label=kind)
            dx, dy = (center - xy) @ rotation(yaw)
            if buoy and abs(atan2(dy, dx)) <= radians(55) and np.hypot(dx, dy) <= 20:
                dets.detections.append(
                    BuoyDetection(
                        class_id=BUOYS.index(kind),
                        confidence=1.0,
                        position=Point(x=float(center[0]), y=float(center[1]), z=0.25),
                        position_source=BuoyDetection.POSITION_LIDAR_FUSED,
                    )
                )
        wall = min(*xy, *(self.size - xy))
        distances = [float(clearance(poly, xy) - self.radius) for poly in polys]
        metrics = {
            "valid": True,
            "t": t,
            "xy": xy.tolist(),
            "yaw_deg": degrees(yaw),
            "boundary_m": float(wall),
            "warning": bool(wall <= self.margin),
            "clearance_m": distances,
            "collision": any(d <= 0 for d in distances),
        }
        if self.previous_pose is not None:
            previous_stamp, previous_xy = self.previous_pose
            dt = (stamp - previous_stamp).nanoseconds * 1e-9
            if 0 < dt <= 0.5:
                metrics["speed_mps"] = float(np.linalg.norm(xy - previous_xy) / dt)
        self.previous_pose = stamp, xy
        if "goal" in self.scene:
            x, y, a = self.scene["goal"]
            draw(Marker.ARROW, [x, y], [1, 0.25], "cyan", radians(a))
            metrics.update(
                goal_error_m=((xy - [x, y]) @ rotation(radians(a))).tolist(),
                yaw_error_deg=(degrees(yaw) - a + 180) % 360 - 180,
            )
        self.report(**metrics)
        self.markers.publish(markers)
        self.dets.publish(dets)
        self.cloud.publish(
            pc.create_cloud_xyz32(header, scan(polys, xy).astype(np.float32))
        )


def main():
    rclpy.init()
    try:
        node = Pool()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if node.log:
                node.log.close()
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
