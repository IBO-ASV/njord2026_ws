import math
from dataclasses import dataclass
from typing import List, Optional

import yaml
import rclpy
from rclpy.clock import Clock, ClockType
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


@dataclass
class Obstacle:
    name: str
    kind: str
    x: float
    y: float
    yaw: float
    length: float
    width: float
    z_min: float
    z_max: float
    radius: float = 0.0
    motion: Optional[dict] = None


class VrxScenePointcloud(Node):
    """Low-cost, scene-derived 3D LiDAR substitute for WSL headless VRX.

    The full profile uses Gazebo's GPU LiDAR. This node is used only by the
    wsl_light profile and ray-casts the configured scenario geometry into the
    same PointCloud2 topic consumed by the Njord Livox adapter.
    """

    def __init__(self):
        super().__init__("vrx_scene_pointcloud")
        self.declare_parameter("scenario_file", "")
        self.declare_parameter("origin_x", 0.0)
        self.declare_parameter("origin_y", 0.0)
        self.declare_parameter("primary_world_x", 0.0)
        self.declare_parameter("primary_world_y", 0.0)
        self.declare_parameter("primary_yaw", 0.0)
        self.declare_parameter("topic", "/wamv/sensors/lidars/lidar_wamv_sensor/points")
        self.declare_parameter("update_rate_hz", 2.0)
        self.declare_parameter("max_range_m", 45.0)
        self.declare_parameter("horizontal_samples", 360)
        self.declare_parameter("vertical_samples", 8)
        self.declare_parameter("sensor_x", 0.5)
        self.declare_parameter("sensor_z", 1.6)
        self.declare_parameter("motion_start_offset_s", 0.0)
        self.origin_x = float(self.get_parameter("origin_x").value)
        self.origin_y = float(self.get_parameter("origin_y").value)
        self.primary_x = float(self.get_parameter("primary_world_x").value)
        self.primary_y = float(self.get_parameter("primary_world_y").value)
        self.primary_yaw = float(self.get_parameter("primary_yaw").value)
        self.max_range = float(self.get_parameter("max_range_m").value)
        self.horizontal_samples = max(180, int(self.get_parameter("horizontal_samples").value))
        self.vertical_samples = max(4, int(self.get_parameter("vertical_samples").value))
        self.sensor_x = float(self.get_parameter("sensor_x").value)
        self.sensor_z = float(self.get_parameter("sensor_z").value)
        self.motion_start_offset_s = max(0.0, float(self.get_parameter("motion_start_offset_s").value))
        self.x = self.y = self.yaw = 0.0
        self._start_sim = self.get_clock().now().nanoseconds * 1e-9
        self._obstacles = self._load_obstacles(str(self.get_parameter("scenario_file").value))
        self._fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="ring", offset=16, datatype=PointField.UINT16, count=1),
        ]
        # One RELIABLE publisher serves reliable and sensor-data subscribers.
        self._pubs = [
            self.create_publisher(PointCloud2, str(self.get_parameter("topic").value), 10)
        ]
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        rate = max(0.2, float(self.get_parameter("update_rate_hz").value))
        self.create_timer(1.0 / rate, self._publish, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._reported = False
        self._frame_count = 0
        names = ", ".join(item.name for item in self._obstacles)
        self.get_logger().info(
            f"Scene LiDAR ready: {len(self._obstacles)} configured objects "
            f"({names}); {self.horizontal_samples}x{self.vertical_samples} rays, "
            f"range={self.max_range:.1f} m"
        )

    def _map_xy(self, x, y):
        dx = self.origin_x + float(x) - self.primary_x
        dy = self.origin_y + float(y) - self.primary_y
        c, s = math.cos(self.primary_yaw), math.sin(self.primary_yaw)
        return c * dx + s * dy, -s * dx + c * dy

    def _load_obstacles(self, path):
        if not path:
            return []
        with open(path, encoding="utf-8") as stream:
            scenario = yaml.safe_load(stream) or {}
        out = []
        for item in scenario.get("buoys", []):
            x, y = self._map_xy(*item.get("xyz", [0.0, 0.0, 0.0])[:2])
            out.append(Obstacle(str(item["name"]), "buoy", x, y,
                                float(item.get("yaw", 0.0)) - self.primary_yaw,
                                0.6, 0.6, 0.0, 0.9, radius=0.3))
        for item in scenario.get("docks", []):
            x, y = self._map_xy(*item.get("xyz", [0.0, 0.0, 0.0])[:2])
            size = item.get("size", [12.0, 3.0, 1.0])
            z = float(item.get("xyz", [0.0, 0.0, 0.0])[2]) or float(size[2]) / 2.0
            out.append(Obstacle(str(item["name"]), "dock", x, y,
                                float(item.get("yaw", 0.0)) - self.primary_yaw,
                                float(size[0]), float(size[1]),
                                z - float(size[2]) / 2.0, z + float(size[2]) / 2.0))
        for item in scenario.get("other_vessels", []):
            x, y = self._map_xy(*item.get("xyz", [0.0, 0.0, 0.0])[:2])
            size = item.get("collision_size", [5.0, 2.0, 1.0])
            out.append(Obstacle(str(item["name"]), "vessel", x, y,
                                float(item.get("yaw", 0.0)) - self.primary_yaw,
                                float(size[0]), float(size[1]), 0.0, float(size[2])))
        for item in scenario.get("traffic_vessels", []):
            x, y = self._map_xy(*item.get("xyz", [0.0, 0.0, 0.0])[:2])
            size = item.get("collision_size", [5.0, 2.0, 1.0])
            motion = dict(item.get("motion", {}))
            yaw = float(item.get("yaw", 0.0)) - self.primary_yaw
            out.append(Obstacle(str(item["name"]), "vessel", x, y, yaw,
                                float(size[0]), float(size[1]), 0.0,
                                float(size[2]), motion=motion))
        return out

    def _on_odom(self, msg):
        self.x = float(msg.pose.pose.position.x)
        self.y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    @staticmethod
    def _circle_range(ox, oy, dx, dy, obstacle):
        cx, cy = obstacle.x - ox, obstacle.y - oy
        proj = cx * dx + cy * dy
        disc = proj * proj - (cx * cx + cy * cy - obstacle.radius * obstacle.radius)
        if disc < 0.0:
            return None
        root = math.sqrt(disc)
        t = proj - root
        if t < 0.0:
            t = proj + root
        return t if t >= 0.0 else None

    @staticmethod
    def _box_range(ox, oy, dx, dy, obstacle):
        c, s = math.cos(obstacle.yaw), math.sin(obstacle.yaw)
        rx, ry = ox - obstacle.x, oy - obstacle.y
        rox, roy = c * rx + s * ry, -s * rx + c * ry
        rdx, rdy = c * dx + s * dy, -s * dx + c * dy
        t_min, t_max = -math.inf, math.inf
        for origin, direction, half in (
            (rox, rdx, obstacle.length / 2.0),
            (roy, rdy, obstacle.width / 2.0),
        ):
            if abs(direction) < 1e-9:
                if origin < -half or origin > half:
                    return None
                continue
            a, b = (-half - origin) / direction, (half - origin) / direction
            if a > b:
                a, b = b, a
            t_min, t_max = max(t_min, a), min(t_max, b)
            if t_min > t_max:
                return None
        t = t_min if t_min >= 0.0 else t_max
        return t if t >= 0.0 else None

    def _position_at_time(self, item, elapsed):
        if not item.motion:
            return item.x, item.y, item.yaw
        delay = float(item.motion.get("start_delay_s", 0.0)) + self.motion_start_offset_s
        speed = float(item.motion.get("speed_mps", 1.0))
        duration = float(item.motion.get("duration_s", 30.0))
        distance = min(max(0.0, elapsed - delay) * speed, duration * speed)
        return (item.x + distance * math.cos(item.yaw),
                item.y + distance * math.sin(item.yaw), item.yaw)

    def _publish(self):
        now = self.get_clock().now()
        elapsed = now.nanoseconds * 1e-9 - self._start_sim
        sensor_x = self.x + self.sensor_x * math.cos(self.yaw)
        sensor_y = self.y + self.sensor_x * math.sin(self.yaw)
        sensor_z = self.sensor_z
        c, sn = math.cos(self.yaw), math.sin(self.yaw)
        hits = []
        visible = {}

        def add_point(map_x, map_y, map_z, ring):
            dx, dy = map_x - sensor_x, map_y - sensor_y
            distance = math.hypot(dx, dy)
            if distance > self.max_range:
                return
            bx, by = c * dx + sn * dy, -sn * dx + c * dy
            # Livox is mounted at x=0.5 m and upside down (roll=pi).
            hits.append((bx - self.sensor_x, -by, sensor_z - map_z,
                         80.0, int(ring)))
            return True

        for item in self._obstacles:
            ox, oy, yaw = self._position_at_time(item, elapsed)
            center_range = math.hypot(ox - sensor_x, oy - sensor_y)
            if center_range - max(item.length, item.width) / 2.0 > self.max_range:
                continue
            count = 0
            if item.kind == "buoy":
                # Return the hemisphere facing the vessel at three heights.
                toward_sensor = math.atan2(sensor_y - oy, sensor_x - ox)
                for arc in range(9):
                    phi = toward_sensor - math.pi / 2.0 + math.pi * arc / 8.0
                    px = ox + item.radius * math.cos(phi)
                    py = oy + item.radius * math.sin(phi)
                    for level, fraction in enumerate((0.15, 0.5, 0.85)):
                        pz = item.z_min + fraction * (item.z_max - item.z_min)
                        if add_point(px, py, pz, level * 2):
                            count += 1
            else:
                # Sample only box faces oriented toward the sensor.
                levels = (0.15, 0.5, 0.85)
                faces = [
                    ((1.0, 0.0), item.length, item.width, True),
                    ((-1.0, 0.0), item.length, item.width, True),
                    ((0.0, 1.0), item.width, item.length, False),
                    ((0.0, -1.0), item.width, item.length, False),
                ]
                to_sensor_x, to_sensor_y = sensor_x - ox, sensor_y - oy
                cobj, sobj = math.cos(yaw), math.sin(yaw)
                local_sensor_x = cobj * to_sensor_x + sobj * to_sensor_y
                local_sensor_y = -sobj * to_sensor_x + cobj * to_sensor_y
                for (nx, ny), face_length, span, x_face in faces:
                    if nx * local_sensor_x + ny * local_sensor_y <= 0.0:
                        continue
                    samples = max(3, min(12, int(math.ceil(span / 0.75)) + 1))
                    for idx in range(samples):
                        u = -span / 2.0 + span * idx / max(1, samples - 1)
                        lx, ly = (nx * face_length / 2.0, u) if x_face else (u, ny * face_length / 2.0)
                        px, py = ox + cobj * lx - sobj * ly, oy + sobj * lx + cobj * ly
                        for ring, fraction in enumerate(levels):
                            pz = item.z_min + fraction * (item.z_max - item.z_min)
                            if add_point(px, py, pz, ring * 2):
                                count += 1
            if count:
                visible[item.name] = count

        header = Header()
        header.stamp = now.to_msg()
        header.frame_id = "livox_frame"
        from sensor_msgs_py import point_cloud2
        msg = point_cloud2.create_cloud(header, self._fields, hits)
        for publisher in self._pubs:
            publisher.publish(msg)
        self._frame_count += 1
        if self._frame_count % 10 == 0:
            self.get_logger().info(f"Synthetic LiDAR published {self._frame_count} frames (latest {len(hits)} points).")
        if not self._reported:
            self._reported = True
            detail = ", ".join(f"{name}:{count}" for name, count in sorted(visible.items()))
            self.get_logger().info(
                f"Synthetic LiDAR first frame: {len(hits)} hits; subscribers={self._pubs[0].get_subscription_count()}; "
                f"visible objects: {detail or 'none'}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = VrxScenePointcloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()



