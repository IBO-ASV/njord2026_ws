import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2

class VrxSensorAdapter(Node):
    """Relay VRX IMU/LiDAR and anchor GNSS at Task 1 waypoint 1."""
    def __init__(self):
        super().__init__("vrx_sensor_adapter")
        for name, default in [
            ("gps_origin_lat", 0.0), ("gps_origin_lon", 0.0),
            ("gps_input_topic", "/wamv/sensors/gps/gps/fix"),
            ("gps_output_topic", "/sensor/vehicle_gnss/fix/raw"),
            ("imu_input_topic", "/wamv/sensors/imu/imu/data"),
            ("imu_output_topic", "/wit/imu"),
            ("pointcloud_input_topic", "/wamv/sensors/lidars/lidar_wamv_sensor/points"),
            ("pointcloud_output_topic", "/livox/lidar"),
            ("costmap_pointcloud_topic", "/sim_obstacles"),
        ]:
            self.declare_parameter(name, default)
        p = lambda n: self.get_parameter(n).value
        self.target_lat, self.target_lon = float(p("gps_origin_lat")), float(p("gps_origin_lon"))
        self.source_origin = None
        self.gps_pub = self.create_publisher(NavSatFix, str(p("gps_output_topic")), qos_profile_sensor_data)
        self.imu_pub = self.create_publisher(Imu, str(p("imu_output_topic")), qos_profile_sensor_data)
        self.cloud_pubs = [
            self.create_publisher(PointCloud2, str(p(n)), qos_profile_sensor_data)
            for n in ("pointcloud_output_topic", "costmap_pointcloud_topic")
        ]
        self.create_subscription(NavSatFix, str(p("gps_input_topic")), self.on_gps, qos_profile_sensor_data)
        self.create_subscription(Imu, str(p("imu_input_topic")), self.imu_pub.publish, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, str(p("pointcloud_input_topic")), self.on_cloud, qos_profile_sensor_data)

    def on_gps(self, msg):
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        if self.source_origin is None:
            self.source_origin = (msg.latitude, msg.longitude, msg.altitude)
            self.get_logger().info(
                f"GNSS origin anchored to Task 1 WP1 ({self.target_lat:.8f}, {self.target_lon:.8f}); route deltas preserved."
            )
        lat0, lon0, alt0 = self.source_origin
        out = NavSatFix()
        out.header, out.status = msg.header, msg.status
        out.latitude = self.target_lat + msg.latitude - lat0
        dlon = msg.longitude - lon0
        if dlon > 180.0: dlon -= 360.0
        if dlon < -180.0: dlon += 360.0
        out.longitude = self.target_lon + dlon
        out.altitude = msg.altitude - alt0
        out.position_covariance = msg.position_covariance
        out.position_covariance_type = msg.position_covariance_type
        self.gps_pub.publish(out)

    def on_cloud(self, msg):
        for pub in self.cloud_pubs:
            pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = VrxSensorAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
