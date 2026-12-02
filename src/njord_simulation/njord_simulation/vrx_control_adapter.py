import math
import time
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray, Float64
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

class VrxControlAdapter(Node):
    """Bridge Njord [RR, RL, FR, FL] forces and VRX truth pose."""
    def __init__(self):
        super().__init__("vrx_control_adapter")
        for key, val in (("world_x", -532.0), ("world_y", 162.0), ("world_yaw", 0.0)):
            self.declare_parameter(key, val)
        self.declare_parameter("odometry_topic", "/vrx/ground_truth_odometry")
        self.declare_parameter("publish_odom", True)
        self.declare_parameter("force_scale", 5.0)
        self.publish_odom = bool(self.get_parameter("publish_odom").value)
        self.force_scale = float(self.get_parameter("force_scale").value)
        self.force_pubs = [
            self.create_publisher(Float64, f"/wamv/thrusters/{side}/thrust", 10)
            for side in ("right_rear", "left_rear", "right_front", "left_front")
        ]
        self.create_subscription(Float32MultiArray, "/thruster_command", self.on_forces, 10)
        self.create_subscription(Odometry, self.get_parameter("odometry_topic").value, self.on_odometry, qos_profile_sensor_data)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.tf_pub = TransformBroadcaster(self)
        self.static_tf_pub = StaticTransformBroadcaster(self)
        self.prev = None
        self.prev_world = None
        self.last_log = 0.0
        fixed = TransformStamped()
        fixed.header.stamp = self.get_clock().now().to_msg()
        fixed.header.frame_id = "map"
        fixed.child_frame_id = "odom"
        fixed.transform.rotation.w = 1.0
        self.static_tf_pub.sendTransform(fixed)

    def on_forces(self, msg):
        if len(msg.data) < 4:
            self.get_logger().error(f"Expected 4 thruster forces, got {len(msg.data)}")
            return
        # The Njord driver already compensates the reverse-mounted RR/FL
        # propellers. RR and FR axes match VRX X directly; RL and FL model
        # axes are opposite, so invert only those two channels.
        vrx_forces = [msg.data[0], -msg.data[1], msg.data[2], -msg.data[3]]
        for pub, force in zip(self.force_pubs, vrx_forces):
            out = Float64()
            out.data = float(force) * self.force_scale
            pub.publish(out)
        now = time.monotonic()
        if now - self.last_log > 2.0:
            peak = max(abs(float(value)) for value in vrx_forces)
            if peak > 0.05:
                self.get_logger().info(
                    "Nonzero Njord forces [RR, RL, FR, FL] -> VRX: " +
                    ", ".join(f"{float(value):.1f}" for value in vrx_forces) + " N")
            self.last_log = now

    def on_odometry(self, msg):
        if not self.publish_odom:
            return
        wx = float(self.get_parameter("world_x").value)
        wy = float(self.get_parameter("world_y").value)
        xw, yw = msg.pose.pose.position.x, msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw_world = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y*q.y + q.z*q.z))
        wyaw = float(self.get_parameter("world_yaw").value)
        dx, dy = xw - wx, yw - wy
        c, s = math.cos(wyaw), math.sin(wyaw)
        x, y = c * dx + s * dy, -s * dx + c * dy
        yaw = math.atan2(math.sin(yaw_world - wyaw), math.cos(yaw_world - wyaw))
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()
        now_sec = stamp.sec + stamp.nanosec * 1e-9
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.position.z = msg.pose.pose.position.z
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        if self.prev:
            t0, x0, y0, yaw0 = self.prev
            dt = max(1e-3, now_sec - t0)
            # Odometry.twist is expressed in child_frame_id (base_link),
            # while pose deltas above are in the parent odom frame. Rotate the
            # world-frame velocity into the hull frame before feeding Nav2/EKF.
            vx_odom, vy_odom = (x - x0) / dt, (y - y0) / dt
            odom.twist.twist.linear.x = math.cos(yaw) * vx_odom + math.sin(yaw) * vy_odom
            odom.twist.twist.linear.y = -math.sin(yaw) * vx_odom + math.cos(yaw) * vy_odom
            odom.twist.twist.angular.z = math.atan2(math.sin(yaw-yaw0), math.cos(yaw-yaw0)) / dt
        self.prev = (now_sec, x, y, yaw)
        self.odom_pub.publish(odom)
        if not hasattr(self, "_odom_seen"):
            self._odom_seen = True
            self.get_logger().info(
                f"Publishing local VRX truth odometry from world pose ({xw:.2f}, {yw:.2f}) -> ({x:.2f}, {y:.2f}, {yaw:.2f})"
            )
        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = "base_link"
        transform.transform.translation.x, transform.transform.translation.y = x, y
        transform.transform.translation.z = msg.pose.pose.position.z
        transform.transform.rotation = odom.pose.pose.orientation
        self.tf_pub.sendTransform(transform)

def main(args=None):
    rclpy.init(args=args)
    node = VrxControlAdapter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
