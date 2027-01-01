"""Convert GLIM IMU pose/world velocity into planar base-link odometry.

Angular velocity is estimated from stamped base yaw because the installed
GLIM publisher leaves angular twist zero.
"""
import math
import numpy as np
from .cloud_ops import quaternion_to_rotation_matrix


_LEGACY_BASE_FROM_LIVOX = (np.array([0.5, 0.0, 0.8]), np.diag([1.0, -1.0, -1.0]))


def convert_state(position, quaternion, world_velocity, yaw_rate,
                  base_from_livox=_LEGACY_BASE_FROM_LIVOX):
    q = np.asarray(quaternion, dtype=float)
    q /= np.linalg.norm(q)
    rotation = quaternion_to_rotation_matrix(*q)
    # Compose GLIM's world_from_livox with the inverse of the fixed mount.
    mount_translation, mount_rotation = base_from_livox
    base_rotation = rotation @ mount_rotation.T
    lever_world = -base_rotation @ mount_translation
    base_position = np.asarray(position) + lever_world
    yaw = math.atan2(base_rotation[1, 0], base_rotation[0, 0])
    base_world_velocity = np.asarray(world_velocity) + np.cross([0, 0, yaw_rate], lever_world)
    c, s = math.cos(yaw), math.sin(yaw)
    velocity = np.array([c*base_world_velocity[0]+s*base_world_velocity[1],
                         -s*base_world_velocity[0]+c*base_world_velocity[1], 0.0])
    return base_position, yaw, velocity


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster
    from tf2_ros import Buffer, TransformException, TransformListener

    class Adapter(Node):
        def __init__(self):
            super().__init__('glim_base_odom_adapter')
            self.last = None
            self.lidar_mount_roll = self.declare_parameter('lidar_mount_roll', math.pi).value
            self.declare_parameter('publish_tf', False)
            self.tf_broadcaster = TransformBroadcaster(self) if self.get_parameter('publish_tf').value else None
            c, s = math.cos(self.lidar_mount_roll), math.sin(self.lidar_mount_roll)
            self.base_from_livox = (_LEGACY_BASE_FROM_LIVOX[0], np.array([[1.,0.,0.],[0.,c,-s],[0.,s,c]]))
            if self.declare_parameter('use_livox_mount_tf', False).value:
                self.base_from_livox = None
                self.tf_buffer = Buffer()
                self.tf_listener = TransformListener(self.tf_buffer, self)
            self.pub = self.create_publisher(Odometry, '/glim_base/odom', 20)
            self.sub = self.create_subscription(Odometry, '/glim_ros/odom', self.callback, qos_profile_sensor_data)

        def callback(self, msg):
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            v = msg.twist.twist.linear
            values = [p.x,p.y,p.z,q.x,q.y,q.z,q.w,v.x,v.y,v.z]
            if not all(math.isfinite(x) for x in values) or sum(x*x for x in values[3:7]) < 1e-12:
                return
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.base_from_livox is None:
                try:
                    mount = self.tf_buffer.lookup_transform('base_link', 'livox_frame', Time())
                except TransformException:
                    self.get_logger().warning(
                        'Waiting for the base_link to livox_frame mounting transform',
                        throttle_duration_sec=5.0)
                    return
                t = mount.transform.translation
                r = mount.transform.rotation
                self.base_from_livox = (
                    np.array([t.x, t.y, t.z]),
                    quaternion_to_rotation_matrix(r.x, r.y, r.z, r.w),
                )
            _, yaw, _ = convert_state(
                values[:3], values[3:7], values[7:], 0.0, self.base_from_livox)
            rate = 0.0
            if self.last is not None:
                dt = stamp - self.last[0]
                if dt <= 0:
                    self.last = None
                    return
                if dt <= 0.5:
                    delta = math.atan2(math.sin(yaw-self.last[1]), math.cos(yaw-self.last[1]))
                    rate = delta/dt
            self.last = stamp, yaw
            position, yaw, velocity = convert_state(
                values[:3], values[3:7], values[7:], rate, self.base_from_livox)
            out = Odometry()
            out.header = msg.header
            out.child_frame_id = 'base_link'
            out.pose.pose.position.x, out.pose.pose.position.y = float(position[0]),float(position[1])
            out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
            out.twist.twist.linear.x, out.twist.twist.linear.y = float(velocity[0]),float(velocity[1])
            out.twist.twist.angular.z = rate
            for i, variance in [(0,0.0025),(7,0.0025),(14,1e3),(21,1e3),(28,1e3),(35,0.0025)]:
                out.pose.covariance[i] = variance
            for i, variance in [(0,0.01),(7,0.01),(14,1e3),(21,1e3),(28,1e3),(35,0.01)]:
                out.twist.covariance[i] = variance
            self.pub.publish(out)
            if self.tf_broadcaster is not None:
                transform = TransformStamped()
                transform.header = out.header
                transform.child_frame_id = out.child_frame_id
                transform.transform.translation.x = out.pose.pose.position.x
                transform.transform.translation.y = out.pose.pose.position.y
                transform.transform.rotation = out.pose.pose.orientation
                self.tf_broadcaster.sendTransform(transform)

    rclpy.init(args=args)
    node = Adapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.try_shutdown()
