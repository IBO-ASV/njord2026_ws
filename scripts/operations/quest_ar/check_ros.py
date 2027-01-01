"""Run without a vessel on an isolated localhost ROS domain."""
import math
import os
import time

os.environ.update(ROS_DOMAIN_ID='119', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                  RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
for key in ('ROS_STATIC_PEERS', 'CYCLONEDDS_URI', 'ROS_LOCALHOST_ONLY'):
    os.environ.pop(key, None)

import rclpy
from geometry_msgs.msg import TransformStamped, Point
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker
from server import Feed, demo, subscribe

angles = {round(math.degrees(math.atan2(y, x))) % 360 for x, y, _ in demo()["cloud"]}
assert len(angles) == 360

feed = Feed()
node, listener = subscribe(feed)
tf = TransformBroadcaster(node)
msg = TransformStamped(child_frame_id='base_link')
msg.header.frame_id = 'odom'
msg.transform.translation.x = 4.
msg.transform.rotation.w = 1.
cloud = create_cloud_xyz32(Header(frame_id='odom'), [[1., 2., 3.]])
pub = node.create_publisher(type(cloud), '/gui/livox/splat_map', 1)
plan = Marker(type=Marker.LINE_STRIP, points=[Point(),Point(x=2.)])
plan.header.frame_id = 'base_link'
plan.pose.orientation.w = 1.
line = node.create_publisher(Marker, '/planned_path_marker', 1)
try:
    for _ in range(50):
        msg.header.stamp = node.get_clock().now().to_msg()
        tf.sendTransform(msg)
        pub.publish(cloud)
        line.publish(plan)
        for _ in range(6):
            rclpy.spin_once(node, timeout_sec=.02)
        d = feed.snapshot()
        if len(d)==3:
            break
    assert d['boat'] == [4.,0.,0.,0.], d
    assert d['cloud'] == [[1.,2.,3.]], d
    assert d['plan'] == [[4.,0.,0.],[6.,0.,0.]], d
    time.sleep(3.1)
    assert not feed.snapshot()
    print('PASS cloud, marker, TF and expiry')
finally:
    node.destroy_node()
    rclpy.shutdown()
