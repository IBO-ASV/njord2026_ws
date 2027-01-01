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
from std_msgs.msg import Header, Float32
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import CompressedImage, Image, NavSatFix
import cv2
import numpy as np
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
jpeg = cv2.imencode('.jpg',np.zeros((12,16,3),np.uint8))[1].tobytes()
compass = PoseWithCovarianceStamped()
compass.pose.pose.orientation.w = 1.
samples = {
    '/ground_video/image/compressed': CompressedImage(data=jpeg),
    '/ground_video/back_cam/image_raw': Image(height=12,width=16,step=48,encoding='rgb8',data=bytes(576)),
    '/sensor/vehicle_gnss/fix/raw': NavSatFix(latitude=35.,longitude=139.),
    '/sensor/vehicle_gnss/compass/raw': compass,
    '/gui/battery_percent': Float32(data=68.),
}
try:
    from mission_interfaces.msg import MissionStatus
    from control_interfaces.msg import ControlState
    from health_interfaces.msg import HealthState
except ImportError:
    pass
else:
    samples['/mission/status'] = MissionStatus(task_id='test', progress=.5)
    samples['/control/state'] = ControlState(emergency_stop=True)
    samples['/health/state'] = HealthState()
samples["/sensor/vehicle_gnss/fix/raw"].status.status = 0
publishers = [(node.create_publisher(type(m),topic,1),m) for topic,m in samples.items()]
line = node.create_publisher(Marker, '/planned_path_marker', 1)
try:
    for _ in range(50):
        msg.header.stamp = node.get_clock().now().to_msg()
        tf.sendTransform(msg)
        pub.publish(cloud)
        for publisher,sample in publishers:
            publisher.publish(sample)
        line.publish(plan)
        for _ in range(24):
            rclpy.spin_once(node, timeout_sec=.02)
        d = feed.snapshot()
        if {'boat','plan','cloud','front','rear','battery','fix','heading'} <= d.keys() and (
                '/mission/status' not in samples or {'mission','health','control'} <= d.keys()):
            break
    assert d['boat'] == [4.,0.,0.,0.], d
    assert d['cloud'] == [[1.,2.,3.]], d
    assert d['plan'] == [[4.,0.,0.],[6.,0.,0.]], d
    assert d['fix']==[35.,139.] and d['battery']==68 and d['heading']==90
    assert feed.images['front'][1]==jpeg and feed.images['rear'][1].startswith(b'\xff\xd8')
    if '/mission/status' in samples:
        assert d['mission']['progress']==50 and d['control']['stop']
    time.sleep(3.1)
    assert not feed.snapshot()
    print('PASS cloud, marker, TF and expiry')
finally:
    node.destroy_node()
    rclpy.shutdown()
