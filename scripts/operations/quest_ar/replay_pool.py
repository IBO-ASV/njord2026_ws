"""Replay only the first 12 seconds of survey LiDAR on an isolated ROS domain."""
import itertools
import os
from pathlib import Path
import sys

import numpy as np
import rclpy
import rosbag2_py as bag
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation, Slerp
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy, create_cloud_xyz32
from std_msgs.msg import Header


def scans(root):
    path = root / 'outputs/start_corner/rim_z0/traj_lidar.txt'
    track = np.loadtxt(path)
    rotations = Slerp(track[:, 0], Rotation.from_quat(track[:, 4:]))
    yaw = rotations(track[0, 0]).as_euler('ZYX')[0]
    start = Rotation.from_euler('z', -yaw)
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(root / 'bag'), storage_id='mcap'),
                bag.ConverterOptions('', ''))
    reader.set_filter(bag.StorageFilter(topics=['/tf_static', '/livox/lidar']))
    mount = None
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic == '/tf_static':
            for tf in deserialize_message(raw, TFMessage).transforms:
                if tf.header.frame_id == 'livox_frame' and tf.child_frame_id == 'base_link':
                    p, q = tf.transform.translation, tf.transform.rotation
                    mount = [p.x,p.y,p.z], Rotation.from_quat([q.x,q.y,q.z,q.w])
            continue
        msg = deserialize_message(raw, PointCloud2)
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9 + .05
        if t > track[0, 0] + 13:
            return
        points = read_points_numpy(msg, field_names=['x','y','z'], skip_nans=True)[::6]
        points = points[np.linalg.norm(points, axis=1) > .5]
        position = [np.interp(t, track[:, 0], axis) for axis in track[:, 1:4].T]
        lidar = start * rotations(t)
        origin = start.apply(position - track[0, 1:4])
        local = lidar.apply(points) + origin
        pose = None
        if mount is not None:
            pose = TransformStamped(header=Header(frame_id='odom'), child_frame_id='base_link')
            p, q = pose.transform.translation, pose.transform.rotation
            p.x, p.y, p.z = (lidar.apply(mount[0]) + origin).tolist()
            q.x, q.y, q.z, q.w = (lidar * mount[1]).as_quat().tolist()
        yield create_cloud_xyz32(Header(frame_id='odom'), local.astype('f')), pose


if __name__ == '__main__':
    if os.getenv('ROS_DOMAIN_ID') != '127':
        raise SystemExit('Replay requires ROS_DOMAIN_ID=127')
    frames = list(scans(Path(sys.argv[1])))
    if not frames:
        raise SystemExit('No Livox frames')
    print(len(frames), 'scans ready', flush=True)
    rclpy.init(args=[])
    node = rclpy.create_node('quest_pool_replay')
    pub = node.create_publisher(PointCloud2, '/gui/livox/splat_map', qos_profile_sensor_data)
    broadcaster = TransformBroadcaster(node)
    cycle = itertools.cycle(frames)
    def publish():
        frame, pose = next(cycle)
        frame.header.stamp = node.get_clock().now().to_msg()
        if pose is not None:
            pose.header.stamp = frame.header.stamp
            broadcaster.sendTransform(pose)
        pub.publish(frame)
    node.create_timer(.2, publish)
    rclpy.spin(node)
