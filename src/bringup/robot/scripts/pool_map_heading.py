#!/usr/bin/env python3
"""Register Livox scans to the surveyed pool and propagate ENU heading with GLIM."""
import json
import math
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from tf2_ros import Buffer, TransformException, TransformListener


def rotation(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


def wrap(a):
    return math.remainder(a, 2 * math.pi)


class PoolMap:
    def __init__(self, directory):
        with (directory / 'map.pcd').open('rb') as stream:
            header = {}
            for line in stream:
                words = line.decode('ascii').strip().split()
                if words:
                    header[words[0]] = words[1:]
                if words == ['DATA', 'binary']:
                    break
            if (header.get('FIELDS') != ['x', 'y', 'z'] or header.get('TYPE') != ['F'] * 3
                    or header.get('SIZE') != ['4'] * 3 or header.get('DATA') != ['binary']):
                raise ValueError('expected binary XYZ float32 pool map')
            points = np.fromfile(stream, dtype='<f4').reshape(int(header['POINTS'][0]), 3)
        self.tree = cKDTree(points)
        geo = json.loads((directory / 'georeference/georeference.json').read_text())
        self.origin = geo['origin']
        self.enu = np.array(geo['pool_xy_to_true_east_north'])
        self.yaw = math.atan2(self.enu[1, 0], self.enu[0, 0])

    def xy(self, fix):
        lat = self.origin['latitude_deg']
        en = [(fix.longitude-self.origin['longitude_deg'])*111320*math.cos(math.radians(lat)),
              (fix.latitude-lat)*110950]
        return np.array(en) @ self.enu

    def match(self, scan, xy):
        # Uniform spatial sampling prevents dense returns from one surface dominating the fit.
        scan = scan[np.all(np.isfinite(scan), axis=1)]
        radius = np.linalg.norm(scan[:, :2], axis=1)
        scan = scan[(radius > 2) & (radius < 35)]
        scan = scan[np.unique(np.floor(scan/.35), axis=0, return_index=True)[1]]
        if len(scan) < 150:
            raise ValueError('insufficient scan coverage')
        rng = np.random.default_rng(41)
        scan = scan[rng.choice(len(scan), min(750, len(scan)), replace=False)]
        coarse = scan[:180]

        def transform(points, p):
            c, s = math.cos(p[0]), math.sin(p[0])
            out = points.copy()
            out[:, 0] = c*points[:, 0] - s*points[:, 1] + xy[0]+p[1]
            out[:, 1] = s*points[:, 0] + c*points[:, 1] + xy[1]+p[2]
            out[:, 2] += p[3]
            return out

        def distances(points, p):
            return self.tree.query(transform(points, p), distance_upper_bound=1.5)[0].clip(0, 1.5)

        seeds = []
        for deg in range(-180, 180, 5):
            trials = ([math.radians(deg), x, y, 0.] for x in (-1., 0., 1.) for y in (-1., 0., 1.))
            seeds.append(min((float(np.mean(distances(coarse,p))),p) for p in trials))
        candidates = []
        for _, p in sorted(seeds):
            if any(abs(wrap(p[0]-seed)) < math.radians(22) for seed, _, _ in candidates):
                continue
            fit = least_squares(lambda v: distances(scan,v), p, diff_step=None,
                                jac='3-point', bounds=([-4,-3,-3,-2],[4,3,3,2]),
                                loss='soft_l1', f_scale=.3, max_nfev=45)
            d = distances(scan,fit.x)
            candidates.append((p[0], np.mean(d), (fit.x, np.mean(d < .5))))
            if len(candidates) == 5:
                break
        candidates.sort(key=lambda c:c[1])
        _, cost, (pose, overlap) = candidates[0]
        margin = min((c[1]-cost for c in candidates[1:]
                      if abs(wrap(c[2][0][0]-pose[0])) > math.radians(8)), default=0.)
        if overlap < .55 or margin < .09 or cost > .65:
            raise ValueError(f'ambiguous alignment: overlap={overlap:.2f} error={cost:.2f} margin={margin:.2f}')
        return wrap(pose[0]+self.yaw), overlap, cost, margin


class MapHeading(Node):
    def __init__(self):
        super().__init__('pool_map_heading')
        directory = self.declare_parameter('map_directory', '').value
        self.map = PoolMap(Path(directory).expanduser())
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = self.fix = self.offset = self.proposal = None
        self.scans = deque(maxlen=12)
        self.last_match = -math.inf
        self.pub = self.create_publisher(Imu,'/localization/map_heading_imu',10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/localization/map_heading', 10)
        self.create_subscription(NavSatFix,'/sensor/vehicle_gnss/fix/raw',self.on_fix,qos_profile_sensor_data)
        self.create_subscription(PointCloud2,'/livox/lidar',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odometry/filtered/local',self.on_odom,10)
        self.create_timer(2.,self.align)

    def age(self, stamp):
        return (self.get_clock().now()-Time.from_msg(stamp)).nanoseconds/1e9

    def on_fix(self, msg):
        self.fix = msg

    def on_scan(self, msg):
        self.scans.append(msg)

    def align(self):
        if self.pending:
            if not self.pending.done():
                return
            try:
                angle, overlap, cost, margin = self.pending.result()
                if self.proposal is not None and abs(wrap(angle-self.proposal)) < math.radians(3):
                    self.offset = angle if self.offset is None else wrap(self.offset+.2*wrap(angle-self.offset))
                    self.last_match = time.monotonic()
                    self.get_logger().info(f'map match offset={math.degrees(self.offset):.2f} deg overlap={overlap:.2f} residual={cost:.2f} m margin={margin:.2f} m')
                else:
                    self.offset = None
                self.proposal = angle
            except ValueError as exc:
                self.proposal = None
                self.get_logger().warning(str(exc))
            self.pending = None
        msg = next((m for m in reversed(self.scans) if .2 <= self.age(m.header.stamp) < .5), None)
        fix = self.fix
        if msg is None or fix is None or not 0 <= self.age(fix.header.stamp) < 2 or not 0 <= self.age(msg.header.stamp) < .5:
            return
        if not all(math.isfinite(v) for v in (fix.latitude, fix.longitude)) or not all(
                math.isfinite(v) and 0 < v <= 9 for v in (fix.position_covariance[0], fix.position_covariance[4])):
            return
        stamp = Time.from_msg(msg.header.stamp)
        try:
            mount = self.tf.lookup_transform('base_link',msg.header.frame_id,Time()).transform
            # Use the measurement timestamp, allowing GLIM time to catch up.
            odom = self.tf.lookup_transform('odom','base_link',stamp).transform
        except TransformException:
            return
        points = read_points_numpy(msg,field_names=['x','y','z'],skip_nans=True).astype(float)
        points = rotation(mount.rotation).apply(points)
        points += [mount.translation.x,mount.translation.y,mount.translation.z]
        self.pending = self.worker.submit(self.map.match,rotation(odom.rotation).apply(points),self.map.xy(fix))

    def on_odom(self, msg):
        if self.offset is None or time.monotonic()-self.last_match > 12 or not 0 <= self.age(msg.header.stamp) < .5:
            return
        q = msg.pose.pose.orientation
        yaw = self.offset+math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        out = Imu()
        out.header = msg.header
        out.header.frame_id = 'base_link'
        out.orientation.z, out.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        out.orientation_covariance = [1e6,0.,0.,0.,1e6,0.,0.,0.,math.radians(3)**2]
        out.angular_velocity_covariance[0] = out.linear_acceleration_covariance[0] = -1.
        self.pub.publish(out)
        pose = PoseWithCovarianceStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = 'map'
        pose.pose.pose.orientation = out.orientation
        pose.pose.covariance[35] = out.orientation_covariance[8]
        self.pose_pub.publish(pose)


if __name__ == '__main__':
    rclpy.init()
    node = MapHeading()
    try:
        rclpy.spin(node)
    finally:
        node.worker.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
