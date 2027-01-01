"""Short body-forward position step using continuous local odometry."""
import math
import time

from geometry_msgs.msg import Twist
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Bool

from .yaw_autotuner import YawTuner, angle_delta


class SurgeTrial(YawTuner):
    node_name = 'surge_trial'
    topic_prefix = '/x_tuning'
    origin = None
    sample = None
    sample_at = -math.inf

    # Siota survey: pool +Y bears 26.932 degrees clockwise from true north.
    pool_y_heading = math.radians(90. - 26.932)
    targets = (1., 0., 2., 0., 4., 0., 8., 0.)
    final_pool_y = (3., 22., 3.)
    speed_limit = .2
    gains = (1.0,)  # Preserve heading hold when running a surge trial without a mission override.
    leg_start_y = None
    pool_fix = None
    position_sigma = math.inf
    fix_at = pool_at = -math.inf
    map_heading_at = -math.inf

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.create_subscription(Imu, '/localization/map_heading_imu', self.on_map_heading, 10)

        self.create_subscription(Odometry, '/odometry/filtered/global', self.pool_pose, 10)
        self.create_subscription(NavSatFix, '/sensor/vehicle_gnss/fix/raw', self.fix_quality, 10)

    def pool_pose(self, msg):
        age = (self.get_clock().now()-Time.from_msg(msg.header.stamp)).nanoseconds/1e9
        if 0 <= age <= .5 and msg.header.frame_id.strip('/') == 'map':
            p = msg.pose.pose.position
            c, s = math.cos(self.pool_y_heading), math.sin(self.pool_y_heading)
            self.pool_fix = (s*p.x-c*p.y, c*p.x+s*p.y)
            self.pool_at = time.monotonic()-age

    def fix_quality(self, msg):
        age = (self.get_clock().now()-Time.from_msg(msg.header.stamp)).nanoseconds/1e9
        variances = (msg.position_covariance[0], msg.position_covariance[4])
        if 0 <= age <= 1 and all(math.isfinite(v) and v > 0 for v in variances):
            self.position_sigma = math.sqrt(max(variances))
            self.fix_at = time.monotonic()-age

    def check_course(self, now, remaining):
        if self.pool_fix is None or now-self.pool_at > .5 or now-self.fix_at > 1:
            raise ValueError('stale pool position or GNSS uncertainty')
        x,y = self.pool_fix
        margin = min(x,12.93297-x,y,24.9067-y,y+remaining,24.9067-y-remaining)
        if not math.isfinite(x+y+remaining) or margin < 1.+self.position_sigma:
            raise ValueError(f'pool clearance {margin:.2f} m, required {1.+self.position_sigma:.2f} m')

    def on_map_heading(self, msg):
        age = (self.get_clock().now()-Time.from_msg(msg.header.stamp)).nanoseconds/1e9
        if 0 <= age < .5:
            self.map_heading_at = time.monotonic() - age

    def odom(self, msg):
        super().odom(msg)
        age = (self.get_clock().now()-Time.from_msg(msg.header.stamp)).nanoseconds/1e9
        if not (0 <= age <= .5 and msg.header.frame_id.strip('/') == 'odom'
                and msg.child_frame_id.strip('/') == 'base_link'):
            return
        pose, twist = msg.pose.pose, msg.twist.twist
        q = pose.orientation
        if not math.isclose(sum(v*v for v in (q.x,q.y,q.z,q.w)), 1., abs_tol=.001):
            return
        heading = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        sample = (pose.position.x, pose.position.y, heading, twist.linear.x, twist.linear.y)
        if all(map(math.isfinite,sample)):
            self.sample, self.sample_at = sample, time.monotonic()

    def verify_step(self, now):
        if self.sample is None or now-self.sample_at > .5:
            raise ValueError('stale local position')
        x, y, heading, vx, vy = self.sample
        if now-self.map_heading_at > .5:
            raise ValueError('stale surveyed heading')
        yaw_error = angle_delta(self.pool_y_heading, self.heading())
        cmd = Twist()
        cmd.angular.z = max(-2., min(2., self.gains[0] * yaw_error))
        if self.origin is None:
            if self.targets:
                self.check_course(now, self.targets[0])
            else:
                self.check_course(now, 0.)
                for endpoint in self.final_pool_y:
                    self.check_course(now, endpoint-self.pool_fix[1])
            if now-self.phase_at > 25:
                raise ValueError('pool +Y alignment timed out')
            if abs(yaw_error) <= math.radians(5) and abs(self.rate) <= .1 and math.hypot(vx,vy) <= .08:
                if self.settled_since is None:
                    self.settled_since = now
                if now-self.settled_since >= 1.:
                    self.origin = x, y, heading + yaw_error
                    self.phase_at, self.settled_since = now, None
            else:
                self.settled_since = None
            self.message = 'ALIGNING pool +Y'
        else:
            ox, oy, axis = self.origin
            dx, dy = x-ox, y-oy
            along = dx*math.cos(axis) + dy*math.sin(axis)
            cross = -dx*math.sin(axis) + dy*math.cos(axis)
            absolute = self.index >= len(self.targets)
            if absolute:
                # Check the entire final course before moving to its starting endpoint.
                self.check_course(now, 0.)
                position = self.pool_fix[1]
                if self.leg_start_y is None:
                    for endpoint in self.final_pool_y:
                        self.check_course(now, endpoint-position)
                    self.leg_start_y = position
                target = self.final_pool_y[self.index-len(self.targets)]
                start = self.leg_start_y
            else:
                position = along
                target = self.targets[self.index]
                start = self.targets[self.index-1] if self.index else 0.
            leg = abs(target-start)
            error = target-position
            self.check_course(now, error)
            if abs(cross) > .40 or abs(yaw_error) > math.radians(20):
                raise ValueError(f'cross-track or heading limit: y={cross:.3f} m')
            if not min(start,target)-.35 <= position <= max(start,target)+.35 or math.hypot(vx,vy) > .45 or now-self.phase_at > 20+leg/.1:
                raise ValueError(f'distance, speed or time limit: x={along:.3f} m')
            if abs(error) <= .05 and abs(cross) <= .10 and abs(yaw_error) <= math.radians(5) and math.hypot(vx,vy) <= .05:
                if self.settled_since is None:
                    self.settled_since = now
                if now-self.settled_since >= 1.:
                    self.get_logger().info(f'Pool +Y verified target={target:.2f} x={position:.3f} absolute={absolute} y={cross:.3f} heading_error={math.degrees(yaw_error):.2f}')
                    self.leg_start_y = None
                    self.index += 1
                    self.phase_at, self.settled_since = now, None
                    if self.index == len(self.targets) + len(self.final_pool_y):
                        self.end('COMPLETE pool +Y position trial')
                    return
            else:
                self.settled_since = None
            # Rotate along-track/cross-track position errors into the current base_link frame.
            scale = max(1., math.hypot(error,cross)/self.speed_limit)
            cmd.linear.x = (error*math.cos(yaw_error)+cross*math.sin(yaw_error))/scale
            cmd.linear.y = (error*math.sin(yaw_error)-cross*math.cos(yaw_error))/scale
            self.message = f'RUNNING target_m={target:.2f} x={along:.3f} y={cross:.3f} vx={vx:.3f} heading_error={math.degrees(yaw_error):.2f} absolute={int(absolute)} position={position:.3f}'
        self.command.publish(cmd)
        self.active.publish(Bool(data=True))
