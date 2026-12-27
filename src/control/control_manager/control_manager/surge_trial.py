"""Short body-forward position step using continuous local odometry."""
import math
import time

from geometry_msgs.msg import Twist
from rclpy.time import Time
from sensor_msgs.msg import Imu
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
    targets = (.5, 0., 1., 0., 1.5, 0.)
    map_heading_at = -math.inf

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.create_subscription(Imu, '/localization/map_heading_imu', self.on_map_heading, 10)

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
        cmd.angular.z = max(-2., min(2., yaw_error))
        if self.origin is None:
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
            target = self.targets[self.index]
            leg = target or self.targets[self.index-1]
            error = target-along
            if abs(cross) > .40 or abs(yaw_error) > math.radians(20):
                raise ValueError(f'cross-track or heading limit: y={cross:.3f} m')
            if not -.35 <= along <= leg+.35 or math.hypot(vx,vy) > .45 or now-self.phase_at > 20+leg/.1:
                raise ValueError(f'distance, speed or time limit: x={along:.3f} m')
            if abs(error) <= .05 and abs(cross) <= .10 and abs(yaw_error) <= math.radians(5) and math.hypot(vx,vy) <= .05:
                if self.settled_since is None:
                    self.settled_since = now
                if now-self.settled_since >= 1.:
                    self.get_logger().info(f'Pool +Y verified target={target:.2f} x={along:.3f} y={cross:.3f} heading_error={math.degrees(yaw_error):.2f}')
                    self.index += 1
                    self.phase_at, self.settled_since = now, None
                    if self.index == len(self.targets):
                        self.end('COMPLETE pool +Y position trial')
                    return
            else:
                self.settled_since = None
            # Rotate along-track/cross-track position errors into the current base_link frame.
            scale = max(1., math.hypot(error,cross)/.2)
            cmd.linear.x = (error*math.cos(yaw_error)+cross*math.sin(yaw_error))/scale
            cmd.linear.y = (error*math.sin(yaw_error)-cross*math.cos(yaw_error))/scale
            self.message = f'RUNNING target_m={target:.2f} x={along:.3f} y={cross:.3f} vx={vx:.3f} heading_error={math.degrees(yaw_error):.2f}'
        self.command.publish(cmd)
        self.active.publish(Bool(data=True))
