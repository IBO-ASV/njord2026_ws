"""Short body-forward position step using continuous local odometry."""
import math
import time

from geometry_msgs.msg import Twist
from rclpy.time import Time
from std_msgs.msg import Bool

from .yaw_autotuner import YawTuner, angle_delta


class SurgeTrial(YawTuner):
    node_name = 'surge_trial'
    topic_prefix = '/x_tuning'
    origin = None
    sample = None
    sample_at = -math.inf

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
        if self.origin is None:
            if math.hypot(vx,vy) > .08:
                raise ValueError('start X trial at rest')
            self.origin = x, y, heading
        ox, oy, initial = self.origin
        c, s = math.cos(initial), math.sin(initial)
        along, cross = (x-ox)*c+(y-oy)*s, -(x-ox)*s+(y-oy)*c
        if abs(cross) > .40 or abs(angle_delta(heading,initial)) > math.radians(20):
            raise ValueError(f'X trial cross-track or heading limit: y={cross:.3f} m')
        if abs(along) > .85 or math.hypot(vx,vy) > .45 or now-self.phase_at > 20:
            raise ValueError(f'X trial distance, speed or time limit: x={along:.3f} m')
        target = (.5, 0.)[self.index]
        error = target-along
        if abs(error) <= .05 and abs(vx) <= .05:
            if self.settled_since is None:
                self.settled_since = now
            if now-self.settled_since >= 1.:
                self.get_logger().info(f'X verified target={target:.2f} x={along:.3f} y={cross:.3f} vx={vx:.3f}')
                self.index += 1
                self.phase_at, self.settled_since = now, None
                if self.index == 2:
                    self.end('COMPLETE X position trial')
                return
        else:
            self.settled_since = None
        cmd = Twist()
        cmd.linear.x = max(-.2,min(.2,error))
        self.command.publish(cmd)
        self.active.publish(Bool(data=True))
        self.message = f'RUNNING target_m={target:.2f} x={along:.3f} y={cross:.3f} vx={vx:.3f}'
