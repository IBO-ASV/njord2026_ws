"""Stationary heading-step trials using map -> base_link feedback."""
import csv
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException

from control_interfaces.msg import ControlState


def angle_delta(current, previous):
    return math.atan2(math.sin(current - previous), math.cos(current - previous))


class YawTuner(Node):
    gains = (0.25, 0.5, 1.0, 2.0)
    steps = tuple(map(math.radians, (15, -15, 0)))
    duration = 8.0
    yaw_rate_limit = 2.0
    verify_large_angles = False
    verification_targets = (60, -60, 60, -60, 120, -120, 180, -180, 360, -360)

    node_name = 'yaw_autotuner'
    topic_prefix = '/yaw_tuning'

    def __init__(self, *, mission_owned=False):
        super().__init__(self.node_name, use_global_arguments=not mission_owned)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.command = self.create_publisher(Twist, '/cmd_vel_tune', 10)
        self.active = self.create_publisher(Bool, '/control/tuning_active', 10)
        self.status = self.create_publisher(String, self.topic_prefix + '/status', 10)
        self.create_subscription(ControlState, '/control/state', self.control, 10)
        self.create_subscription(Odometry, '/odometry/filtered/local', self.odom, 10)
        self.params = self.create_client(GetParameters, '/thruster_controller_node/get_parameters')
        if not mission_owned:
            self.create_service(Trigger, self.topic_prefix + '/start', self.start)
        self.create_service(Trigger, self.topic_prefix + '/stop', self.stop)
        self.state_at = self.rate_at = -math.inf
        self.hold = False
        self.ready = False
        self.rate = 0.
        self.message = 'IDLE'
        self.running = False
        self.pending = None
        self.create_timer(0.05, self.tick)

    def control(self, msg):
        if msg.requested_mode == ControlState.MODE_MANUAL:
            self.hold = False
        self.state_at = time.monotonic()
        self.ready = (msg.auto_permitted and not msg.emergency_stop and
                      msg.requested_mode == ControlState.MODE_AUTO and
                      msg.effective_source not in (ControlState.SOURCE_MANUAL, ControlState.SOURCE_SBUS))
        if not self.ready and (self.running or self.pending):
            self.end('STOPPED control gate closed')

    def odom(self, msg):
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        if msg.child_frame_id.strip('/') == 'base_link' and 0 <= age <= 0.5:
            self.rate = msg.twist.twist.angular.z
            self.rate_at = time.monotonic()
            if self.running and not abs(self.rate) < self.yaw_rate_limit:
                self.end('STOPPED yaw rate limit')

    def heading(self):
        tf = self.tf.lookup_transform('map', 'base_link', Time())
        age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
        q = tf.transform.rotation
        if not 0 <= age <= 0.5 or not math.isclose(sum(v*v for v in (q.x,q.y,q.z,q.w)), 1., abs_tol=.001):
            raise ValueError('invalid or stale map -> base_link')
        return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))

    def check(self):
        now = time.monotonic()
        for topic in ('/cmd_vel_tune', '/cmd_vel', '/control/state'):
            if self.count_publishers(topic) != 1:
                raise ValueError(f'expected exactly one publisher on {topic}')
        if not self.ready or now-min(self.rate_at,self.state_at) > 0.5 or not abs(self.rate) < self.yaw_rate_limit:
            raise ValueError(f'need fresh AUTO permission and yaw rate below {self.yaw_rate_limit:g} rad/s')
        return self.heading()

    def start(self, req, res):
        try:
            if self.hold or self.pending or self.running or not self.params.service_is_ready():
                raise ValueError('busy or controller unavailable')
            self.check()
            query = GetParameters.Request()
            query.names = ['thrusters.max_thrust','control.use_velocity_feedback', 'control.stop_on_feedback_timeout']
            self.pending = self.params.call_async(query)
            self.request_at = time.monotonic()
            self.message = 'PREPARING'
            res.success = True
        except (ValueError, TransformException) as exc:
            res.message = str(exc)
        return res

    def end(self, message):
        if self.pending:
            self.pending.cancel()
        self.pending = None
        if self.running or self.hold:
            self.command.publish(Twist())
        self.running = False
        self.message = message
        self.active.publish(Bool(data=self.hold))

    def stop(self, req, res):
        self.end('STOPPED')
        res.success = True
        return res

    def verify_step(self, now):
        target = self.verification_targets[self.index]
        error = math.radians(target) - self.turn
        previous = self.verification_targets[self.index-1] if self.index else 0
        if now-self.phase_at > 10 + 3*abs(math.radians(target-previous))/self.yaw_rate_limit:
            raise ValueError(f'target {target} timed out at {math.degrees(self.turn):.2f} deg')
        if abs(error) <= math.radians(5) and abs(self.rate) <= .1:
            if self.settled_since is None:
                self.settled_since = now
            if now-self.settled_since >= 1.0:
                self.get_logger().info(f'Yaw verified target={target} angle={math.degrees(self.turn):.2f} rate={self.rate:.4f}')
                self.index += 1
                self.phase_at = now
                self.settled_since = None
                if self.index == len(self.verification_targets):
                    self.end('COMPLETE angle verification')
                return
        else:
            self.settled_since = None
        cmd = Twist()
        cmd.angular.z = max(-self.yaw_rate_limit, min(self.yaw_rate_limit, self.gains[0]*error))
        self.active.publish(Bool(data=True))
        self.command.publish(cmd)
        self.message = f'RUNNING gain={self.gains[0]} target_deg={target}'

    def tick(self):
        now = time.monotonic()
        try:
            if self.pending:
                if now-self.request_at > 2:
                    raise ValueError('controller timed out')
                if self.pending.done():
                    limits, feedback, watchdog = self.pending.result().values
                    self.pending = None
                    forces = limits.double_array_value
                    if len(forces)!=4 or not all(0 < f <= 39.90 for f in forces) or not feedback.bool_value or not watchdog.bool_value:
                        raise ValueError('load 16 V AGX profile with velocity feedback first')
                    self.previous = self.check()
                    if abs(self.rate) > .05:
                        raise ValueError('start at rest')
                    self.turn = self.score = 0.
                    self.index = 0
                    self.settled_since = None
                    self.scores = []
                    self.tracked = True
                    self.phase_at = self.last = now
                    self.hold = True
                    self.running = True
            if self.running:
                yaw = self.check()
                dt = now-self.last
                delta = angle_delta(yaw,self.previous)
                if dt > .5 or abs(delta) > .5:
                    raise ValueError('discontinuous heading or timer')
                self.turn += delta
                self.previous, self.last = yaw, now
                if abs(self.turn) >= math.tau:
                    raise ValueError('360 degree travel limit')
                if self.verify_large_angles:
                    self.verify_step(now)
                    self.status.publish(String(data=self.message))
                    return
                candidate, phase = divmod(self.index,len(self.steps))
                gain = self.gains[candidate]
                error = self.steps[phase]-self.turn
                self.score += abs(error)*dt
                cmd = Twist()
                cmd.angular.z = max(-self.yaw_rate_limit, min(self.yaw_rate_limit, gain*error))
                self.message = f'RUNNING gain={gain} target_deg={math.degrees(self.steps[phase]):g}'
                if now-self.phase_at >= self.duration:
                    self.tracked &= abs(error) <= math.radians(5)
                    self.index += 1
                    self.phase_at = now
                    if phase == len(self.steps)-1:
                        if abs(error) > math.radians(5) or abs(self.rate) > .1:
                            raise ValueError('failed to return to initial heading')
                        self.scores.append(self.score if self.tracked else math.inf)
                        self.tracked = True
                        self.score = 0.
                    if self.index == len(self.steps)*len(self.gains):
                        self.end('FINALIZING')
                        if not any(map(math.isfinite, self.scores)):
                            raise ValueError('no candidate tracked both headings')
                        best = self.gains[self.scores.index(min(self.scores))]
                        directory = Path.home()/'njord_tuning'
                        directory.mkdir(exist_ok=True)
                        path = directory/f'yaw_{time.time_ns()}'
                        with path.with_suffix('.csv').open('x') as stream:
                            writer = csv.writer(stream)
                            writer.writerow(['heading_kp','integrated_absolute_error_rad_sec'])
                            writer.writerows(zip(self.gains,self.scores))
                        path.with_suffix('.yaml').write_text(f'heading_kp: {best}\n')
                        self.message = f'COMPLETE heading_kp={best} {path}.yaml'
                if self.running:
                    self.active.publish(Bool(data=True))
                    self.command.publish(cmd)
        except Exception as exc:
            self.end(f'STOPPED {exc}')
        if self.hold and not self.running:
            self.active.publish(Bool(data=True))
            self.command.publish(Twist())
        self.status.publish(String(data=self.message))


def main():
    rclpy.init()
    node = YawTuner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.end('STOPPED')
        node.destroy_node()
        rclpy.try_shutdown()
