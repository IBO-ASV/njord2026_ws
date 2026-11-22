import math
import subprocess

import rclpy
from rclpy.clock import Clock as RclClock
from rclpy.clock import ClockType
from rclpy.node import Node
from rosgraph_msgs.msg import Clock


class StraightLineVessel(Node):
    """Move a Gazebo model on a straight, constant-speed kinematic track."""

    def __init__(self):
        super().__init__("straight_line_vessel")
        self.declare_parameter("world", "sydney_regatta")
        self.declare_parameter("entity_name", "traffic_1")
        self.declare_parameter("x", 0.0)
        self.declare_parameter("y", 0.0)
        self.declare_parameter("z", 0.0)
        self.declare_parameter("yaw", 0.0)
        self.declare_parameter("start_delay_s", 0.0)
        self.declare_parameter("speed_mps", 1.0)
        self.declare_parameter("duration_s", 30.0)
        self.declare_parameter("update_rate_hz", 4.0)

        self.world = str(self.get_parameter("world").value)
        self.entity_name = str(self.get_parameter("entity_name").value)
        self.x0 = float(self.get_parameter("x").value)
        self.y0 = float(self.get_parameter("y").value)
        self.z0 = float(self.get_parameter("z").value)
        self.yaw = float(self.get_parameter("yaw").value)
        self.start_delay = max(0.0, float(self.get_parameter("start_delay_s").value))
        self.speed = float(self.get_parameter("speed_mps").value)
        self.duration = max(0.0, float(self.get_parameter("duration_s").value))
        self.update_rate = max(1.0, float(self.get_parameter("update_rate_hz").value))
        self.clock_ns = None
        self.epoch_ns = None
        self.finished = False
        self.reported_first_update = False

        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.timer = self.create_timer(1.0 / self.update_rate, self._update, clock=RclClock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f"{self.entity_name}: start after {self.start_delay:.2f}s, "
            f"straight at {self.speed:.2f}m/s for {self.duration:.2f}s")

    def _on_clock(self, msg):
        self.clock_ns = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec

    def _update(self):
        if self.finished or self.clock_ns is None:
            return
        if self.epoch_ns is None:
            self.epoch_ns = self.clock_ns
        elapsed = (self.clock_ns - self.epoch_ns) * 1e-9
        moving_time = min(max(0.0, elapsed - self.start_delay), self.duration)
        if elapsed < self.start_delay:
            return
        x = self.x0 + self.speed * moving_time * math.cos(self.yaw)
        y = self.y0 + self.speed * moving_time * math.sin(self.yaw)
        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)
        request = (
            f'name: "{self.entity_name}" position {{ x: {x:.6f} y: {y:.6f} z: {self.z0:.6f} }} '
            f'orientation {{ z: {qz:.9f} w: {qw:.9f} }}'
        )
        try:
            result = subprocess.run(
                ["gz", "service", "-s", f"/world/{self.world}/set_pose",
                 "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                 "--timeout", "500", "--req", request],
                capture_output=True, text=True, timeout=1.0, check=False,
            )
            if result.returncode != 0 or "data: true" not in result.stdout:
                self.get_logger().warning(
                    f"Gazebo pose update failed for {self.entity_name}: "
                    f"{result.stderr.strip() or result.stdout.strip()}")
            elif not self.reported_first_update:
                self.reported_first_update = True
                self.get_logger().info(f"{self.entity_name}: Gazebo accepted motion updates")
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.get_logger().warning(f"Gazebo pose update failed for {self.entity_name}: {exc}")
        if elapsed >= self.start_delay + self.duration:
            self.finished = True
            self.timer.cancel()
            self.get_logger().info(f"{self.entity_name}: reached end of straight-line track at ({x:.2f}, {y:.2f})")


def main(args=None):
    rclpy.init(args=args)
    node = StraightLineVessel()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

