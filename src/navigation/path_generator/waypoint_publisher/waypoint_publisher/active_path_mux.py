"""Select the active task's planner output and expose one GUI path topic."""

import json
import time

from nav_msgs.msg import Path
from njord_interfaces.msg import MissionStatus
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


_DEFAULT_TASK_PATH_SOURCES = {
    "task1": "/plan",
    "task1_skip_1_1": "/plan",
    "task1_follow": "/plan",
    "task2": "/planned_path_pruned",
    "task2_bak": "/plan",
    "task3_1": "/plan",
    "task3_2": "/plan",
    "task4": "/plan",
    "return_home": "/plan",
    "move_to_exam_field": "/plan",
    "back_to_birth_point": "/plan",
}
_ACTIVE_STATES = {
    MissionStatus.STATE_VALIDATING,
    MissionStatus.STATE_CONFIGURING,
    MissionStatus.STATE_WAITING_FOR_READINESS,
    MissionStatus.STATE_WAITING_FOR_AUTO_PERMISSION,
    MissionStatus.STATE_RUNNING,
    MissionStatus.STATE_PAUSED,
    MissionStatus.STATE_CANCELING,
}


class ActivePathMux(Node):
    """Route each task's configured path source to `/gui/active_path`."""

    def __init__(self):
        super().__init__("active_path_mux")
        self.declare_parameter("task_path_sources_json", json.dumps(_DEFAULT_TASK_PATH_SOURCES))
        self.declare_parameter("status_topic", "/mission/status")
        self.declare_parameter("output_topic", "/gui/active_path")
        self.declare_parameter("stale_after_sec", 10.0)
        self.declare_parameter("publish_rate_hz", 5.0)
        self._sources = json.loads(self.get_parameter("task_path_sources_json").value)
        if not isinstance(self._sources, dict) or not all(
            isinstance(task, str) and isinstance(topic, str) and topic.startswith("/")
            for task, topic in self._sources.items()
        ):
            raise ValueError("task_path_sources_json must map task IDs to absolute topics")
        self._active_task = ""
        self._active = False
        self._active_since = time.monotonic()
        self._paths = {}
        self._last_publish_signature = None
        self._path_version = {}
        self._last_published_version = None
        self._stale_after = float(self.get_parameter("stale_after_sec").value)
        rate = float(self.get_parameter("publish_rate_hz").value)
        if self._stale_after <= 0 or rate <= 0:
            raise ValueError("stale_after_sec and publish_rate_hz must be positive")

        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            MissionStatus,
            self.get_parameter("status_topic").value,
            self._on_status,
            status_qos,
        )
        for topic in sorted(set(self._sources.values())):
            self.create_subscription(Path, topic, self._path_callback(topic), 10)
        self._publisher = self.create_publisher(
            Path, self.get_parameter("output_topic").value, 10
        )
        self.create_timer(1.0 / rate, self._publish_active_path)

    def _path_callback(self, topic):
        def callback(message):
            self._paths[topic] = (message, time.monotonic())
            self._path_version[topic] = self._path_version.get(topic, 0) + 1

        return callback

    def _on_status(self, message):
        task_id = message.task_id.strip()
        active = message.state in _ACTIVE_STATES
        if task_id != self._active_task or (active and not self._active):
            self._active_since = time.monotonic()
        self._active_task = task_id
        self._active = active
        if not self._active:
            if self._last_publish_signature is not None:
                self._publisher.publish(Path())
            self._last_publish_signature = None
            self._last_published_version = None

    def _publish_active_path(self):
        topic = self._sources.get(self._active_task) if self._active else None
        entry = self._paths.get(topic) if topic else None
        is_fresh = (
            entry
            and self._active_since <= entry[1]
            and time.monotonic() - entry[1] <= self._stale_after
        )
        if is_fresh:
            path = entry[0]
            signature = (self._active_task, topic)
            version = self._path_version.get(topic, 0)
            if (
                signature != self._last_publish_signature
                or version != self._last_published_version
            ):
                self._publisher.publish(path)
                self._last_publish_signature = signature
                self._last_published_version = version
            return

        if self._last_publish_signature is not None:
            self._publisher.publish(Path())
            self._last_publish_signature = None
            self._last_published_version = None


def main():
    rclpy.init()
    node = ActivePathMux()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
