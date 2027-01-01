"""Own one yaw tuner for the lifetime of its mission."""
import math
import time

from motion_supervisor.yaw_autotuner import YawTuner
from motion_supervisor.surge_trial import SurgeTrial
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from .base import ExecutionResult, ExecutorStatus


class YawTuneExecutor:
    def __init__(self, ros_executor, execution_id, complete, heading_kp=0.0, verify_large_angles=False, surge=False, pool_final_only=False, pool_round_trip_m=0.0):
        if not math.isfinite(heading_kp) or heading_kp < 0:
            raise ValueError("yaw_trial_heading_kp must be finite and nonnegative")
        if verify_large_angles and heading_kp <= 0:
            raise ValueError("angle verification requires a selected heading gain")
        if surge and (not math.isfinite(pool_round_trip_m) or pool_round_trip_m < 0 or (pool_round_trip_m and pool_final_only)):
            raise ValueError("invalid or conflicting pool round-trip settings")
        self.node = SurgeTrial(mission_owned=True) if surge else YawTuner(mission_owned=True)
        if surge and pool_final_only:
            self.node.targets = ()
        if surge and pool_round_trip_m > 0:
            self.node.speed_limit = .35
            self.node.targets = (pool_round_trip_m, 0.)
            self.node.final_pool_y = ()
        if heading_kp > 0:
            self.node.gains = (heading_kp,)
        self.node.verify_large_angles = surge or verify_large_angles
        self.ros_executor = ros_executor
        self.ros_executor.add_node(self.node)
        self.execution_id = execution_id
        self.complete = complete
        self.deadline = time.monotonic() + 10.0

    def poll(self):
        message = self.node.message
        if message == 'IDLE':
            response = self.node.start(None, Trigger.Response())
            if not response.success and time.monotonic() >= self.deadline:
                self.finish(ExecutorStatus.REJECTED, response.message)
        elif message.startswith('COMPLETE '):
            self.finish(ExecutorStatus.SUCCEEDED, message)
        elif message.startswith('STOPPED'):
            self.finish(ExecutorStatus.REJECTED, message)

    def finish(self, status, message):
        self.cleanup(self.execution_id)
        self.complete(ExecutionResult(status, message))

    def cancel(self, execution_id):
        if execution_id == self.execution_id and self.node is not None:
            self.finish(ExecutorStatus.CANCELED, 'yaw tuning canceled')

    def cleanup(self, execution_id):
        if execution_id == self.execution_id and self.node is not None:
            self.node.end('STOPPED')
            self.node.hold = False
            self.node.active.publish(Bool(data=False))
            self.ros_executor.remove_node(self.node)
            self.node.destroy_node()
            self.node = None
