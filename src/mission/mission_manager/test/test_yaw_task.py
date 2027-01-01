from pathlib import Path
from unittest.mock import Mock, patch

from mission_manager.executors.yaw_tune import YawTuneExecutor, ExecutorStatus
from mission_manager.task_registry import TaskRegistry


def test_yaw_registration_without_navigation():
    task = TaskRegistry.from_file(Path(__file__).parents[1]/'config/task_registry.yaml').get('yaw_tune')
    assert task.runnable and task.executor == task.control_policy == 'yaw_tune'
    assert not task.route and not task.nav2_profile


def test_stop_and_completion_release_node():
    for message, status in [('COMPLETE heading_kp=1', ExecutorStatus.SUCCEEDED),
                            ('STOPPED stale heading', ExecutorStatus.REJECTED),
                            ('cancel', ExecutorStatus.CANCELED)]:
        ros, done = Mock(), Mock()
        with patch('mission_manager.executors.yaw_tune.YawTuner') as cls:
            trial = YawTuneExecutor(ros, 'id', done)
            node = cls.return_value
            node.message = message
            if message == 'cancel':
                trial.cancel('wrong')
                done.assert_not_called()
                trial.cancel('id')
            else:
                trial.poll()
            assert done.call_args.args[0].status is status
            ros.remove_node.assert_called_once_with(node)
            node.destroy_node.assert_called_once()

def test_single_gain_trial():
    with patch('mission_manager.executors.yaw_tune.YawTuner') as cls:
        YawTuneExecutor(Mock(), 'trial', Mock(), 2.5)
        assert cls.return_value.gains == (2.5,)


def test_pool_round_trip_keeps_completed_trial_speed():
    from motion_supervisor.surge_trial import SurgeTrial
    with patch('mission_manager.executors.yaw_tune.SurgeTrial') as cls:
        cls.return_value.speed_limit = SurgeTrial.speed_limit
        YawTuneExecutor(Mock(), 'trial', Mock(), heading_kp=1.0, surge=True, pool_round_trip_m=8.)
        assert cls.return_value.targets == (8., 0.)
        assert cls.return_value.speed_limit == .2
        assert cls.return_value.gains == (1.0,)
