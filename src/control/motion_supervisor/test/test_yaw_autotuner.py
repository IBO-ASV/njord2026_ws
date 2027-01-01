import math
from unittest.mock import Mock

import pytest
from motion_supervisor.yaw_autotuner import YawTuner, angle_delta


def test_heading_crosses_pi_without_losing_turn():
    assert math.degrees(angle_delta(math.radians(-179), math.radians(179))) == pytest.approx(2)


def test_travel_limit_latches_zero():
    n = YawTuner.__new__(YawTuner)
    n.pending = None
    n.running = n.hold = True
    n.previous = 0
    n.turn = math.tau - .01
    import time
    n.last = time.monotonic()
    n.check = lambda: .02
    n.active, n.command, n.status = Mock(), Mock(), Mock()
    n.tick()
    assert not n.running and n.hold and 'travel limit' in n.message
    assert n.command.publish.call_args.args[0].angular.z == 0


def test_heading_search_on_ideal_rate_loop(tmp_path, monkeypatch):
    import time
    now = 100.
    heading = 0.
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.setattr(time, 'monotonic', lambda: now)
    n = YawTuner.__new__(YawTuner)
    n.pending = None
    n.running = n.hold = n.tracked = True
    n.previous = n.turn = n.score = n.rate = 0.
    n.index = 0
    n.scores = []
    n.phase_at = n.last = now
    n.check = lambda: heading
    n.active, n.command, n.status = Mock(), Mock(), Mock()
    for _ in range(2000):
        now += .05
        n.tick()
        n.rate = n.command.publish.call_args.args[0].angular.z
        heading += n.rate*.05
        if not n.running:
            break
    assert n.message.startswith('COMPLETE')
    assert next((tmp_path/'njord_tuning').glob('*.yaml')).read_text() == 'heading_kp: 2.0\n'

def test_second_tuning_publisher_blocks_trial():
    node = YawTuner.__new__(YawTuner)
    node.count_publishers = lambda topic: 2 if topic == '/cmd_vel_tune' else 1
    with pytest.raises(ValueError, match='/cmd_vel_tune'):
        node.check()


def test_verification_requires_settled_unwrapped_target():
    n = YawTuner.__new__(YawTuner)
    assert set(n.verification_targets) == {60, -60, 120, -120, 180, -180, 360, -360}
    n.index = len(n.verification_targets) - 1
    n.phase_at = 0.
    n.settled_since = None
    n.gains = (1.,)
    n.rate = 0.
    n.active, n.command, n.end, n.get_logger = Mock(), Mock(), Mock(), Mock()
    n.turn = 0.
    n.verify_step(1.)
    assert n.command.publish.call_args.args[0].angular.z == -2.0
    n.turn = math.radians(-357)
    n.verify_step(2.)
    n.end.assert_not_called()
    n.verify_step(3.1)
    n.end.assert_called_once_with('COMPLETE angle verification')
