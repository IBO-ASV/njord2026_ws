import math
from unittest.mock import Mock
import pytest
from motion_supervisor.surge_trial import SurgeTrial


def test_forward_and_return_in_initial_body_frame():
    n = SurgeTrial.__new__(SurgeTrial)
    n.check_course = Mock()
    n.active, n.command, n.end, n.get_logger = Mock(), Mock(), Mock(), Mock()
    n.index, n.phase_at, n.settled_since = 0, 0., None
    n.heading = lambda: math.radians(63.068)
    n.rate = 0.
    def sample(t, x, y):
        n.pool_fix = (6., 10.+y-4.)
        n.map_heading_at = t
        n.sample_at, n.sample = t, (x, y, math.pi/2, 0., 0.)
        n.verify_step(t)
    sample(0., 3., 4.)
    assert n.command.publish.call_args.args[0].linear.x == 0.
    sample(1.1, 3., 4.)
    sample(1.2, 3., 4.)
    assert n.command.publish.call_args.args[0].linear.x == .2
    sample(3., 3., 5.)
    sample(4.1, 3., 5.)
    sample(4.2, 3., 5.)
    assert n.command.publish.call_args.args[0].linear.x == -.2
    with pytest.raises(ValueError, match='cross-track'):
        sample(6., 4., 4.)
    sample(8., 3., 4.)
    sample(9.1, 3., 4.)
    assert n.index == 2
    for i,target in enumerate((2., 0., 4., 0., 8., 0., -7., 12., -7.)):
        sample(11.+2*i, 3., 4.+target)
        sample(12.1+2*i, 3., 4.+target)
    n.end.assert_called_once_with('COMPLETE pool +Y position trial')



def test_true_north_is_not_pool_positive_y():
    n = SurgeTrial.__new__(SurgeTrial)
    n.check_course = Mock()
    n.active, n.command = Mock(), Mock()
    n.sample_at = n.map_heading_at = n.phase_at = 1.
    n.sample = (0., 0., 0., 0., 0.)
    n.heading = lambda: math.pi/2
    n.verify_step(1.)
    cmd = n.command.publish.call_args.args[0]
    assert cmd.linear.x == 0.
    assert cmd.angular.z == pytest.approx(math.radians(-26.932))


def test_long_leg_would_cross_far_pool_wall():
    n = SurgeTrial.__new__(SurgeTrial)
    n.pool_fix = (6.5, 10.7)
    n.position_sigma = 1.78
    n.fix_at = n.pool_at = 1.
    n.check_course(1., 8.)
    with pytest.raises(ValueError, match='pool clearance'):
        n.check_course(1., 16.)


def test_final_absolute_course_is_rejected_before_repositioning():
    n = SurgeTrial.__new__(SurgeTrial)
    n.origin = (0., 0., math.pi/2)
    n.sample = (0., 0., math.pi/2, 0., 0.)
    n.pool_fix = (6., 6.)
    n.pool_at = n.fix_at = n.map_heading_at = n.sample_at = 1.
    n.position_sigma = 2.1
    n.heading = lambda: n.pool_y_heading
    n.index = len(n.targets)
    n.command = Mock()
    with pytest.raises(ValueError, match='pool clearance'):
        n.verify_step(1.)
    n.command.publish.assert_not_called()
