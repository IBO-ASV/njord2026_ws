import math
from unittest.mock import Mock
import pytest
from control_manager.surge_trial import SurgeTrial


def test_forward_and_return_in_initial_body_frame():
    n = SurgeTrial.__new__(SurgeTrial)
    n.active, n.command, n.end, n.get_logger = Mock(), Mock(), Mock(), Mock()
    n.index, n.phase_at, n.settled_since = 0, 0., None
    n.heading = lambda: math.radians(63.068)
    n.rate = 0.
    def sample(t, x, y):
        n.map_heading_at = t
        n.sample_at, n.sample = t, (x, y, math.pi/2, 0., 0.)
        n.verify_step(t)
    sample(0., 3., 4.)
    assert n.command.publish.call_args.args[0].linear.x == 0.
    sample(1.1, 3., 4.)
    sample(1.2, 3., 4.)
    assert n.command.publish.call_args.args[0].linear.x == .2
    sample(3., 3., 4.5)
    sample(4.1, 3., 4.5)
    sample(4.2, 3., 4.5)
    assert n.command.publish.call_args.args[0].linear.x == -.2
    with pytest.raises(ValueError, match='cross-track'):
        sample(6., 4., 4.)
    sample(8., 3., 4.)
    sample(9.1, 3., 4.)
    assert n.index == 2
    for i,target in enumerate((1., 0., 1.5, 0.)):
        sample(11.+2*i, 3., 4.+target)
        sample(12.1+2*i, 3., 4.+target)
    n.end.assert_called_once_with('COMPLETE pool +Y position trial')



def test_true_north_is_not_pool_positive_y():
    n = SurgeTrial.__new__(SurgeTrial)
    n.active, n.command = Mock(), Mock()
    n.sample_at = n.map_heading_at = n.phase_at = 1.
    n.sample = (0., 0., 0., 0., 0.)
    n.heading = lambda: math.pi/2
    n.verify_step(1.)
    cmd = n.command.publish.call_args.args[0]
    assert cmd.linear.x == 0.
    assert cmd.angular.z == pytest.approx(math.radians(-26.932))
