import math
from unittest.mock import Mock
import pytest
from control_manager.surge_trial import SurgeTrial


def test_forward_and_return_in_initial_body_frame():
    n = SurgeTrial.__new__(SurgeTrial)
    n.active, n.command, n.end, n.get_logger = Mock(), Mock(), Mock(), Mock()
    n.index, n.phase_at, n.settled_since = 0, 0., None
    def sample(t, x, y):
        n.sample_at, n.sample = t, (x, y, math.pi/2, 0., 0.)
        n.verify_step(t)
    sample(0., 3., 4.)
    assert n.command.publish.call_args.args[0].linear.x == .2
    sample(3., 3., 4.5)
    sample(4.1, 3., 4.5)
    sample(4.2, 3., 4.5)
    assert n.command.publish.call_args.args[0].linear.x == -.2
    with pytest.raises(ValueError, match='cross-track'):
        sample(6., 4., 4.)
    sample(8., 3., 4.)
    sample(9.1, 3., 4.)
    n.end.assert_called_once_with('COMPLETE X position trial')
