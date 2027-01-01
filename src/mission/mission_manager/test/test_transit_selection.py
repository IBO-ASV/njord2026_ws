"""Selection is serialized with task admission, even for direct service calls."""
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from std_srvs.srv import SetBool

from mission_manager.mission_manager_node import MissionManager
from mission_manager.state_machine import MissionSnapshot, MissionState


@pytest.mark.parametrize("state", list(MissionState))
def test_only_idle_can_change_tracker(state):
    manager = SimpleNamespace(
        _machine=SimpleNamespace(snapshot=MissionSnapshot(state)),
        _lock=threading.RLock(), _tracker_pub=Mock(), _holonomic_pp=False,
    )
    result = MissionManager._on_tracker(manager, SetBool.Request(data=True), SetBool.Response())
    assert result.success == (state == MissionState.IDLE)
    assert manager._holonomic_pp == result.success
    if result.success:
        assert manager._tracker_pub.publish.call_args.args[0].data
    else:
        manager._tracker_pub.publish.assert_not_called()
