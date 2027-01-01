"""Selection is serialized with task admission, even for direct service calls."""
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from std_srvs.srv import SetBool
from mission_interfaces.msg import TransitConfig
from mission_interfaces.srv import SetTransitParameter

from mission_manager.mission_manager_node import MissionManager
from mission_manager.state_machine import MissionSnapshot, MissionState


@pytest.mark.parametrize("state", list(MissionState))
def test_only_idle_can_change_tracker(state):
    manager = SimpleNamespace(
        _machine=SimpleNamespace(snapshot=MissionSnapshot(state)),
        _lock=threading.RLock(), _tracker_pub=Mock(), _transit=TransitConfig(),
    )
    result = MissionManager._on_tracker(manager, SetBool.Request(data=True), SetBool.Response())
    assert result.success == (state == MissionState.IDLE)
    assert manager._transit.holonomic_pp == result.success
    if result.success:
        assert manager._tracker_pub.publish.call_args.args[0].holonomic_pp
    else:
        manager._tracker_pub.publish.assert_not_called()

    tuning = SetTransitParameter.Request(name="yaw_gain", value=1.2, revision=manager._transit.revision)
    applied = MissionManager._on_tuning(manager, tuning, SetTransitParameter.Response())
    assert applied.success == (state == MissionState.IDLE)
    assert manager._transit.yaw_gain == (1.2 if applied.success else 1.0)
    assert not MissionManager._on_tuning(manager, tuning, SetTransitParameter.Response()).success


@pytest.mark.parametrize("key,value", [
    ("max_speed", 0.2), ("yaw_gain", float("nan")), ("lookahead", 0.0),
    ("reference_speed", 0.5), ("position_gain", 1.0),
])
def test_invalid_or_inapplicable_fields_are_rejected(key, value):
    manager = SimpleNamespace(
        _machine=SimpleNamespace(snapshot=MissionSnapshot(MissionState.IDLE)),
        _lock=threading.RLock(), _tracker_pub=Mock(), _transit=TransitConfig(holonomic_pp=True),
    )
    req = SetTransitParameter.Request(name=key, value=value)
    assert not MissionManager._on_tuning(manager, req, SetTransitParameter.Response()).success
    manager._tracker_pub.publish.assert_not_called()
