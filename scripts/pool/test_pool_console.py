import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from health_interfaces.msg import HealthSignal, HealthState
from std_msgs.msg import UInt8
from motion_supervisor.command_arbiter_node import CommandArbiter
from motion_supervisor.safety_supervisor_node import SafetySupervisor
from motion_supervisor.pool_step import validate, fresh_step
import console_node as pool


def test_options_and_route():
    opts = dict(pool.OPTIONS, thruster_use_velocity_feedback=True)
    with pytest.raises(ValueError):
        pool.launch_args(opts)
    args = pool.launch_args(dict(opts, enable_um982=True))
    assert 'thruster_use_velocity_feedback:=true' in args and 'enable_thruster:=false' in args
    fix = SimpleNamespace(latitude=35., longitude=139., status=SimpleNamespace(status=0))
    points = [dict(latitude=35.,longitude=x) for x in (139.,139.0001)]
    pool.check_route(points, fix)
    with pytest.raises(ValueError):
        pool.check_route(points[::-1][:1] + [dict(latitude=63., longitude=10.)], fix)
    for args in [('x', float('nan'), 1), ('z', .1, 1), ('yaw', .3, 1), ('x', 0, 1), ('y', .1, 4)]:
        with pytest.raises(ValueError):
            validate(*args)


@pytest.mark.parametrize('axis,index', [('x',0), ('y',1), ('yaw',2)])
def test_sysid(monkeypatch, tmp_path, axis, index):
    monkeypatch.setenv('NJORD_POOL_TEST', '1')
    monkeypatch.setattr(pool, 'LOG', tmp_path)
    rclpy.init(args=['--ros-args','-p','policy_file:='+str(pool.HERE.parents[1]/'src/control/motion_supervisor/config/control_policy_agx.yaml')])
    console, supervisor, arb = pool.Console(), SafetySupervisor(), CommandArbiter()
    try:
        console.cmd = Mock()
        console.cmd.get_subscription_count.return_value = 2
        console.manual = Mock()
        supervisor._state_pub = Mock()
        arb._command_pub = Mock()
        supervisor._on_requested_mode(UInt8(data=1))
        supervisor._on_emergency_stop(UInt8(data=0))
        supervisor._on_health_state(HealthState(signals=[
            HealthSignal(name=k,state=HealthSignal.OK) for k in ('local_odometry','ground_station_heartbeat')]))
        supervisor._publish_state()
        console.receive('control',supervisor._state_pub.publish.call_args.args[0])
        console.receive('mission',pool.MissionStatus())
        odom=pool.Odometry(child_frame_id='base_link')
        odom.header.stamp=console.get_clock().now().to_msg()
        console.receive('odom',odom)
        console.receive('cmd',Twist())
        console.receive('force',pool.Float32MultiArray(data=[0.]*4))
        console.dispatch(json.dumps(dict(action='step',token='test',axis=axis,value=-.1,seconds=1.)))
        console.step()
        for elapsed in (1.2, 2.2):
            step=console.cmd.publish.call_args.args[0]
            supervisor._on_step(step)
            supervisor._publish_state()
            control=supervisor._state_pub.publish.call_args.args[0]
            assert control.effective_source==4, control.inhibit_reasons
            console.receive('control',control)
            console.run['start']=pool.clock()-elapsed
            console.step()
            msg=console.cmd.publish.call_args.args[0]
            arb._on_state(control)
            arb._on_step(msg)
            arb._publish_command()
            expected=[0.,0.,0.]
            expected[index]=-.1 if elapsed<2 else 0.
            assert pool.axes(arb._command_pub.publish.call_args.args[0])==expected
            assert not fresh_step(msg,console.get_clock().now().nanoseconds+200_000_000)
            control.emergency_stop=True
            arb._publish_command()
            assert arb._command_pub.publish.call_args.args[0]==Twist()
        console.run['heartbeat']-=2
        console.step()
        assert console.run is None
        assert '中断' in next(tmp_path.glob('*.csv')).read_text()
    finally:
        for node in (console,supervisor,arb):
            node.destroy_node()
        rclpy.shutdown()
