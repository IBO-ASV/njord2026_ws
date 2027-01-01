"""Check DDS interface selection and direct-input routing without hardware."""
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
from unittest.mock import patch

import pytest

ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.skipif(not Path('/opt/ros/jazzy/setup.bash').exists(), reason='ROS Jazzy required')
@pytest.mark.parametrize('role,override,route,error', [
    ('ground', '', '192.168.1.233 dev ops_lan src 192.168.1.1', ''),
    ('ground', '<CycloneDDS/>', '', ''),
    ('vessel', '', '', ''),
    ('ground', '10.42.0.233', '10.42.0.233 dev ops_lan src 10.42.0.1', ''),
    ('ground', '', '', 'No IPv4 route'),
    ('ground', '', '192.168.1.233 dev ops_lan src 10.42.0.1', 'Expected a direct route'),
    ('ground', '', '192.168.1.233 via 192.168.1.254 dev wlan0 src 192.168.1.2', 'Expected a direct route'),
    ('ground', '', 'local 192.168.1.233 dev lo src 192.168.1.233', 'Expected a direct route'),
])
def test_helper_selects_interface_and_disables_critical_link(tmp_path, role, override, route, error):
    scripts = tmp_path / 'scripts/operations'
    scripts.mkdir(parents=True)
    helper = scripts / 'run_agx_pair.sh'
    shutil.copy(ROOT / 'scripts/operations/run_agx_pair.sh', helper)
    shutil.copy(ROOT / 'scripts/operations/agx_dds.bash', scripts)
    (tmp_path / 'install').mkdir()
    (tmp_path / 'install/setup.bash').write_text('export PATH="' + str(tmp_path / 'bin') + ':$PATH"\n')
    (tmp_path / 'bin').mkdir()
    ip = tmp_path / 'bin/ip'
    ip.write_text('#!/bin/sh\n[ "$4" = "$TEST_AGX_ADDRESS" ] && [ -n "$TEST_AGX_ROUTE" ] || exit 1\nprintf "%s\\n" "$TEST_AGX_ROUTE"\n')
    ip.chmod(0o755)
    ros2 = tmp_path / 'bin/ros2'
    ros2.write_text('#!/usr/bin/python3\nimport os,sys,json\nassert "ROS_STATIC_PEERS" not in os.environ\nprint(json.dumps({"args":sys.argv[1:],"dds":os.environ.get("CYCLONEDDS_URI"),"domain":os.environ["ROS_DOMAIN_ID"],"rmw":os.environ.get("RMW_IMPLEMENTATION"),"fast_profile":os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE")}))\n')
    ros2.chmod(0o755)
    env = dict(os.environ, ROS_STATIC_PEERS='192.168.1.5')
    env.pop('NJORD_GROUND_CYCLONEDDS_URI', None)
    env.pop('NJORD_AGX_ADDRESS', None)
    env['CYCLONEDDS_URI'] = '/old/incorrect/interface.xml'
    env['TEST_AGX_ADDRESS'] = '192.168.1.233'
    env['TEST_AGX_ROUTE'] = route
    if override.startswith('<'):
        env['NJORD_GROUND_CYCLONEDDS_URI'] = override
    elif override:
        env['NJORD_AGX_ADDRESS'] = override
        env['TEST_AGX_ADDRESS'] = override
    result = subprocess.run(['bash', str(helper), role, '--no-quest'], env=env, capture_output=True, text=True)
    if error:
        assert result.returncode == 1
        assert error in result.stderr
        assert not result.stdout
        return
    result.check_returncode()
    data = json.loads(result.stdout)
    assert data['domain'] == '126'
    assert data['rmw'] == 'rmw_cyclonedds_cpp'
    assert 'enable_critical_link:=false' in data['args']
    assert data['args'][2] == ('ground_pc.launch.py' if role == 'ground' else 'agx_bringup.launch.py')
    if override.startswith('<'):
        assert data['dds'] == '<CycloneDDS/>'
        return
    assert '<RedundantNetworking>true</RedundantNetworking>' in data['dds']
    assert '<DefaultMulticastAddress>239.192.126.1</DefaultMulticastAddress>' in data['dds']
    if role == 'ground':
        ground_address = '10.42.0.1' if override else '192.168.1.1'
        assert f'address="{ground_address}" prefer_multicast="true"' in data['dds']
    else:
        for nic in ('end0', 'wlP1p1s0'):
            assert f'name="{nic}" presence_required="false"' in data['dds']


def test_vessel_cyclonedds_profile_uses_direct_agx_ground_network():
    profile = (ROOT / 'src/bringup/robot/config/cyclonedds_agx.xml').read_text()
    assert 'address="10.42.0.0"' in profile
    assert '<AllowMulticast>spdp</AllowMulticast>' in profile


@pytest.mark.skipif(not Path('/opt/ros/jazzy/setup.bash').exists(), reason='ROS Jazzy required')
@pytest.mark.parametrize('role', ['ground', 'vessel'])
def test_fastdds_does_not_use_custom_profiles_or_route(tmp_path, role):
    scripts = tmp_path / 'scripts/operations'
    scripts.mkdir(parents=True)
    helper = scripts / 'run_agx_pair.sh'
    shutil.copy(ROOT / 'scripts/operations/run_agx_pair.sh', helper)
    (tmp_path / 'install').mkdir()
    (tmp_path / 'bin').mkdir()
    (tmp_path / 'install/setup.bash').write_text(f'export PATH="{tmp_path}/bin:$PATH"\n')
    ros2 = tmp_path / 'bin/ros2'
    ros2.write_text('#!/usr/bin/python3\nimport json,os,sys\nprint(json.dumps({"args":sys.argv[1:], "env":dict(os.environ)}))\n')
    ros2.chmod(0o755)
    env = dict(os.environ, FASTRTPS_DEFAULT_PROFILES_FILE='/stale.xml', CYCLONEDDS_URI='/stale.xml')
    result = subprocess.run(['bash', str(helper), role, '--rmw', 'fastdds', '--no-quest', 'enable_nav2:=false'], env=env, capture_output=True, text=True, check=True)
    data = json.loads(result.stdout)
    assert data['env']['RMW_IMPLEMENTATION'] == 'rmw_fastrtps_cpp'
    assert data['env']['ROS_DOMAIN_ID'] == '126'
    assert 'FASTRTPS_DEFAULT_PROFILES_FILE' not in data['env']
    assert 'CYCLONEDDS_URI' not in data['env']
    assert data['args'][-1] == 'enable_nav2:=false'


@pytest.mark.parametrize('enabled', ['true', 'false'])
def test_ground_topics_follow_transport(enabled):
    pytest.importorskip('launch_ros')
    from launch import LaunchContext
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters
    from launch.utilities import perform_substitutions

    spec = importlib.util.spec_from_file_location('ground_launch', ROOT / 'src/bringup/robot/launch/ground_pc.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    with patch.object(module, 'get_package_share_directory', return_value='/tmp/zed2i_driver'):
        description = module.generate_launch_description()
    context = LaunchContext()
    context.launch_configurations['enable_critical_link'] = enabled
    nodes = {action._Node__node_name: action
             for action in description.entities if isinstance(action, Node)}
    joy = nodes['joy_node']
    remaps = [(perform_substitutions(context, src), perform_substitutions(context, dst))
              for src, dst in joy._Node__remappings]
    expected = '/critical_link/input/joy' if enabled == 'true' else '/joy'
    assert remaps == [('/joy', expected)]
    heartbeat = nodes['ground_station_heartbeat']
    params = evaluate_parameters(context, heartbeat._Node__parameters)
    assert params[0]['topic'] == ('/critical_link/input/heartbeat' if enabled == 'true' else '/heartbeat/ground_station')


@pytest.mark.skipif(not Path('/opt/ros/jazzy/setup.bash').exists(), reason='ROS Jazzy required')
@pytest.mark.parametrize('rmw,operate', [('fastdds',False), ('cyclonedds',False), ('cyclonedds',True)])
def test_ground_quest_lifetime(tmp_path, rmw, operate):
    scripts = tmp_path / 'scripts/operations'
    scripts.mkdir(parents=True)
    for name in ('run_agx_pair.sh', 'agx_dds.bash'):
        shutil.copy(ROOT / 'scripts/operations' / name, scripts)
    (tmp_path / 'install').mkdir()
    (tmp_path / 'install/setup.bash').write_text("""
ros2() {
  [[ "$*" == 'launch robot ground_pc.launch.py enable_critical_link:=false enable_nav2:=false' ]]
  kill -0 "$dashboard"
}
""")
    monitor = tmp_path / 'tools/ros2_shell_monitor/monitor.py'
    monitor.parent.mkdir(parents=True)
    monitor.write_text("""
import http.server, os, subprocess, sys
args = sys.argv
ip = '192.168.1.1' if os.environ['RMW_IMPLEMENTATION'] == 'rmw_cyclonedds_cpp' else '10.42.0.1'
if '--quest' in args:
    assert args[args.index('--quest')+1] == ip
else:
    assert args[args.index('--bind')+1] == '127.0.0.1' and os.environ['ROSNET_KEY']
assert 'ground=' + ip in args
setup = args[args.index('--ssh-init')+1]
remote = subprocess.check_output(['bash', '-ec', setup + '\\necho "$ROS_DOMAIN_ID $RMW_IMPLEMENTATION"'], text=True)
assert remote.strip() == '126 ' + os.environ['RMW_IMPLEMENTATION']
with http.server.HTTPServer(('127.0.0.1', 0), http.server.SimpleHTTPRequestHandler) as server:
    print(f'http://127.0.0.1:{server.server_port}/', flush=True)
    print('ROSNET_KEY private-test-key', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print('stopped', file=sys.stderr)
""")
    env = dict(os.environ, HOME=str(tmp_path), XDG_RUNTIME_DIR=str(tmp_path),
               NJORD_GROUND_CYCLONEDDS_URI='<CycloneDDS/>')
    (scripts/'quest_ar').mkdir()
    (scripts/'quest_ar/server.py').write_text("""
import http.server, os, sys
assert ('--mission-control' in sys.argv) == (os.environ['EXPECT_OPERATE']=='1')
assert '--wifi' in sys.argv and '--network-port' in sys.argv and os.environ['ROSNET_KEY']
with http.server.HTTPServer(('127.0.0.1',0), http.server.SimpleHTTPRequestHandler) as server:
    print(f'http://127.0.0.1:{server.server_port}/#mr-private',flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
""")
    env['EXPECT_OPERATE'] = '1' if operate else '0'
    opts = [] if rmw == 'cyclonedds' else ['--quest', '10.42.0.1', '--rmw', rmw]
    if operate:
        opts.append('--mission-control')
    result = subprocess.run(['bash', str(scripts / 'run_agx_pair.sh'), 'ground', *opts, 'enable_nav2:=false'],
                            env=env, capture_output=True, text=True, timeout=20, check=True)
    assert ('MR / Network' in result.stdout) == (rmw == 'cyclonedds')
    assert 'mr-private' not in result.stdout
    assert 'private-test-key' not in result.stdout
    assert 'Show QR again:' in result.stdout
    assert 'stopped' in result.stderr
    assert not list(tmp_path.glob('njord-pair.*'))
