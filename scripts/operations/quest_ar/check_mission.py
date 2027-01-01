"""Exercise real ROS service types on an isolated localhost test domain."""
import os
import threading
import time
from unittest.mock import patch

os.environ.update(ROS_DOMAIN_ID='119', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                  RMW_IMPLEMENTATION='rmw_cyclonedds_cpp')
for key in ('ROS_STATIC_PEERS','CYCLONEDDS_URI','ROS_LOCALHOST_ONLY'):
    os.environ.pop(key,None)

import rclpy
from mission_interfaces.msg import TaskInfo
from mission import GetTaskWaypoints, SetTransitParameter, TransitConfig, SetTransitMode, Mission, ListTasks, StartTask, StopTask, SetControlMode, String
from server import Feed

rclpy.init()
node = rclpy.create_node('quest_mission_mock')
feed = Feed()
bridge = Mission(node,feed)
calls = []


def handle(req,res):
    calls.append(req)
    if isinstance(req, GetTaskWaypoints.Request):
        res.ids, res.latitudes, res.longitudes = ['5'], [63.4], [10.4]
    elif isinstance(req,ListTasks.Request):
        res.tasks = [TaskInfo(task_id='test',supports_auto_mode=True),
                     TaskInfo(task_id='off',availability=3,supports_auto_mode=True)]
    elif isinstance(req, (SetTransitMode.Request, SetTransitParameter.Request)):
        res.success = True
    else:
        res.accepted = True
    return res


def reject(action, **args):
    before = sum(not isinstance(c,ListTasks.Request) for c in calls)
    try:
        bridge.command(dict(action=action,**args))
    except ValueError:
        pass
    else:
        raise AssertionError(action)
    assert sum(not isinstance(c,ListTasks.Request) for c in calls)==before


for kind,client in bridge.clients.items():
    node.create_service(kind, client.srv_name, handle)
worker = threading.Thread(target=rclpy.spin,args=(node,))
worker.start()
try:
    assert all(c.wait_for_service(timeout_sec=2) for c in bridge.clients.values())
    prepare = dict(action='prepare',task='test')
    reject(**prepare)
    reject("pp")
    reject("joy", enabled=False)
    assert bridge.command(dict(action='preview', task='test'))['points'] == [('5', 63.4, 10.4)]
    feed.put('mission',dict(state=0,execution=''))
    feed.put('control',dict(stop=False,blocked=False,mode=0))
    bridge.requirements(String(data='{"preparation_permitted":true}'))
    for action in ('pp', 'mppi', 'se2'):
        assert bridge.command(dict(action=action))['accepted']
        assert calls[-1].mode == action
    bridge.transit(TransitConfig(revision=3))
    tuning = dict(action='tune', name='yaw_gain', value=1.25, revision=3)
    with patch('mission.subprocess.Popen') as dialog:
        request = dict(tuning, action='keyboard', inputId='a'*36)
        dialog.return_value.stdout = ['1.2\n', '=1.25\n']
        assert bridge.command(request) == {'value':'1.25'}
        assert feed.snapshot()['transitInput'] == {'id':request['inputId'], 'value':'1.2'}
        dialog.return_value.stdout = ['bad\n']
        reject(**request)
        reject(**dict(request, name='max_speed'))
        reject(**dict(request, inputId=''))
        assert dialog.call_count == 2
    assert bridge.command(tuning)['accepted']
    assert calls[-1].value == 1.25
    reject(**dict(tuning, revision=2))
    reject(**dict(tuning, name='max_speed'))
    reject(**dict(tuning, value=float('nan')))
    reject('prepare',task='off')
    token = bridge.command(prepare)['token']
    feed.put('control',dict(stop=True,blocked=False))
    reject('start',task='test',token=token)
    feed.put('control',dict(stop=False,blocked=True))
    reject(**prepare)
    feed.put('control',dict(stop=False,blocked=False,mode=1))
    token = bridge.command(prepare)['token']
    feed.execution_count += 1
    reject('start',task='test',token=token)
    token = bridge.command(prepare)['token']
    start = dict(action='start',task='test',token=token)
    assert bridge.command(start)['accepted']
    assert calls[-1].request_auto_mode and not calls[-1].dry_run and calls[-1].task_id=='test'
    reject(**start)
    reject(**prepare)
    feed.put('mission',dict(state=5,execution='current'))
    reject('manual')
    reject('se2')
    reject(**tuning)
    reject('stop',execution='old')
    assert bridge.command(dict(action='stop',execution='current'))['accepted']
    assert calls[-1].return_to_manual and calls[-1].execution_id=='current'
    feed.put('mission',dict(state=0,execution=''))
    assert bridge.command(dict(action='manual'))['accepted'] and calls[-1].requested_mode==0
    feed.layers['control'] = (time.monotonic()-4,feed.layers['control'][1])
    reject(**prepare)
    print('PASS mission guard, AUTO, duplicate, targeted stop, manual and stale data')
finally:
    rclpy.shutdown()
    worker.join()
    node.destroy_node()
