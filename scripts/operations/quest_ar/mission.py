"""Opt-in bridge for the fixed set of Mission Control services."""
import json
import math
import re
import secrets
import subprocess
import sys
import threading
from pathlib import Path
import time

from control_interfaces.srv import SetControlMode
from mission_interfaces.msg import TransitConfig
from mission_interfaces.srv import GetTaskWaypoints, ListTasks, SetTransitMode, SetTransitParameter, StartTask, StopTask
from std_msgs.msg import String


FIELDS = ('reference_speed', 'position_gain', 'yaw_gain', 'lookahead')


class Mission:
    def __init__(self, node, feed, sim=False):
        self.joy_enabled = None
        if sim:
            from sensor_msgs.msg import Joy
            pub = node.create_publisher(Joy, '/joy', 1)
            self.joy_enabled = True

            def heartbeat():
                if self.joy_enabled:
                    joy = Joy(axes=[0.0]*8, buttons=[0]*11)
                    joy.header.stamp = node.get_clock().now().to_msg()
                    pub.publish(joy)

            node.create_timer(.05, heartbeat)
        self.feed = feed
        self.lock = threading.Lock()
        self.keyboard = threading.Lock()
        self.dialog = None
        self.confirm = None
        self.pending = None
        self.clients = {kind: node.create_client(kind, topic) for kind, topic in (
            (SetTransitMode, '/mission/set_transit_mode'),
            (SetTransitParameter, '/mission/set_transit_parameter'),
            (GetTaskWaypoints, '/mission/get_task_waypoints'),
            (ListTasks, '/mission/list_tasks'), (StartTask, '/mission/start_task'),
            (StopTask, '/mission/stop_task'), (SetControlMode, '/control/set_mode'))}
        node.create_subscription(TransitConfig, '/mission/transit_config', self.transit, 1)
        node.create_subscription(String, '/control/requirements', self.requirements, 1)

    def transit(self, msg):
        self.feed.put('tracker', dict(mode=msg.mode,
                                      revision=msg.revision,
                                      values={name: getattr(msg, name) for name in FIELDS}))

    def requirements(self, msg):
        try:
            obj = json.loads(msg.data)
        except (ValueError, RecursionError):
            obj = None
        self.feed.put('preparation', isinstance(obj, dict) and obj.get('preparation_permitted') is True)

    def call(self, kind, **args):
        client = self.clients[kind]
        if not client.service_is_ready():
            raise ValueError('サービス未接続')
        done = threading.Event()
        future = client.call_async(kind.Request(**args))
        future.add_done_callback(lambda _: done.set())
        if not done.wait(3):
            future.cancel()
            raise ValueError('応答不明。実行状態を確認してください')
        return future.result()

    def ready(self):
        state = self.feed.snapshot()
        mission, control = state.get('mission'), state.get('control')
        if not mission or not control or 'preparation' not in state:
            raise ValueError('状態・安全条件の受信待ち')
        if mission['state'] != 0 or self.pending == self.feed.execution_count:
            raise ValueError('実行中または開始結果待ち')
        if control['stop'] or control['blocked'] or not state['preparation']:
            raise ValueError('安全条件を満たしていません')

    def ground_input(self, request):
        # Waiting for a number must never block a stop request.
        token = request.get('inputId')
        if not isinstance(token, str) or not re.fullmatch('[0-9a-f-]{36}', token):
            raise ValueError('入力画面を開き直してください')
        with self.keyboard:
            if request['action'] == 'dismiss':
                if self.dialog and self.dialog[0] == token:
                    self.dialog[1].terminate()
                return {}
            state = self.feed.snapshot()
            config, name = state.get('tracker'), request.get('name')
            if (state.get('mission', {}).get('state') != 0 or not config or name not in FIELDS
                    or request.get('revision') != config['revision']
                    or (config['mode'] == 'mppi' and name != 'reference_speed')
                    or (name == 'position_gain' and config['mode'] == 'pp')):
                raise ValueError('設定を選び直してください')
            if self.dialog:
                self.dialog[1].terminate()
            process = subprocess.Popen(
                [sys.executable, '-I', str(Path(__file__).with_name('numeric_input.py')),
                 name, str(config['values'][name])], stdout=subprocess.PIPE, text=True)
            self.dialog = token, process
        try:
            with process:
                for line in process.stdout:
                    text = line.strip()
                    if not re.fullmatch(r'=?[0-9]{0,3}(?:[.][0-9]{0,5})?', text):
                        process.terminate()
                        raise ValueError('数値を確認してください')
                    if text.startswith('='):
                        return dict(value=text[1:])
                    self.feed.put('transitInput', dict(id=token, value=text))
            if process.returncode and process.returncode > 0:
                raise ValueError('Ground PC の入力画面を開けません')
            raise ValueError('入力を取り消しました')
        finally:
            with self.keyboard:
                if self.dialog and self.dialog[1] is process:
                    self.dialog = None

    def command(self, request):
        if request.get('action') in ('keyboard', 'dismiss'):
            return self.ground_input(request)
        if request.get('action') == 'preview':
            task = request.get('task')
            if not isinstance(task, str) or not 0 < len(task) <= 128:
                raise ValueError('タスクを選び直してください')
            result = self.call(GetTaskWaypoints, task_id=task)
            if result.error:
                raise ValueError(result.error)
            return dict(points=list(zip(result.ids, result.latitudes, result.longitudes)))
        if not self.lock.acquire(False):
            raise ValueError('送信処理中')
        try:
            return self.dispatch(request)
        finally:
            self.lock.release()

    def dispatch(self, request):
        action = request['action']
        task = request.get('task')
        mission = self.feed.snapshot().get('mission', {})
        if action == 'joy':
            if self.joy_enabled is None or type(request.get('enabled')) is not bool:
                raise ValueError('SIM 専用')
            self.joy_enabled = request['enabled']
            return dict(accepted=True, message='/joy ON' if self.joy_enabled else '/joy OFF')
        if action in ('se2', 'pp', 'mppi', 'tune'):
            if mission.get('state') != 0 or self.pending == self.feed.execution_count:
                raise ValueError('IDLEで切り替えてください')
            self.confirm = None
            if action == 'tune':
                config = self.feed.snapshot().get('tracker')
                name, value = request.get('name'), request.get('value')
                if not config or config['revision'] != request.get('revision'):
                    raise ValueError('設定を再受信してから選び直してください')
                if name not in FIELDS or type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError('入力値を確認してください')
                result = self.call(SetTransitParameter, revision=config['revision'],
                                   name=name, value=float(value))
            else:
                result = self.call(SetTransitMode, mode=action)
            return dict(accepted=result.success, message=result.message)
        if action == 'list':
            return dict(tasks=[dict(id=t.task_id, name=t.display_name,
                                    enabled=t.availability <= 1 and t.supports_auto_mode)
                               for t in self.call(ListTasks).tasks])
        if action == 'prepare':
            self.ready()
            if not any(t['id'] == task and t['enabled'] for t in self.dispatch({'action':'list'})['tasks']):
                raise ValueError('タスクを利用できません')
            self.ready()
            token = secrets.token_urlsafe(18)
            self.confirm = (token, task, self.feed.execution_count, time.monotonic()+8)
            return dict(token=token)
        if action == 'start':
            ticket, self.confirm = self.confirm, None
            if (not ticket or ticket[:3] != (request.get('token'), task, self.feed.execution_count)
                    or ticket[3] < time.monotonic()):
                raise ValueError('開始確認が必要です')
            self.ready()
            if not self.clients[StartTask].service_is_ready():
                raise ValueError('開始サービス未接続')
            self.pending = self.feed.execution_count
            response = self.call(StartTask, task_id=task, request_auto_mode=True,
                                 dry_run=False, request_id='quest-'+secrets.token_hex(16))
            if not response.accepted:
                self.pending = None
        elif action == 'stop':
            self.confirm = None
            execution = request.get('execution')
            if not execution or execution != mission.get('execution') or not 1 <= mission['state'] <= 7:
                raise ValueError('実行IDを確認できません')
            response = self.call(StopTask, execution_id=execution, return_to_manual=True)
        elif action == 'manual':
            self.confirm = None
            if not mission or 1 <= mission['state'] <= 7:
                raise ValueError('実行状態を確認し、停止操作を使用してください')
            if self.feed.snapshot().get('control',{}).get('mode') != 1:
                raise ValueError('AUTO要求を確認できません')
            response = self.call(SetControlMode, requested_mode=0, request_id='quest-'+secrets.token_hex(16))
        else:
            raise ValueError('不明な操作')
        return dict(accepted=response.accepted, message=response.message)
