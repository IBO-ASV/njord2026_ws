"""Opt-in bridge for the fixed set of Mission Control services."""
import json
import secrets
import threading
import time

from control_interfaces.srv import SetControlMode
from mission_interfaces.srv import ListTasks, StartTask, StopTask
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool


class Mission:
    def __init__(self, node, feed):
        self.feed = feed
        self.lock = threading.Lock()
        self.confirm = None
        self.pending = None
        self.clients = {kind: node.create_client(kind, topic) for kind, topic in (
            (SetBool, '/mission/set_holonomic_pp'),
            (ListTasks, '/mission/list_tasks'), (StartTask, '/mission/start_task'),
            (StopTask, '/mission/stop_task'), (SetControlMode, '/control/set_mode'))}
        node.create_subscription(Bool, '/mission/holonomic_pp',
                                 lambda msg: feed.put('tracker', 'pp' if msg.data else 'se2'), 1)
        node.create_subscription(String, '/control/requirements', self.requirements, 1)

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

    def command(self, request):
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
        if action in ('se2', 'pp'):
            if mission.get('state') != 0 or self.pending == self.feed.execution_count:
                raise ValueError('IDLEで切り替えてください')
            self.confirm = None
            result = self.call(SetBool, data=action == 'pp')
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
