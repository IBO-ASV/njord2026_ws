"""Local pool experiment server. All mutations run on the ROS executor."""
import csv
import json
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from control_interfaces.msg import ControlState
from control_interfaces.srv import SetControlMode
from mission_interfaces.msg import MissionStatus
from mission_interfaces.srv import StartTask, StopTask
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, Imu, PointCloud2, Image
from std_srvs.srv import SetBool
from std_msgs.msg import String, Float32MultiArray
from motion_supervisor.pool_step import validate

HERE = Path(__file__).resolve().parent
LOG = Path.home() / 'pool_runs'
GAINS = ['control.' + key for key in ('p.surge', 'p.sway', 'p.yaw', 'i.surge',
                                        'd.surge', 'ff.surge', 'd.filter_tau_sec')]
TASK = 'task1_skip_1_1'
OPTIONS = {
    'enable_thruster': False, 'thruster_use_velocity_feedback': False,
    'enable_um982': False, 'enable_um982_rtk': False, 'enable_lidar': True,
    'enable_glim': True, 'enable_zed2i': True, 'enable_task_perception': False,
    'enable_nav2': False, 'enable_bms': True, 'enable_sbus': False,
}


def launch_args(options):
    if options.keys() != OPTIONS.keys() or any(type(v) is not bool for v in options.values()):
        raise ValueError('起動設定が不正')
    if (options['thruster_use_velocity_feedback'] or options['enable_um982_rtk']) and not options['enable_um982']:
        raise ValueError('速度フィードバック・RTKにはUM982が必要')
    if options['enable_glim'] and not options['enable_lidar']:
        raise ValueError('GLIMにはLiDARが必要')
    return ['ros2','launch','robot','agx_bringup.launch.py','task:=task1',
            'enable_foxglove_bridge:=false', *[f'{key}:={str(options[key]).lower()}' for key in OPTIONS]]
clock = time.monotonic


def axes(twist):
    return [twist.linear.x, twist.linear.y, twist.angular.z]


def check_route(points, fix):
    if len(points) != 2 or fix.status.status < 0:
        raise ValueError('2点とGNSS測位が必要')
    xy = [((p['longitude'] - fix.longitude) * 111320 * math.cos(math.radians(fix.latitude)),
           (p['latitude'] - fix.latitude) * 111320) for p in points]
    if not all(math.hypot(*p) <= 25 for p in xy) or not 1 <= math.dist(*xy) <= 25:
        raise ValueError('現在地から25 m以内、点間1–25 mの2点を確認')
    return xy


class Console(Node):
    def __init__(self):
        super().__init__('pool_console')
        self.calls = queue.Queue(16)
        self.samples = {}
        self.run = self.proc = self.pending = None
        self.note = '待機'
        self.map_started = 0
        self.mapping = '停止中'
        self.gains = {}
        self.boat = None
        self.options = OPTIONS.copy()
        self.cmd = self.create_publisher(TwistStamped, '/pool/step', 1)
        for key, typ, topic in [
            ('control', ControlState, '/control/state'), ('mission', MissionStatus, '/mission/status'),
            ('bag', String, '/agx/rosbag/recording_status'),
            ('feedback', Odometry, '/odometry/um982_feedback'),
            ('odom', Odometry, '/odometry/filtered/local'), ('force', Float32MultiArray, '/debug/current_force'),
            ('cmd', Twist, '/cmd_vel'), ('fix', NavSatFix, '/sensor/vehicle_gnss/fix/raw'),
            ('course', String, '/course_editor/state'), ('lidar', PointCloud2, '/livox/lidar'),
            ('imu', Imu, '/livox/imu_raw'), ('zed', Image, '/zed2i/left/image_rect'),
            ('glim', Odometry, '/glim_node/odom')]:
            self.create_subscription(typ, topic, lambda m, k=key: self.receive(k, m), qos_profile_sensor_data)
        base = '/thruster_controller_node/'
        self.rpc_clients = {
            'bag': self.create_client(SetBool, '/agx/rosbag/set_recording'),
            'get': self.create_client(GetParameters, base+'get_parameters'),
            'set': self.create_client(SetParametersAtomically, base+'set_parameters_atomically'),
            'mode': self.create_client(SetControlMode, '/control/set_mode'),
            'course': self.create_client(SetParametersAtomically, '/course_editor/apply'),
            'start': self.create_client(StartTask, '/mission/start_task'),
            'cancel': self.create_client(StopTask, '/mission/stop_task')}
        self.create_service(SetParametersAtomically, '/pool/action', self.service)
        self.create_timer(.05, self.tick)

    def receive(self, key, msg):
        if key in ('lidar', 'imu', 'zed', 'glim'):
            msg = True
        self.samples[key] = clock(), msg

    def sample(self, key, timeout=1):
        stamp, msg = self.samples.get(key, (-100, None))
        return msg if clock()-stamp < timeout else None

    def call(self, name, request):
        client = self.rpc_clients[name]
        if not client.service_is_ready():
            raise ValueError(client.srv_name + ' 未接続')
        self.pending = name, client.call_async(request), clock()
        self.note = name + ' 応答待ち'

    def finish_call(self):
        name, future, start = self.pending
        if not future.done() and clock()-start < 4:
            return
        self.pending = None
        if not future.done():
            future.cancel()
            self.note = name + ' タイムアウト。状態を再確認'
            return
        reply = future.result()
        if name == 'get':
            if len(reply.values) != len(GAINS) or any(v.type != 3 for v in reply.values):
                raise ValueError('ゲインの型を確認')
            self.gains = dict(zip(GAINS, [v.double_value for v in reply.values]))
            self.note = '現在値を取得'
        elif name == 'bag':
            self.note = reply.message
        elif name in ('set', 'course'):
            self.note = reply.result.reason or ('適用済み' if reply.result.successful else '拒否')
            if name == 'set' and reply.result.successful:
                self.call('get', GetParameters.Request(names=GAINS))
        else:
            self.note = ('受付 ' if reply.accepted else '拒否 ') + reply.message

    def service(self, request, response):
        try:
            param, = request.parameters
            if param.name != 'action' or param.value.type != 4:
                raise ValueError('action required')
            response.result.reason = self.dispatch(param.value.string_value)
            response.result.successful = True
        except Exception as exc:
            response.result.reason = str(exc)
        return response

    def status(self):
        c, m, o = self.sample('control', .4), self.sample('mission'), self.sample('odom', .4)
        course = self.sample('course', 3)
        route = json.loads(course.data) if course else {}
        fix = self.sample('fix', 2)
        bag = self.sample('bag', 3)
        return dict(bag=json.loads(bag.data) if bag else None, key_ok=os.access('/etc/njord/critical_link.key', os.R_OK),
                    um982=Path('/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0').exists(),note=self.note, mapping=self.mapping, gains=self.gains, options=self.options,
                    boat=self.boat is not None, feedback=bool(self.sample('feedback', .5)),
                    sensors={k: bool(self.sample(k, 2)) for k in ('lidar','imu','glim','zed')},
                    neutral=self.neutral(c), control=None if not c else [c.requested_mode, c.effective_source, c.emergency_stop,
                                                c.auto_permitted, list(c.inhibit_reasons)],
                    mission=None if not m else [m.state, m.task_id, m.stage, m.message],
                    speed=axes(o.twist.twist) if o else None,
                    position=[fix.latitude, fix.longitude] if fix and fix.status.status >= 0 else None,
                    points=route.get('waypoints') if route.get('task_id') == TASK else None,
                    revision=route.get('revision'), running=self.run is not None)

    def neutral(self, control):
        if not control or control.effective_source not in (0, 1):
            return False
        cmd = self.sample('cmd', .25)
        return cmd is not None and all(value == 0 for value in axes(cmd))

    def dispatch(self, raw):
        if len(raw) > 4096:
            raise ValueError('request too large')
        data = json.loads(raw)
        action = data['action']
        if action == 'status':
            if self.run and data.get('token') == self.run['token']:
                self.run['heartbeat'] = clock()
            return json.dumps(self.status(), allow_nan=False)
        c, m = self.sample('control', .4), self.sample('mission')
        if action == 'stop':
            self.stop('操作停止')
            self.manual()
            if m and 1 <= m.state <= 7 and m.execution_id:
                self.call('cancel', StopTask.Request(execution_id=m.execution_id, return_to_manual=True))
            return '停止要求。MANUALと実出力を確認'
        if action == 'shutdown' and self.boat:
            bag = self.sample('bag',3)
            if bag and json.loads(bag.data)['state'] in ('RECORDING','STARTING','STOPPING'):
                raise ValueError('先に実験ログを保存')
            if self.run or (c and (c.requested_mode or not self.neutral(c))) or (m and 1 <= m.state <= 7):
                raise ValueError('先に停止し、MANUAL・ZEROを確認')
            os.killpg(self.boat.pid, signal.SIGINT)
            return '艇システム終了要求'
        if action == 'map_stop' and self.proc and self.mapping == '収録処理中':
            os.killpg(self.proc.pid, signal.SIGINT)
            self.mapping = '保存中'
            return self.mapping
        if self.run or self.proc or self.pending:
            raise ValueError('実行中または応答待ち')
        if action in ('preview','launch'):
            args = launch_args(data['options'])
            if action == 'preview':
                return ' '.join(args)
            if self.boat or self.count_publishers('/control/state') or self.count_publishers('/livox/lidar'):
                raise ValueError('別のシステムが起動中')
            if data['options']['enable_thruster'] and data.get('confirm') != 'THRUSTER':
                raise ValueError('推進器の有効化を確認')
            if data['options']['enable_thruster'] and not os.access('/etc/njord/critical_link.key', os.R_OK):
                raise ValueError('地上局との共有鍵 /etc/njord/critical_link.key を確認')
            if data['options']['enable_um982'] and not Path('/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0').exists():
                raise ValueError('UM982 のUSBポートが未接続')
            if os.getenv('NJORD_POOL_TEST') != '1':
                raise ValueError('専用起動スクリプトを使用')
            with (LOG/'bringup.log').open('a') as log:
                self.boat = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            self.gains = {}
            self.options = data['options']
            self.note = '起動要求済み。Control/Missionを確認'
            return self.note
        if action == 'map':
            if self.boat or self.count_publishers('/control/state') or self.count_publishers('/livox/lidar'):
                raise ValueError('先に艇のbringupとLiDARを停止')
            script = Path.home()/'campus_mapping_ws/install/campus_mapping/lib/campus_mapping/start_mapping.sh'
            with (LOG/'mapping.log').open('a') as log:
                self.proc = subprocess.Popen([str(script), 'siota', '25m'], stdout=log,
                                             stderr=subprocess.STDOUT, start_new_session=True)
            self.map_started = time.time()
            self.mapping = '収録処理中'
            return '事前チェック開始。センサとログを確認'
        if action in ('record','finish'):
            self.call('bag', SetBool.Request(data=action=='record'))
            return self.note
        if action == 'get':
            self.call('get', GetParameters.Request(names=GAINS))
            return self.note
        if not self.neutral(c) or not m or m.state != 0 or c.emergency_stop:
            raise ValueError('Control/Missionの更新、IDLE、非常停止状態、操縦スティックの中立を確認')
        if action == 'step':
            if c.requested_mode != 1 or c.sbus_command_fresh or c.nav_command_fresh:
                raise ValueError('同定用AUTO待機と他の入力の停止を確認')
            self.start_step(data)
            return self.note
        if c.requested_mode != 0:
            raise ValueError('MANUALで操作')
        if action == 'auto':
            if self.cmd.get_subscription_count() < 2 or c.nav_command_fresh or c.sbus_command_fresh:
                raise ValueError('同定用制御ノードとNav2停止を確認')
            self.measurements()
            self.manual(1)
            return 'AUTO要求。次に軸と指令を確認'
        if action == 'set':
            if not self.gains or data.get('previous') != self.gains:
                raise ValueError('現在値を再取得')
            gains = data['gains']
            if set(gains) != set(GAINS) or not all(type(v) in (float,int) and math.isfinite(v)
                                                   and 0 <= v <= 1000 for v in gains.values()):
                raise ValueError('ゲインが不正')
            params = [Parameter(k, value=float(v)).to_parameter_msg() for k,v in gains.items()]
            self.call('set', SetParametersAtomically.Request(parameters=params))
        elif action in ('load','save','waypoint'):
            edit = dict(action=action, task_id=TASK)
            if action != 'load':
                state = self.status()
                fix = self.sample('fix', 2)
                if not state['points'] or not fix or state['revision'] != data['revision']:
                    raise ValueError('GNSSと経路の再読込が必要')
                points = data['points']
                check_route(points, fix)
                if action == 'waypoint':
                    if not self.sample('odom', .35) or not self.options['enable_thruster'] or not self.boat:
                        raise ValueError('艇システム、推進器、自己位置を確認')
                    if points != state['points']:
                        raise ValueError('保存済みの2点を再読込')
                    self.call('start', StartTask.Request(task_id=TASK, request_auto_mode=True,
                                                         request_id=str(uuid.uuid4())))
                    return self.note
                course = json.loads(self.sample('course', 3).data)
                edit.update(revision=data['revision'], waypoints=points, buoys=course['buoys'])
            param = Parameter('edit', value=json.dumps(edit)).to_parameter_msg()
            self.call('course', SetParametersAtomically.Request(parameters=[param]))
        else:
            raise ValueError('unknown action')
        return self.note

    def manual(self, mode=0):
        client = self.rpc_clients['mode']
        if not client.service_is_ready():
            raise ValueError('モード切替未接続。プロポと非常停止を確認')
        client.call_async(SetControlMode.Request(requested_mode=mode, request_id=str(uuid.uuid4())))

    def start_step(self, data):
        axis, value, seconds = data['axis'], float(data['value']), float(data['seconds'])
        validate(axis, value, seconds)
        if not data.get('token') or self.cmd.get_subscription_count() < 2:
            raise ValueError('同定用SupervisorとArbiterの起動を確認')
        self.measurements()
        path = LOG / (time.strftime('%Y%m%d-%H%M%S') + '-' + axis + '-' + uuid.uuid4().hex[:6] + '.csv')
        stream = path.open('x', buffering=1)
        writer = csv.writer(stream)
        writer.writerow(['unix_ns','elapsed_s','axis','target','duration_s','step','cmd_x','cmd_y',
                         'cmd_yaw','vx','vy','wz','RR_norm','RL_norm','FR_norm','FL_norm','odom_ns','event'])
        self.run = dict(axis=axis, value=value, seconds=seconds, token=data['token'], start=clock(),
                        heartbeat=clock(), stream=stream, writer=writer)
        self.note = path.name

    def measurements(self):
        if self.options['thruster_use_velocity_feedback'] and not self.sample('feedback', .35):
            raise ValueError('UM982速度フィードバック途絶')
        o, f, cmd = self.sample('odom', .35), self.sample('force', .35), self.sample('cmd', .35)
        if not o or o.child_frame_id.strip('/') != 'base_link' or not f or len(f.data) != 4 or not cmd:
            raise ValueError('base_link速度・4基の推力・cmd_velの更新を確認')
        values = axes(cmd) + axes(o.twist.twist) + list(f.data)
        stamp = o.header.stamp.sec * 10**9 + o.header.stamp.nanosec
        if not all(map(math.isfinite, values)) or not 0 <= self.get_clock().now().nanoseconds-stamp < 500_000_000:
            raise ValueError('計測値または時刻異常')
        return values + [stamp]

    def publish(self, axis='x', value=0.):
        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        setattr(msg.twist.angular if axis == 'yaw' else msg.twist.linear,
                'z' if axis == 'yaw' else axis, value)
        self.cmd.publish(msg)

    def stop(self, reason):
        run, self.run = self.run, None
        if run:
            self.publish()
            self.note = reason + ' ' + Path(run['stream'].name).name
            try:
                self.manual()
            finally:
                with run['stream']:
                    run['writer'].writerow([time.time_ns(), clock()-run['start']] + ['']*15 + [reason])

    def step(self):
        run = self.run
        t = clock()-run['start']
        c, m = self.sample('control', .25), self.sample('mission')
        if (not c or not m or m.state != 0 or c.emergency_stop or c.requested_mode != 1
                or c.sbus_command_fresh or c.effective_source not in (0, 4)
                or clock()-run['heartbeat'] > .75 or (t > .6 and (not c.auto_permitted or c.effective_source != 4))):
            reason = '、'.join(c.inhibit_reasons) if c else '制御状態の途絶'
            self.stop('中断：' + (reason or '通信・許可・他の操船入力を確認'))
            return
        values = self.measurements()
        if t >= 2+run['seconds']:
            self.stop('完了')
            return
        value = run['value'] if 1 <= t < 1+run['seconds'] else 0.
        self.publish(run['axis'], value)
        run['writer'].writerow([time.time_ns(), t, run['axis'], run['value'], run['seconds'], value, *values, ''])

    def tick(self):
        try:
            if self.boat and self.boat.poll() is not None:
                self.note = f'艇システム終了 rc={self.boat.returncode}。bringup.log を確認'
                self.boat = None
            if self.run:
                self.step()
            if self.pending:
                self.finish_call()
            if self.proc and self.proc.poll() is not None:
                sessions = (Path.home()/'campus_maps/sessions').glob('siota_25m_*')
                session = max(sessions, key=lambda p:p.name, default=None)
                if session and session.stat().st_mtime >= self.map_started-1:
                    files = (session/'glim_dump/graph.txt', session/'bag/metadata.yaml')
                    saved = all(f.is_file() and f.stat().st_size > 0 for f in files)
                    self.mapping = ('保存ファイルあり ' if saved else '保存不完全 ') + str(session)
                else:
                    self.mapping = f'終了 rc={self.proc.returncode}。mapping.log を確認'
                self.proc = None
        except Exception as exc:
            self.note = str(exc)
            if self.run:
                self.stop(self.note)
        if not self.calls.empty():
            raw, result, deadline = self.calls.get_nowait()
            if clock() < deadline:
                try:
                    result.put((200, self.dispatch(raw)))
                except Exception as exc:
                    result.put((400, str(exc)))


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, code, data, mime='text/plain'):
        self.send_response(code)
        self.send_header('Content-Type', mime+'; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Frame-Options', 'DENY')
        self.end_headers()
        self.wfile.write(data.encode())

    def do_GET(self):
        if self.path == '/':
            self.reply(200, '<!doctype html><html lang="ja"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>潮田公園 | 実験</title><body style="margin:0"><script src="/panel.js"></script></body></html>', 'text/html')
        elif self.path == '/panel.js':
            self.reply(200, (HERE/'panel.js').read_text(), 'text/javascript')
        else:
            self.send_error(404)

    def do_POST(self):
        if (self.path != '/action' or self.headers.get('Host') != '127.0.0.1:8787'
                or self.headers.get('Origin') != 'http://127.0.0.1:8787'
                or self.headers.get('Content-Type') != 'application/json'):
            return self.send_error(403)
        length = int(self.headers.get('Content-Length', '0'))
        if not 0 < length <= 4096:
            return self.send_error(400)
        result = queue.Queue(1)
        try:
            self.server.node.calls.put_nowait((self.rfile.read(length), result, clock()+1))
            self.reply(*result.get(timeout=1.5))
        except (queue.Empty, queue.Full):
            self.send_error(503)


def main():
    LOG.mkdir(exist_ok=True)
    rclpy.init()
    node = Console()
    with ThreadingHTTPServer(('127.0.0.1', 8787), Handler) as server:
        server.node = node
        threading.Thread(target=server.serve_forever, daemon=True).start()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            server.shutdown()
            if node.boat and node.boat.poll() is None:
                os.killpg(node.boat.pid, signal.SIGINT)
                node.boat.wait()
            if node.proc and node.proc.poll() is None:
                if node.mapping == '収録処理中':
                    os.killpg(node.proc.pid, signal.SIGINT)
                node.proc.wait()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
