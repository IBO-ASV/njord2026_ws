"""Quest overlay with optional Mission Control. Run with the Ground ROS environment or --demo."""
import argparse
import json
import hashlib
from ipaddress import IPv4Address
from http.client import HTTPConnection, HTTPException
import math
import os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import secrets
import shutil
import ssl
import subprocess
import sys
import tempfile
import threading
import time

ROOT = Path(__file__).resolve().parent
BUILD = ROOT / 'node_modules/three/build'
FILES = {'/hud.js': ROOT / 'hud.js', '/': ROOT / 'index.html', '/scene.js': ROOT / 'scene.js',
         '/three.module.min.js': BUILD / 'three.module.min.js',
         '/three.core.min.js': BUILD / 'three.core.min.js'}


def demo():
    t = time.monotonic() * .18
    def route(a):
        return [7 * math.cos(a), 5 * math.sin(a), 0]
    return dict(demo=True, boat=route(t) + [math.atan2(5 * math.cos(t), -7 * math.sin(t))],
                plan=[route(t+i*.035) for i in range(100)],
                trail=[route(t-i*.035) for i in range(90)],
                cloud=[[10*math.cos(a), 10*math.sin(a), h*.25]
                       for i in range(360) for a in [math.radians(i)]
                       for h in (range(12) if i % 30 == 0 else (1, 6))])


class Feed:
    def __init__(self):
        self.layers = {}
        self.images = {}
        self.execution_count = 0
        self.lock = threading.Lock()

    def put(self, name, values):
        self.layers[name] = (time.monotonic(), values)

    def snapshot(self):
        now = time.monotonic()
        data = {k: v for k, (stamp, v) in self.layers.copy().items() if now-stamp < 3}
        data.update({k: stamp for k,(stamp,_) in self.images.copy().items() if now-stamp < 1})
        return data


def subscribe(feed, survey=None, sim=False):
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import read_points_numpy
    from tf2_ros import Buffer, TransformException, TransformListener
    from visualization_msgs.msg import Marker

    rclpy.init(args=[])
    node = rclpy.create_node('njord_quest_ar')
    tf = Buffer()
    listener = TransformListener(tf, node)

    def transform(points, pose):
        q = pose.rotation if hasattr(pose, 'rotation') else pose.orientation
        p = pose.translation if hasattr(pose, 'translation') else pose.position
        v = np.array([q.x, q.y, q.z])
        cross = 2 * np.cross(v, points)
        return points + q.w * cross + np.cross(v, cross) + [p.x, p.y, p.z]

    def update(name, msg):
        try:
            if name == 'cloud':
                points = read_points_numpy(msg, field_names=['x','y','z'], skip_nans=True)
                points = points[::max(1, math.ceil(len(points)/5000))]
            else:
                if msg.action != Marker.ADD or msg.type != Marker.LINE_STRIP or not msg.points:
                    feed.put(name, [])
                    return
                points = np.array([[p.x,p.y,p.z] for p in msg.points[::max(1, math.ceil(len(msg.points)/1500))]])
                points = transform(points, msg.pose)
            if msg.header.frame_id != 'odom':
                pose = tf.lookup_transform('odom', msg.header.frame_id, Time.from_msg(msg.header.stamp))
                points = transform(points, pose.transform)
            points = points[np.isfinite(points).all(axis=1)]
            if survey and name == 'cloud':
                with feed.lock:
                    feed.put('match', survey.match(points))
                    feed.put(name, points.round(3).tolist())
                return
            feed.put(name, points.round(3).tolist())
        except (TransformException, ValueError, AssertionError, KeyError) as exc:
            node.get_logger().warning(str(exc), throttle_duration_sec=5)

    from geometry_msgs.msg import PoseWithCovarianceStamped
    from sensor_msgs.msg import NavSatFix, CompressedImage, Image
    from std_msgs.msg import Float32

    def listen(kind, topic, callback):
        node.create_subscription(kind, topic, callback, qos_profile_sensor_data)

    def fix(msg):
        if msg.status.status >= 0 and abs(msg.latitude)<=90 and abs(msg.longitude)<=180:
            feed.put('fix', [msg.latitude, msg.longitude])
        else:
            feed.layers.pop('fix', None)

    def compass(msg):
        q = msg.pose.pose.orientation
        if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.01:
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            feed.put('heading', (90-math.degrees(yaw))%360)

    listen(NavSatFix, '/sensor/vehicle_gnss/fix/raw', fix)
    listen(PoseWithCovarianceStamped, '/sensor/vehicle_gnss/compass/raw', compass)
    listen(Float32, '/gui/battery_percent',
           lambda m: feed.put('battery', m.data) if 0<=m.data<=100 else None)
    try:
        from mission_interfaces.msg import MissionStatus
        from control_interfaces.msg import ControlState
        from health_interfaces.msg import HealthState
    except ImportError:
        node.get_logger().warning('Mission messages unavailable. Source install/setup.bash.')
    else:
        def mission(m):
            if m.state != 0:
                feed.execution_count += 1
            feed.put('mission', dict(task=m.task_id, state=m.state, stage=m.stage,
                     progress=round(100*m.progress) if math.isfinite(m.progress) else None,
                     message=m.message, execution=m.execution_id, profile=m.active_nav2_profile,
                     reasons=list(m.inhibit_reasons)))
        def control(m):
            feed.put('control', dict(mode=m.requested_mode, source=m.effective_source,
                     auto=m.auto_permitted, stop=m.emergency_stop,
                     blocked=bool({1,5,6,7,8,9,11}.intersection(m.inhibit_reason_codes)), reasons=list(m.inhibit_reasons)))
        def health(m):
            feed.put('health', [[s.name,s.state,s.message] for s in m.signals])
        listen(MissionStatus, '/mission/status', mission)
        listen(ControlState, '/control/state', control)
        listen(HealthState, '/health/state', health)

    def video(name, msg):
        now = time.monotonic()
        if now-feed.images.get(name,(-10,None))[0] < .16:
            return
        if isinstance(msg, CompressedImage):
            jpeg = bytes(msg.data)
            if not jpeg.startswith(b'\xff\xd8'):
                return
        else:
            if msg.encoding not in ('rgb8','bgr8') or len(msg.data)!=msg.height*msg.step or msg.step<3*msg.width:
                return
            import cv2
            image = np.frombuffer(msg.data, np.uint8).reshape(msg.height,msg.step)[:,:3*msg.width].reshape(msg.height,msg.width,3)
            if msg.encoding == 'rgb8':
                image = image[:,:,::-1]
            ok, encoded = cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,75])
            if not ok:
                return
            jpeg = encoded.tobytes()
        feed.images[name] = (now,jpeg)
    listen(CompressedImage,'/ground_video/image/compressed',lambda m:video('front',m))
    listen(CompressedImage,'/ground_video/back_cam_jpeg/compressed',lambda m:video('rear',m))
    listen(Image,'/ground_video/back_cam/image_raw',lambda m:video('rear',m))

    def vessel():
        if not survey:
            try:
                mapped = tf.lookup_transform('odom','map',Time())
                tr = mapped.transform
                if not Time.from_msg(mapped.header.stamp).nanoseconds or abs((node.get_clock().now()-Time.from_msg(mapped.header.stamp)).nanoseconds)<3e9:
                    a,b = tr.translation,tr.rotation
                    feed.put('mapTF',[a.x,a.y,a.z,b.x,b.y,b.z,b.w])
            except TransformException:
                pass
        try:
            stamped = tf.lookup_transform('odom', 'base_link', Time())
        except TransformException:
            return
        if abs((node.get_clock().now()-Time.from_msg(stamped.header.stamp)).nanoseconds) > 3e9:
            return
        p, q = stamped.transform.translation, stamped.transform.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        if all(map(math.isfinite, (p.x,p.y,p.z,yaw))):
            feed.put('attitude',[q.x,q.y,q.z,q.w])
            feed.put('boat', [p.x,p.y,p.z,yaw])

    if sim:
        from nav_msgs.msg import Path as NavPath, Odometry
        from std_msgs.msg import Bool
        from status_lights.msg import AlertLampCommand
        for color in ('red', 'yellow', 'green'):
            listen(Bool, '/'+color, lambda m, name=color: feed.put(name, m.data))
        listen(AlertLampCommand, '/alert_lamp/command', lambda m: feed.put(
            'lamp', dict(reason=m.reason, blink=m.pattern == m.PATTERN_BLINK, period=m.period)))

        def path(name, msg):
            if msg.header.frame_id in ('map', 'odom'):
                points = [p.pose.position for p in msg.poses[::max(1, math.ceil(len(msg.poses)/1200))]]
                feed.put(name, [[p.x, p.y, .12] for p in points if math.isfinite(p.x+p.y)])

        listen(NavPath, '/sim/estimated_path', lambda msg: path('trail', msg))
        def opponent(msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            feed.put('opponent', [p.x, p.y, .3, 2*math.atan2(q.z, q.w)])

        listen(Odometry, '/sim/truth/opponent', opponent)
        listen(NavPath, '/planned_path_pruned', lambda msg: path('task2Plan', msg))
        listen(NavPath, '/plan', lambda msg: path('plan', msg))
        listen(Odometry, '/sim/physics/odom', lambda msg: feed.put('physics', True))
        listen(PointCloud2, '/sim_obstacles', lambda msg: update('cloud', msg))
    for key, topic in [('cloud','/gui/livox/splat_map'), ('plan','/planned_path_marker'),
                       ('trail','/actual_path_marker')]:
        node.create_subscription(PointCloud2 if key == 'cloud' else Marker, topic,
                                 lambda msg, k=key: update(k, msg), qos_profile_sensor_data)
    node.create_timer(.1, vessel)
    return node, listener


def monitor_links(port, key):
    conn = HTTPConnection('127.0.0.1', port, timeout=.7)
    try:
        conn.request('GET', '/state', headers={'X-Key': key})
        response = conn.getresponse()
        if response.status != 200:
            return []
        return [dict(src=a, dst=b, status=status, layers=layers, quality=quality)
                for a, b, status, layers, _, _, quality in json.load(response)['links']
                if {a, b} == {'ground', 'agx'}]
    except (OSError, HTTPException, ValueError, KeyError, TypeError):
        return []
    finally:
        conn.close()


class Handler(BaseHTTPRequestHandler):
    timeout = 8

    def handle(self):
        # A speculative TCP connection must not block other clients in accept().
        if isinstance(self.connection, ssl.SSLSocket):
            try:
                self.connection.do_handshake()
            except (ssl.SSLError, ConnectionError, TimeoutError) as exc:
                print('[Quest TLS]', getattr(exc, 'reason', type(exc).__name__), file=sys.stderr)
                return
        super().handle()

    def log_message(self, *_):
        pass

    def authorized(self):
        return secrets.compare_digest(self.headers.get('Authorization','').encode(), self.server.auth)

    def do_POST(self):
        if self.path not in ('/xr-event', '/initial', '/mission') or not self.authorized():
            return self.send_error(403)
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 2048:
                raise ValueError
            event = json.loads(self.rfile.read(size))
            if self.path == '/mission':
                if not self.server.commands:
                    return self.send_error(403)
                if not isinstance(event,dict):
                    return self.send_error(400)
                try:
                    if (getattr(self.server, 'sim', False) and event.get('action') not in ('stop','manual','dismiss')
                            and not self.server.snapshot().get('physics')):
                        raise ValueError('シミュレーションの起動待ち')
                    reply = self.server.commands.command(event)
                except ValueError as exc:
                    reply = dict(error=str(exc))
                except Exception:
                    reply = dict(error='通信エラー。実行状態を確認してください')
                data = json.dumps(reply).encode()
                self.send_response(200)
                self.send_header('Content-Type','application/json')
                self.send_header('Content-Length',str(len(data)))
                self.send_header('Cache-Control','no-store')
                self.end_headers()
                self.wfile.write(data)
                return
            if self.path == '/initial':
                if not self.server.reseed:
                    return self.send_error(403)
                if (not isinstance(event, list) or len(event) != 4 or
                        any(type(x) not in (int, float) or not -10000 <= x <= 10000 for x in event)):
                    return self.send_error(400)
                self.server.reseed(event)
                self.send_response(204)
                self.end_headers()
                return
            stage, reason = event['stage'], event['reason']
            if not isinstance(stage, str) or not isinstance(reason, str):
                raise ValueError
        except (KeyError, ValueError, TypeError, RecursionError):
            return self.send_error(400)
        print(f'[Quest XR] {stage[:48]!r} {reason[:240]!r}', file=sys.stderr, flush=True)
        self.send_response(204)
        self.end_headers()

    def do_GET(self):
        if self.path in ('/front.jpg','/rear.jpg','/vessel.urdf'):
            if not self.authorized():
                return self.send_error(403)
            if self.path == '/vessel.urdf':
                data = (ROOT.parents[2]/'src/bringup/robot/urdf/robot_agx.urdf_modified.urdf').read_bytes()
                mime = 'application/xml'
            else:
                stamp,data = self.server.images.get(self.path[1:-4], (0,None))
                if not data or time.monotonic()-stamp>1:
                    self.send_response(204)
                    self.end_headers()
                    return
                mime = 'image/jpeg'
        elif self.path == '/splats':
            if not self.authorized():
                return self.send_error(403)
            data = self.server.splats
            if not data:
                return self.send_error(404)
            mime = 'application/octet-stream'
        elif self.path in ('/state', '/network', '/map'):
            if not self.authorized():
                return self.send_error(403)
            snapshot = {'/state': self.server.snapshot, '/network': self.server.network, '/map': self.server.survey}[self.path]
            data = json.dumps(snapshot(), separators=(',', ':'), allow_nan=False).encode()
            mime = 'application/json'
        elif self.path in FILES:
            data = FILES[self.path].read_bytes()
            if self.path == '/':
                if getattr(self.server, 'sim', False):
                    data = data.replace(b'<title>', b'<meta name="sim-vr"><title>')
                    data = data.replace(b'NJORD / AR', b'NJORD / SIM VR').replace(b'MR', b'VR')
                if self.server.commands:
                    data = data.replace(b'<title>', b'<meta name="mission-control"><title>')
                print('[Quest HTTP] page requested', file=sys.stderr)
                data = data.replace(b'<title>', b'<meta name="xr-events"><title>')
            mime = 'text/html' if self.path == '/' else 'text/javascript'
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header('Content-Type', mime if self.path == '/splats' or mime == 'image/jpeg' else mime+'; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Referrer-Policy', 'no-referrer')
        self.end_headers()
        self.wfile.write(data)


def reverse(*options):
    env = os.environ.copy()
    adb = shutil.which('adb')
    if not adb:
        local = Path.home() / '.local/share/njord-quest/adb/usr'
        adb = local / 'bin/adb'
        if not adb.exists():
            raise SystemExit('Install adb to use --usb.')
        env['LD_LIBRARY_PATH'] = str(local / 'lib/x86_64-linux-gnu/android')
    return subprocess.run([adb, 'reverse', *options], env=env).returncode


def wifi_certificate():
    host = str(IPv4Address(os.getenv('NJORD_QUEST_IP', '192.168.1.1')))
    folder = Path.home() / '.config/njord/quest-ar'
    folder.mkdir(mode=0o700, parents=True, exist_ok=True)
    pem = folder / ('wifi.pem' if host == '192.168.1.1' else f'wifi-{host}.pem')
    if not pem.exists() or subprocess.run(
            ['openssl', 'x509', '-in', pem, '-noout', '-checkend', '86400'],
            stdout=subprocess.DEVNULL).returncode:
        with tempfile.TemporaryDirectory(dir=folder) as tmp:
            cert, key = Path(tmp) / 'cert.pem', Path(tmp) / 'key.pem'
            subprocess.run(['openssl', 'req', '-x509', '-newkey', 'ec',
                            '-pkeyopt', 'ec_paramgen_curve:P-256', '-nodes',
                            '-days', '365', '-subj', f'/CN={host}',
                            '-addext', f'subjectAltName=IP:{host}',
                            '-addext', 'basicConstraints=critical,CA:FALSE',
                            '-addext', 'extendedKeyUsage=serverAuth',
                            '-out', cert, '-keyout', key], check=True)
            cert.chmod(0o600)
            with cert.open('ab') as out:
                out.write(key.read_bytes())
            cert.replace(pem)
    subprocess.run(['openssl', 'x509', '-in', pem, '-noout', '-fingerprint', '-sha256'],
                   stdout=sys.stderr, check=True)
    return host, str(pem), None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--sim-vr', action='store_true')
    parser.add_argument('--mission-control', action='store_true')
    parser.add_argument('--demo', action='store_true')
    parser.add_argument('--port', type=int, default=8770)
    parser.add_argument('--map', type=Path)
    parser.add_argument('--initial', type=float, nargs=4, metavar=('X','Y','Z','YAW_DEG'))
    parser.add_argument('--network-port', type=int)
    parser.add_argument('--qr', action='store_true', help='render QR even in a private output file')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--wifi', action='store_true', help='LAN HTTPS on 192.168.1.1 with local certificate')
    mode.add_argument('--usb', '--adb', action='store_true')
    mode.add_argument('--https', nargs=3, metavar=('HOST','CERT','KEY'))
    args = parser.parse_args()
    if args.sim_vr:
        if os.getenv("ROS_STATIC_PEERS"):
            IPv4Address(os.environ["ROS_STATIC_PEERS"])  # Single explicitly paired simulation host.
        if (args.demo or args.map or args.mission_control or os.getenv("ROS_DOMAIN_ID") != "116"
                or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
                or os.getenv("CYCLONEDDS_URI")
                or os.getenv("RMW_IMPLEMENTATION") != "rmw_cyclonedds_cpp"):
            parser.error("Use run_quest_sim.sh for isolated simulation")
    if args.mission_control and (args.demo or os.getenv("ROS_DOMAIN_ID") != "126" or not (args.wifi or args.https or args.usb)):
        parser.error("Mission Control requires a live Ground session on domain 126")
    if args.initial and (not args.map or args.demo):
        parser.error('--initial requires a live --map')
    survey = None
    if args.map:
        from matching import Survey, project
        survey = Survey(args.map, args.initial)
    network_key = os.environ.pop('ROSNET_KEY', '')
    if args.network_port is not None and (not network_key or not 1 <= args.network_port <= 65535):
        parser.error('network monitor requires a valid port and ROSNET_KEY')
    if not all(f.is_file() for f in FILES.values()):
        parser.error(f'Run npm ci --ignore-scripts in {ROOT}')
    if args.wifi:
        args.https = wifi_certificate()
    host = args.https[0] if args.https else '127.0.0.1'
    with ThreadingHTTPServer((host, args.port), Handler) as server:
        if args.https:
            ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            ctx.load_cert_chain(*args.https[1:])
            server.socket = ctx.wrap_socket(server.socket, server_side=True, do_handshake_on_connect=False)
        feed = Feed()
        server.sim = args.sim_vr
        server.images = feed.images
        server.commands = None
        if not args.demo:
            import rclpy
            node, listener = subscribe(feed, survey, args.sim_vr)
            if args.mission_control or args.sim_vr:
                from mission import Mission
                server.commands = Mission(node,feed,args.sim_vr)
        server.survey = lambda: survey.preview if survey else []
        server.reseed = None
        if survey:
            with args.map.open('rb') as f:
                pool = hashlib.file_digest(f, 'sha256').hexdigest() == (
                    '30d11ff3fadd7b3afa2cb60efcf8369a1b42807f17c2905653cd221da648b888')
            colors = args.map.with_suffix('.rgb.npy')
            if pool and colors.is_file():
                survey.load_rgb(colors)
            def reseed(seed):
                with feed.lock:
                    survey.set_seed(seed)
                    feed.layers.pop('match', None)
            def snapshot():
                with feed.lock:
                    data = feed.snapshot()
                return dict(project(data), preview=survey.pose is None, pool25=pool,
                            canSeed=not args.demo, initial=survey.seed, splats=len(survey.splats)//20,
                            replay=pool and os.getenv('ROS_DOMAIN_ID') == '127')
            if not args.demo:
                server.reseed = reseed
            server.snapshot = snapshot
        else:
            server.snapshot = demo if args.demo else feed.snapshot
        if args.sim_vr:
            from njord_sim.scenario import dock_segments, scenario
            world = scenario("harbor")
            harbor = dict(buoys=world.buoys, walls=[line for d in world.docks for line in dock_segments(d)])
            def sim_snapshot():
                data = feed.snapshot()
                task2_path = data.pop('task2Plan', [])
                if data.get('mission', {}).get('task') == 'task2':
                    data['plan'] = task2_path
                else:
                    data.pop('opponent', None)
                return dict(data, harbor=harbor, joyEnabled=server.commands.joy_enabled)

            server.snapshot = sim_snapshot
        server.splats = survey.splats if survey else b''
        server.network = lambda: monitor_links(args.network_port, network_key) if args.network_port else []
        token = secrets.token_urlsafe(24)
        server.auth = ('Bearer '+token).encode()
        port = server.server_port
        url = f'{"https" if args.https else "http"}://{host}:{port}/#{token}'
        if args.usb and reverse('--no-rebind', f'tcp:{port}', f'tcp:{port}'):
            raise SystemExit('Check Quest USB debugging authorization and port availability.')
        try:
            print(url, flush=True)
            if (args.qr or sys.stdout.isatty()) and (args.usb or args.https):
                subprocess.run(['/usr/bin/python3','-I','-c',
                    'import sys;sys.path.insert(0,sys.argv[1]);from quest_qr import show;show(sys.stdin.read())',
                    str(ROOT.parent)], input=url, text=True)
            if args.demo:
                server.serve_forever()
            else:
                threading.Thread(target=server.serve_forever, daemon=True).start()
                try:
                    rclpy.spin(node)
                finally:
                    server.shutdown()
                    node.destroy_node()
                    rclpy.try_shutdown()
        finally:
            if args.usb:
                reverse('--remove', f'tcp:{port}')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
