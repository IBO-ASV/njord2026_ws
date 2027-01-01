"""Read-only Quest overlay. Run with the Ground ROS environment or --demo."""
import argparse
import json
import hashlib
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
        self.lock = threading.Lock()

    def put(self, name, values):
        self.layers[name] = (time.monotonic(), values)

    def snapshot(self):
        now = time.monotonic()
        return {k: v for k, (stamp, v) in self.layers.copy().items() if now-stamp < 3}


def subscribe(feed, survey=None):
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

    def vessel():
        try:
            stamped = tf.lookup_transform('odom', 'base_link', Time())
        except TransformException:
            return
        if abs((node.get_clock().now()-Time.from_msg(stamped.header.stamp)).nanoseconds) > 3e9:
            return
        p, q = stamped.transform.translation, stamped.transform.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        if all(map(math.isfinite, (p.x,p.y,p.z,yaw))):
            feed.put('boat', [p.x,p.y,p.z,yaw])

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
        if self.path not in ('/xr-event', '/initial') or not self.authorized():
            return self.send_error(403)
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 2048:
                raise ValueError
            event = json.loads(self.rfile.read(size))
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
        if self.path == '/splats':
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
                print('[Quest HTTP] page requested', file=sys.stderr)
                data = data.replace(b'<title>', b'<meta name="xr-events"><title>')
            mime = 'text/html' if self.path == '/' else 'text/javascript'
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header('Content-Type', mime if self.path == '/splats' else mime+'; charset=utf-8')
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
    host = '192.168.1.1'
    folder = Path.home() / '.config/njord/quest-ar'
    folder.mkdir(mode=0o700, parents=True, exist_ok=True)
    pem = folder / 'wifi.pem'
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
        if not args.demo:
            import rclpy
            node, listener = subscribe(feed, survey)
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
