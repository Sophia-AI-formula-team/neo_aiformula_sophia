"""Local OA overlay, telemetry capture and operator-controlled video."""
import argparse
import base64
from collections import deque
import json
import os
import shlex
from pathlib import Path
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = Path(__file__).resolve().parent


class Monitor:
    def __init__(self, root):
        self.root = root
        self.lock = threading.RLock()
        self.sequence = 0
        self.jpeg = None
        self.connection = '正在连接'
        self.connected = False
        self.last = {}
        self.preroll = deque(maxlen=50)
        self.run = None
        self.idle_since = None
        self.recording = False
        self.paused = False
        self.result = ''
        self.error = ''
        self.exporting = 0

    def finished(self, folder, summary, error):
        with self.lock:
            self.exporting -= 1
            self.result = str(folder)
            if error:
                self.error = '导出失败 ' + str(error)

    def finish(self):
        if self.run:
            self.exporting += 1
            self.run.finish(self.finished)
            self.run = None
        self.preroll.clear()
        self.recording = False

    def receive(self, event, image):
        event['pc_ns'] = time.time_ns()
        key, data = event['kind'], event['data']
        now = time.monotonic()
        with self.lock:
            self.connected = True
            if key == 'heartbeat':
                if not any(data.values()):
                    if self.idle_since is None:
                        self.idle_since = now
                    if now - self.idle_since >= 5:
                        if self.run:
                            self.finish()
                        self.paused = False
                else:
                    self.idle_since = None
                return
            if key == 'frame':
                self.jpeg = image
                self.sequence += 1
            self.last[key] = (now, data)
            # The motor controller and odometry can continue after a run ends.
            if key not in ('odom', 'gate'):
                self.idle_since = None
            if self.paused:
                return
            if not self.run:
                if key in ('odom', 'gate'):
                    self.preroll.append(event)
                    return
                self.run = Run(self.root)
                for sample in self.preroll:
                    if 0 <= event['rx_ns'] - sample['rx_ns'] < 2_000_000_000:
                        self.run.append(sample)
                self.preroll.clear()
            self.run.append(event, image, self.recording)

    def disconnect(self, message):
        with self.lock:
            if self.connected and self.run:
                self.run.append(dict(kind='disconnect', data={}, stamp_ns=None,
                                     pc_ns=time.time_ns(), rx_ns=None))
            self.connected = False
            self.connection = message
            self.preroll.clear()
            self.idle_since = None

    def action(self, name):
        with self.lock:
            if name == 'record':
                self.recording = True
                self.paused = False
            elif name == 'stop':
                self.recording = False
                if self.run:
                    self.run.clip = None
            elif name == 'finish':
                self.finish()
                self.paused = True
            elif name == 'snapshot':
                if not self.jpeg or time.monotonic() - self.last['frame'][0] > 3:
                    raise ValueError('当前没有实时规划帧')
                path = (self.run.folder if self.run else self.root) / ('oa_' + run_name() + '.jpg')
                path.write_bytes(self.jpeg)
                self.result = str(path)
            elif name == 'resume':
                self.paused = False
            else:
                raise ValueError('未知操作')

    def state(self):
        with self.lock:
            now = time.monotonic()
            age = {key: round(now - value[0], 2) for key, value in self.last.items()}
            fresh = {key: data for key, (_, data) in self.last.items() if age[key] < 3}
            return dict(sequence=self.sequence, age=age, connected=self.connected,
                        connection=self.connection, frame=fresh.get('frame'),
                        lya=fresh.get('lya'), odom=fresh.get('odom'), gate=fresh.get('gate'),
                        recording=self.recording, paused=self.paused, exporting=self.exporting,
                        result=self.result, error=self.error,
                        folder=str(self.run.folder if self.run else self.root),
                        counts=dict(self.run.counts) if self.run else {})


def read_stream(monitor, password, domain, hosts, vehicle_user, vehicle_workspace):
    setup = vehicle_workspace.rstrip('/') + '/install/setup.bash'
    quoted_setup = shlex.quote(setup)
    if not setup.startswith('/'):
        quoted_setup = '"$HOME"/' + quoted_setup
    source = base64.b64encode((HERE / 'oa_stream.py').read_bytes()) + b'\n'
    # The script and the JPEGs only pass through the SSH channel on the Jetson.
    command = ('source /opt/ros/foxy/setup.bash && '
               f'source {quoted_setup} && '
               f'export ROS_DOMAIN_ID={domain} ROS_LOCALHOST_ONLY=0 PYTHONDONTWRITEBYTECODE=1 '
               'OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 && '
               "exec python3 -u -B -c 'import base64,sys;exec(base64.b64decode(sys.stdin.buffer.readline()))'")
    while True:
        for host in hosts:
            with paramiko.SSHClient() as client:
                try:
                    client.load_system_host_keys()
                    client.connect(host, username=vehicle_user, password=password,
                                   allow_agent=password is None, look_for_keys=password is None,
                                   timeout=3, banner_timeout=5, auth_timeout=5)
                    stdin, stdout, stderr = client.exec_command(command, timeout=9)
                    stdin.write(source)
                    stdin.flush()
                    monitor.connection = host
                    while True:
                        head = stdout.read(8)
                        if len(head) != 8:
                            detail = stderr.read(1500).decode('utf-8', 'replace')
                            raise EOFError(detail or 'SSH closed')
                        length, size = struct.unpack('!II', head)
                        if not (0 < length < 2_000_000 and 0 <= size < 4_000_000):
                            raise ValueError('Invalid stream packet')
                        event = json.loads(stdout.read(length))
                        image = stdout.read(size)
                        if len(image) != size:
                            raise EOFError('Incomplete JPEG')
                        if event['kind'] == 'heartbeat':
                            stdin.write(b'.')
                            stdin.flush()
                        try:
                            monitor.receive(event, image)
                        except OSError as error:
                            monitor.error = '本地写入失败 ' + str(error)
                            monitor.paused = True
                except (OSError, EOFError, ValueError, paramiko.SSHException) as error:
                    print(time.strftime('%H:%M:%S'), host, type(error).__name__, str(error)[:800], flush=True)
                    monitor.disconnect('正在重连车辆')
        time.sleep(1)


def serve(monitor, port):
    class Handler(BaseHTTPRequestHandler):
        def send_data(self, payload, content_type):
            self.send_response(200)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(payload)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(payload)

        def do_GET(self):
            path = self.path.partition('?')[0]
            if path == '/':
                self.send_data((HERE / 'monitor.html').read_bytes(), 'text/html; charset=utf-8')
            elif path == '/state':
                self.send_data(json.dumps(monitor.state()).encode(), 'application/json')
            elif path == '/frame.jpg' and monitor.jpeg:
                self.send_data(monitor.jpeg, 'image/jpeg')
            else:
                self.send_error(404)

        def do_POST(self):
            if (self.headers.get('Host') != f'127.0.0.1:{port}'
                    or self.headers.get('Origin', f'http://127.0.0.1:{port}') != f'http://127.0.0.1:{port}'
                    or self.headers.get('X-OA') != 'monitor'):
                return self.send_error(403)
            try:
                monitor.action(self.path.lstrip('/'))
                self.send_data(b'{}', 'application/json')
            except (ValueError, OSError) as error:
                self.send_data(json.dumps({'error': str(error)}).encode(), 'application/json')

        def log_message(self, *_):
            pass

    return ThreadingHTTPServer(('127.0.0.1', port), Handler)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', action='append', required=True, help='Vehicle SSH host. Repeat for fallback addresses.')
    parser.add_argument('--vehicle-user', default='control')
    parser.add_argument('--vehicle-workspace', default='optimization_oa_ws',
                        help='Remote workspace path, absolute or relative to the SSH user home.')
    parser.add_argument('--paramiko-path')
    parser.add_argument('--cv-path')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--domain', type=int, default=0)
    parser.add_argument('--out', type=Path, default=HERE.parent / 'runs')
    args = parser.parse_args()
    sys.path[:0] = [p for p in (args.paramiko_path, args.cv_path) if p]
    import paramiko
    from local_run import Run, run_name

    args.out = args.out.resolve()
    args.out.mkdir(parents=True, exist_ok=True)
    monitor = Monitor(args.out)
    server = serve(monitor, args.port)
    password = os.environ.pop('OA_VIEWER_SSH_PASSWORD', None)
    threading.Thread(target=read_stream, daemon=True,
                     args=(monitor, password, args.domain, args.host, args.vehicle_user,
                           args.vehicle_workspace)).start()
    print(f'http://127.0.0.1:{args.port}', flush=True)
    try:
        server.serve_forever()
    finally:
        with monitor.lock:
            monitor.finish()
