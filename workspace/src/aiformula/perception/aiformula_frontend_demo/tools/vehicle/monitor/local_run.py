"""PC-only experiment writer and timestamp-based export."""
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import threading

import cv2
import numpy as np


def run_name():
    return datetime.now().strftime('%Y%m%d_%H%M%S_%f')


def write_csv(path, header, rows):
    with path.open('w', newline='', encoding='utf-8-sig') as output:
        writer = csv.writer(output)
        writer.writerow(header)
        writer.writerows(rows)


def velocity(data):
    return [*data['linear'], *data['angular']]


def odom_row(stamp, rx, data):
    x, y, z, w = data['orientation']
    yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    return [stamp, rx, *data['position'], x, y, z, w, yaw, *velocity(data)]


def nearest(rows, stamp, tolerance_ns):
    if not rows:
        return None
    from bisect import bisect_left
    i = bisect_left(rows, stamp, key=lambda row: row[0])
    item = min(rows[max(0, i-1):i+1], key=lambda row: abs(row[0] - stamp))
    return item if abs(item[0] - stamp) <= tolerance_ns else None


def export_movie(folder, frames):
    # Sample by camera clock, not by Wi-Fi arrival rate. Retain the original JPEGs.
    images = sorted(frames)
    if not images:
        return
    fps = 15
    start, end = images[0][0], images[-1][0]
    index = 0
    frame = None
    writer = None
    try:
        for tick in range(math.ceil((end-start)*fps/1e9) + 1):
            stamp = start + round(tick * 1e9 / fps)
            while index < len(images) and images[index][0] <= stamp:
                path = folder / images[index][1]
                frame = cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)
                if frame is None:
                    raise ValueError('Invalid image ' + str(path))
                index += 1
            if writer is None:
                size = (frame.shape[1], frame.shape[0])
                writer = cv2.VideoWriter(str(folder / 'oa.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), fps, size)
                if not writer.isOpened():
                    raise RuntimeError('Cannot open MP4 encoder')
            if stamp - images[index-1][0] > 1_000_000_000:
                frame = np.zeros_like(frame)
                cv2.putText(frame, 'NO OA FRAME', (30, 60), cv2.FONT_HERSHEY_SIMPLEX, .8,
                            (215, 215, 215), 2, cv2.LINE_AA)
            writer.write(cv2.resize(frame, size) if frame.shape[1::-1] != size else frame)
    finally:
        if writer is not None:
            writer.release()


def process(folder):
    lya, odom, gate, frames, plans, gaps = [], [], [], [], [], []
    with (folder / 'events.jsonl').open(encoding='utf-8') as stream:
        for line in stream:
            event = json.loads(line)
            kind, rx = event['kind'], event['rx_ns']
            data, stamp = event['data'], event['stamp_ns']
            if kind == 'lya':
                lya.append([rx, *velocity(data)])
            elif kind == 'odom':
                odom.append(odom_row(stamp, rx, data))
            elif kind == 'gate':
                gate.append([stamp, rx, data['reason'], data['manual_held'], *data['command']])
            elif kind == 'plan':
                plans.append([stamp, rx, data['status'], data['checked'], len(data['path'])])
            elif kind == 'frame':
                frames.append([stamp, event.get('image', ''), rx, data['status'], data['preview']])
            elif kind == 'disconnect':
                gaps.append(event['pc_ns'])
    for series in (lya, odom, gate, plans, frames):
        series.sort(key=lambda row: row[0])
    speeds = ['vx_m_s','vy_m_s','vz_m_s','wx_rad_s','wy_rad_s','wz_rad_s']
    write_csv(folder / 'lya.csv', ['jetson_receive_ns', *speeds], lya)
    write_csv(folder / 'odom.csv', ['stamp_ns','jetson_receive_ns','x_m','y_m','z_m',
              'qx','qy','qz','qw','yaw_rad', *speeds], odom)
    write_csv(folder / 'gate.csv', ['stamp_ns','jetson_receive_ns','reason','manual_held',
              'linear_m_s','yaw_rad_s'], gate)
    write_csv(folder / 'frames.csv', ['camera_ns','image','overlay_receive_ns','status','preview'], frames)
    write_csv(folder / 'plans.csv', ['camera_ns','plan_receive_ns','status','checked','points'], plans)
    aligned = []
    for command in lya:
        t = command[0]
        pose = nearest(odom, t, 150_000_000)
        motor = nearest(gate, t, 150_000_000)
        aligned.append([t, command[1], command[6],
                        *([pose[0], pose[2], pose[3], pose[9], pose[10], pose[15]] if pose else [''] * 6),
                        *([motor[0], motor[2], motor[3], motor[4], motor[5]] if motor else [''] * 5)])
    write_csv(folder / 'aligned.csv', ['lya_receive_ns','lya_v_m_s','lya_w_rad_s',
              'odom_ns','x_m','y_m','yaw_rad','odom_v_m_s','odom_w_rad_s',
              'gate_ns','gate_reason','manual_held','gate_v_m_s','gate_w_rad_s'], aligned)
    clips = {}
    for stamp, image, *_ in frames:
        if image:
            clips.setdefault(Path(image).parent, []).append((stamp, Path(image).name))
    for subfolder, images in clips.items():
        export_movie(folder / subfolder, images)
    summary = dict(lya=len(lya), odom=len(odom), gate=len(gate), plans=len(plans),
                   overlays=len(frames), saved_frames=sum(map(len, clips.values())),
                   clips=len(clips), manual_samples=sum(bool(row[3]) for row in gate),
                   disconnects_pc_ns=gaps, align_max_ms=150,
                   median_plan_ms=round(float(np.median([(p[1]-p[0])/1e6 for p in plans])), 1) if plans else None)
    (folder / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    return summary


class Run:
    def __init__(self, root):
        self.folder = root / run_name()
        self.folder.mkdir(parents=True)
        self.stream = (self.folder / 'events.jsonl').open('x', encoding='utf-8', buffering=1)
        self.clip = None
        self.counts = {}

    def append(self, event, image=b'', recording=False):
        kind = event['kind']
        self.counts[kind] = self.counts.get(kind, 0) + 1
        if image and recording:
            if not self.clip:
                self.clip = 'video_' + run_name()
                (self.folder / self.clip).mkdir()
            name = str(event['stamp_ns']) + '_' + str(self.counts[kind]) + '.jpg'
            event['image'] = self.clip + '/' + name
            (self.folder / event['image']).write_bytes(image)
            self.counts['saved'] = self.counts.get('saved', 0) + 1
        self.stream.write(json.dumps(event, separators=(',', ':')) + '\n')

    def finish(self, callback):
        self.stream.close()

        def work():
            try:
                callback(self.folder, process(self.folder), None)
            except Exception as exc:
                callback(self.folder, None, str(exc))

        threading.Thread(target=work, name='oa-export').start()
