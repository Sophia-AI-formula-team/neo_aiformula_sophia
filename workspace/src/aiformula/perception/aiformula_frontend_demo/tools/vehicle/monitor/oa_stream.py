"""Sent over SSH stdin. Publish timestamp-matched OA overlays and measurements to stdout."""
import json
import os
import select
import struct
import sys
import time
from collections import OrderedDict

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from aiformula_frontend_demo.common import image_bgr, decode_mask, ns
from optimization_oa.geometry import GroundCamera

cv2.setNumThreads(1)
rclpy.init(args=['--ros-args', '--disable-external-lib-logs'])
node = rclpy.create_node('oa_pc_stream')
pending = {key: OrderedDict() for key in ('camera', 'semantic', 'status', 'band', 'preview')}
plan_topic = '/front_demo/opti_oa/status'
lya_topic = '/optimization_oa/lya_cmd_vel'
gate_topic = '/aiformula_control/motor_controller/gate_status'


def send(kind, stamp, payload, jpeg=b''):
    meta = json.dumps(dict(kind=kind, stamp_ns=stamp, rx_ns=node.get_clock().now().nanoseconds,
                           data=payload), separators=(',', ':')).encode()
    sys.stdout.buffer.write(struct.pack('!II', len(meta), len(jpeg)) + meta + jpeg)
    sys.stdout.buffer.flush()


def put(name, stamp, value):
    entries = pending[name]
    entries[stamp] = value
    if len(entries) > 36:
        entries.popitem(last=False)
    if not all(stamp in values for values in pending.values()):
        return
    frame = {key: values.pop(stamp) for key, values in pending.items()}
    semantic, status = frame["semantic"], frame["status"]
    b, p = frame["band"], frame["preview"]
    band = np.frombuffer(b.data, np.uint8).reshape(b.height, b.step)[:, :b.width] != 0
    preview = np.frombuffer(p.data, np.uint8).reshape(p.height, p.step)[:, :p.width] != 0
    image = cv2.resize(image_bgr(frame["camera"]), (b.width, b.height))
    obstacle = decode_mask(semantic["obstacle_png"]) != 0
    allowed = decode_mask(semantic["drivable_png"]) != 0
    for mask, color, alpha in ((allowed,(200,110,45),.13), (obstacle,(55,85,250),.55),
                               (preview,(45,210,250),.62), (band,(145,220,18),.55)):
        image[mask] = (1-alpha)*image[mask]+alpha*np.array(color)
    conditional = bool(preview.any()) and not status["path"]
    points = np.asarray(status.get("early_preview_path", []) if conditional else status["path"])
    if len(points) > 1:
        uv, depth = GroundCamera(**semantic["calibration"]).ground_to_image(points[:, :2])
        valid = (depth > .05) & np.isfinite(uv).all(axis=1) & (uv[:,0] >= 0) & (uv[:,0] < image.shape[1]) & (uv[:,1] < image.shape[0])
        if valid.sum() > 1:
            cv2.polylines(image, [np.rint(uv[valid]).astype(np.int32)], False, (235,255,240), 2, cv2.LINE_AA)
    ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 86])
    if ok:
        send('frame', stamp, dict(status=status['status'], preview=conditional,
                                  checked=status.get('band_checked', False)), jpeg.tobytes())


def on_status(msg):
    data = json.loads(msg.data)
    stamp = int(data['stamp_ns'])
    send('plan', stamp, dict(status=data['status'], checked=data.get('band_checked', False),
                             path=data['path'], preview=data.get('early_preview_path', [])))
    put('status', stamp, data)


def on_semantic(msg):
    data = json.loads(msg.data)
    put('semantic', int(data['stamp_ns']), data)


def vector(v):
    return [v.x, v.y, v.z]


def twist(msg):
    return dict(linear=vector(msg.linear), angular=vector(msg.angular))


def on_odom(msg):
    p = msg.pose.pose
    send('odom', ns(msg.header.stamp), dict(frame=msg.header.frame_id, child=msg.child_frame_id,
         position=vector(p.position), orientation=vector(p.orientation) + [p.orientation.w],
         pose_cov=list(msg.pose.covariance), twist_cov=list(msg.twist.covariance), **twist(msg.twist.twist)))


def on_gate(msg):
    data = json.loads(msg.data)
    send('gate', data['stamp_ns'], data)


node.create_subscription(Twist, lya_topic, lambda msg: send('lya', None, twist(msg)), qos_profile_sensor_data)
node.create_subscription(Odometry, '/aiformula_sensing/gyro_odometry_publisher/odom',
                         on_odom, qos_profile_sensor_data)
node.create_subscription(String, gate_topic, on_gate, qos_profile_sensor_data)
node.create_subscription(String, plan_topic, on_status, 10)
node.create_subscription(String, '/front_demo/semantic/observation', on_semantic, 10)
node.create_subscription(Image, '/aiformula_sensing/zed_node/left_image/undistorted',
                         lambda msg: put('camera', ns(msg.header.stamp), msg), qos_profile_sensor_data)
for key, topic in [('band', 'band'), ('preview', 'early_preview_band')]:
    node.create_subscription(Image, '/front_demo/opti_oa/' + topic,
                             lambda msg, k=key: put(k, ns(msg.header.stamp), msg), 10)

last_ack = time.monotonic()
next_tick = 0
try:
    while rclpy.ok() and os.getppid() != 1:
        rclpy.spin_once(node, timeout_sec=.1)
        now = time.monotonic()
        if now >= next_tick:
            if select.select([0], [], [], 0)[0]:
                if not os.read(0, 4096):
                    break
                last_ack = now
            if now - last_ack > 12:
                break
            send('heartbeat', None, {t: node.count_publishers(t) for t in (plan_topic, lya_topic)})
            next_tick = now + 1
finally:
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
