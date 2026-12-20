"""Standalone B1.4 sensor node. The image timestamp belongs to the camera."""
import time
import json
from array import array
from threading import Condition, Thread

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String, UInt8MultiArray

from .geometry import HONDA, UNVERIFIED, load_projection, raw_detail
from .frame_codec import LOCAL_FRAME_TOPIC, encode_frame, encode_local_frame
from pathlib import Path
from YOLOP_D.concept25 import FastPredictor as Predictor
import YOLOP_D
def default_path():return Path(YOLOP_D.__file__).with_name('b1.pth')

CAMERA = '/aiformula_sensing/zed_node/left_image/undistorted'
FRAME = '/concept/perception/frame'
OVERLAY = '/concept/perception/overlay'
MAX_ONBOARD_CAPTURE_AGE_NS = 260_000_000
ROAD_BLEND = (.57 * np.arange(256)[:, None, None] + .43 * np.array([218, 132, 42])).astype(np.uint8)


def draw_overlay(image, road, lane, det):
    out = image.copy()
    # Every uint8 channel has only 256 possible blends. Keep the original
    # truncation while avoiding several float64 arrays on each camera frame.
    cv2.copyTo(cv2.LUT(image, ROAD_BLEND), road.view(np.uint8), out)
    out[lane] = (30, 143, 255)
    for box, label, score in zip(det['boxes'], det['labels'], det['scores']):
        if label == 91 and score >= .5:
            x1, y1, x2, y2 = map(int, box)
            cv2.rectangle(out, (x1, y1), (x2, y2), (80, 40, 240), 2)
            cv2.putText(out, 'cone %.2f' % score, (x1, max(14, y1 - 3)),
                        cv2.FONT_HERSHEY_SIMPLEX, .45, (80, 40, 240), 1, cv2.LINE_AA)
    return out


class CameraNode(Node):
    def __init__(self, frame_consumer=None, image_group=None, profile_timing=False):
        super().__init__('concept_yolop')
        self.frame_consumer = frame_consumer
        self.profile_timing = self.declare_parameter('profile_timing', profile_timing).value
        local_transport = self.declare_parameter('local_frame_transport', False).value
        if local_transport and frame_consumer is not None:
            raise ValueError('Local frame DDS transport needs a standalone camera node')
        for name, default in [('weights', str(default_path())), ('device', 'cuda'), ('cuda_fusion', 'auto'),
                              ('camera_info_topic', '/aiformula_sensing/zed_node/left/camera_info'),
                              ('calibration', ''), ('image_topic', CAMERA), ('frame_topic', FRAME), ('overlay_topic', OVERLAY)]:
            self.declare_parameter(name, default)
        self.predictor = Predictor(self.get_parameter('weights').value or default_path(),
                                   self.get_parameter('device').value, self.get_parameter('cuda_fusion').value)
        self.get_logger().info(str(self.get_parameter('weights').value)+' device=%s, native FP32 decoder input channels=%s'
                               % (self.predictor.device, self.predictor.native_fusion_channels))
        if self.predictor.device.type == 'cuda':
            # Initialize CUDA, cuDNN and detection kernels before subscribing to the
            # camera. predict() copies its outputs to CPU, completing the warm-up.
            self.predictor.predict(np.zeros((360, 640, 3), dtype=np.uint8))
        self.bridge = CvBridge()
        self.last_error_at = float('-inf')
        self.stale_input_total = 0
        self.callback_count = 0
        self.geometry_rejected = 0
        self.detected_count = 0
        self.last_health = ''
        self.input_ages=[]
        self.health_at = float('-inf')
        self.health_pub = self.create_publisher(String, '/concept/field/vision_status', 2)
        self.last_stale_input_warning = float('-inf')
        self.frames = self.create_publisher(String, self.get_parameter('frame_topic').value, 1)
        overlay_topic = self.get_parameter('overlay_topic').value
        self.overlay = self.create_publisher(Image, overlay_topic, 1)
        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.local_frames = self.create_publisher(UInt8MultiArray, LOCAL_FRAME_TOPIC, qos) if local_transport else None
        self.compressed_overlay = self.create_publisher(CompressedImage, overlay_topic + '/compressed', qos)
        self.last_bag_error_at = float('-inf')
        self.last_preview_error_at = float('-inf')
        self.preview_ready = Condition()
        self.pending_preview = None
        self.preview_stopping = False
        self.preview_timing_ms = {}
        self.calibration = None
        self.info = None
        path = self.get_parameter('calibration').value
        if path:
            self.calibration = load_projection(path)
            self.info_subscription = self.create_subscription(
                CameraInfo, self.get_parameter('camera_info_topic').value, self.on_info, qos, callback_group=image_group)
        self.images = self.create_subscription(Image, self.get_parameter('image_topic').value, self.on_image, qos, callback_group=image_group)
        self.preview_worker = Thread(target=self.publish_previews, name='concept-camera-preview')
        self.preview_worker.start()

    def on_info(self, msg):
        self.info = msg

    def health(self, reason, age_ns):
        now=time.monotonic()
        if self.last_health==reason and now-self.health_at<.20:
            return
        self.last_health,self.health_at=reason,now
        ages=self.input_ages[-32:]
        self.input_ages=[]
        self.health_pub.publish(String(data=json.dumps(dict(
            callbacks_age_ms=ages,
            reason=reason, ingress_ms=round(age_ns/1.e6,2), callbacks=self.callback_count,
            expired=self.stale_input_total, geometry_mismatch=self.geometry_rejected,
            inferred=self.detected_count, cuda_graph=self.predictor.cuda_graph_active))))

    def on_image(self, msg):
        self.callback_count+=1
        age_ns=0
        try:
            received = self.get_clock().now().nanoseconds
            start = time.monotonic_ns()
            stamp = msg.header.stamp
            age_ns = received - (stamp.sec * 10**9 + stamp.nanosec)
            self.input_ages.append(round(age_ns/1.e6,3))
            # A stale source stamp cannot pass the onboard driver's deadline.
            # Drop it before decoding or running inference.
            if ((self.frame_consumer is not None or self.local_frames is not None)
                    and not 0 <= age_ns <= MAX_ONBOARD_CAPTURE_AGE_NS):
                self.stale_input_total += 1
                self.health('future_camera' if age_ns<0 else 'old_camera',age_ns)
                now = start / 1e9
                if now - self.last_stale_input_warning >= 2.0:
                    self.get_logger().warning('Dropped unusable camera stamp before inference: '
                                              'source age %.1f ms, dropped %d total'
                                              % (age_ns / 1e6, self.stale_input_total))
                    self.last_stale_input_warning = now
                return
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            matched = self.calibration and self.calibration.matches(self.images.topic_name, msg, self.info)
            if self.calibration and self.calibration.profile == HONDA and not matched:
                self.geometry_rejected+=1
                self.health('camera_mismatch' if self.info is not None else 'missing_info',age_ns)
                if time.monotonic() - self.last_error_at >= 5.:
                    self.get_logger().warning('Waiting for matching ZED CameraInfo: topic=%s image=%s info=%s'
                                              % (self.images.topic_name, msg.header.frame_id,
                                                 self.info.header.frame_id if self.info else 'missing'))
                    self.last_error_at = time.monotonic()
                return
            detail = raw_detail(bgr)
            if matched:
                bgr = self.calibration.rectify(bgr)
            prepared = time.monotonic_ns()
            if self.profile_timing:
                inference_timing = {}
                bgr, road, lane, det = self.predictor.predict(bgr, timings=inference_timing)
            else:
                bgr, road, lane, det = self.predictor.predict(bgr)
            inferred = time.monotonic_ns()
            self.detected_count+=1
            if matched:
                road, lane, det = self.calibration.restrict_predictions(road, lane, det)
                if self.calibration.profile == HONDA and self.calibration.visible is not None:
                    # 图像消费者、路面复核与显示不使用延拓区的颜色。
                    bgr[~self.calibration.visible] = 0
            profile = self.calibration.profile if matched else UNVERIFIED
            if self.frame_consumer is not None or self.local_frames is not None:
                self.frame_timing_ms = {
                    'raw_spatial_std': detail,
                    'capture_to_image_callback': age_ns / 1e6,
                    'decode_and_projection': (prepared - start) / 1e6,
                    'inference': (inferred - prepared) / 1e6,
                    'restrict_predictions': (time.monotonic_ns() - inferred) / 1e6,
                    **self.preview_timing_ms,
                }
                if self.profile_timing:
                    self.frame_timing_ms.update(inference_timing)
            if self.frame_consumer is not None:
                self.frame_consumer(stamp, msg.header.frame_id, profile, bgr, road, lane, det)
            if self.local_frames is not None:
                timing = dict(self.frame_timing_ms, local_send_monotonic_ms=time.monotonic_ns() / 1e6)
                packed = encode_local_frame(stamp.sec, stamp.nanosec, msg.header.frame_id,
                                            bgr, road, lane, det, profile, timing)
                self.local_frames.publish(UInt8MultiArray(data=array('B', packed)))
            self.health('ok',age_ns)
            if ((self.frame_consumer is None and self.local_frames is None)
                    or self.frames.get_subscription_count()):
                wire = encode_frame(stamp.sec, stamp.nanosec, msg.header.frame_id, bgr, road, lane, det, profile)
                self.frames.publish(String(data=wire))
            if self.overlay.get_subscription_count() or self.compressed_overlay.get_subscription_count():
                with self.preview_ready:
                    if not self.preview_stopping:
                        self.pending_preview = (msg.header, bgr, road, lane, det, time.monotonic_ns())
                        self.preview_ready.notify()
        except Exception as exc:
            # rclpy Foxy has no portable throttle_duration_sec keyword.
            self.health('vision_error',age_ns)
            if time.monotonic() - self.last_error_at >= 2.0:
                self.get_logger().error('Camera frame dropped: %s' % exc)
                self.last_error_at = time.monotonic()

    def publish_previews(self):
        while True:
            with self.preview_ready:
                self.preview_ready.wait_for(lambda: self.preview_stopping or self.pending_preview is not None)
                if self.preview_stopping:
                    return
                pending, self.pending_preview = self.pending_preview, None
            try:
                header, bgr, road, lane, det, queued = pending
                display = self.overlay.get_subscription_count()
                record = self.compressed_overlay.get_subscription_count()
                if not display and not record:
                    continue
                started = time.monotonic_ns()
                overlay = draw_overlay(bgr, road, lane, det)
                drawn = time.monotonic_ns()
                if display:
                    preview = self.bridge.cv2_to_imgmsg(overlay, encoding='bgr8')
                    preview.header = header
                    self.overlay.publish(preview)
                displayed = time.monotonic_ns()
                if record:
                    self.publish_compressed(overlay, header)
                self.preview_timing_ms = {
                    'previous_preview_queue': (started - queued) / 1e6,
                    'previous_preview_draw': (drawn - started) / 1e6,
                    'previous_preview_raw_publish': (displayed - drawn) / 1e6,
                    'previous_preview_jpeg_publish': (time.monotonic_ns() - displayed) / 1e6,
                }
            except Exception as exc:
                now = time.monotonic()
                if now - self.last_preview_error_at >= 2.0:
                    self.get_logger().warning('Camera preview dropped: %s' % exc)
                    self.last_preview_error_at = now

    def destroy_node(self):
        with self.preview_ready:
            self.preview_stopping = True
            self.pending_preview = None
            self.preview_ready.notify()
        self.preview_worker.join()
        return super().destroy_node()

    def publish_compressed(self, overlay, header):
        try:
            ok, jpeg = cv2.imencode('.jpg', overlay, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if not ok:
                raise ValueError('JPEG encoder returned no image')
            self.compressed_overlay.publish(CompressedImage(
                header=header, format='bgr8; jpeg compressed bgr8', data=jpeg.tobytes()))
        except (cv2.error, ValueError, RuntimeError) as exc:
            if time.monotonic() - self.last_bag_error_at >= 2.0:
                self.get_logger().warning('Bag camera frame dropped: %s' % exc)
                self.last_bag_error_at = time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CameraNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
