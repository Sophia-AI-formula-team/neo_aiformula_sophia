import json
import time

import rclpy
from can_msgs.msg import Frame
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from .core import CaptureMeasurements, VehicleState


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def source_ns(stamp):
    return stamp.sec*1_000_000_000 + stamp.nanosec


class StateNode(Node):
    def __init__(self):
        super().__init__('concept_vehicle_state')
        self.state = VehicleState()
        self.capture = CaptureMeasurements()
        self.arrivals=[]
        self.event_pairs = self.declare_parameter('publish_on_measurement', False).value
        self.independent = self.declare_parameter('independent_live', False).value
        # Sensor reporting may run on its own without turning on any
        # wheel-based steering command. Explicit opt-in in this overlay only.
        import os
        if os.environ.get('CONCEPT_FRESH_STATE')=='1':
            self.event_pairs=True
        self.last_report_pair = None
        self.last_report_status = None
        self.publisher = self.create_publisher(String, '/concept/vehicle_state', 1)
        self.create_subscription(Frame, '/aiformula_sensing/vehicle_info', self.wheels, qos_profile_sensor_data)
        self.create_subscription(Imu, '/aiformula_sensing/vectornav/imu', self.gyro, qos_profile_sensor_data)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.05, self.report, clock=self.steady)
        # 同采样时刻的两路 ROS 消息会先后进入回调。在仅有配对错位、上一次
        # 已发布的真实样本仍有效时，给后到的同伴一次 5 ms 的配对机会。
        # 不重发旧样本，不改源时间，不改变下游的独立到期检查。
        self.pair_wait_ns=None
        self.pair_count=0
        self.pair_failed=0
        self.pair_wait=self.create_timer(.005, self.finish_pair, clock=self.steady)
        self.pair_wait.cancel()

    def finish_pair(self):
        self.pair_wait.cancel()
        if self.pair_wait_ns is not None:
            self.report(deadline=True)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def gyro(self, msg):
        now_ns=self.get_clock().now().nanoseconds
        self.arrivals.append(('gyro',source_ns(msg.header.stamp),now_ns))
        if msg.angular_velocity_covariance[0] < 0 or not msg.header.frame_id:
            self.state.gyros.clear()
            self.report(event=True)
            return
        source = seconds(msg.header.stamp)
        now = now_ns*1e-9
        self.state.gyro(msg.angular_velocity.z, source, now, time.monotonic(),
                        source_ns=source_ns(msg.header.stamp), stamp_ns=now_ns)
        self.capture.gyro(source, now, msg.angular_velocity.z)
        self.report(event=True)

    def wheels(self, msg):
        if msg.id != 0x711:
            return
        source = seconds(msg.header.stamp)
        now_ns = self.get_clock().now().nanoseconds
        self.arrivals.append(('wheel',source_ns(msg.header.stamp),now_ns))
        now = now_ns*1e-9
        flags = dict(frame_id=msg.id, dlc=msg.dlc, is_rtr=msg.is_rtr,
                     is_extended=msg.is_extended, is_error=msg.is_error)
        self.state.wheels(msg.data, source, now, time.monotonic(),
                          source_ns=source_ns(msg.header.stamp), stamp_ns=now_ns, **flags)
        self.capture.wheel(source, now, msg.data, flags)
        self.report(event=True)

    def report(self, *, event=False,deadline=False):
        if event and not self.event_pairs:
            return
        now_ns = self.get_clock().now().nanoseconds
        data = self.state.sample(now_ns*1e-9, time.monotonic(), stamp_ns=now_ns, independent=self.independent)
        pair = (data['t'], data['gyro_t']) if data['valid'] else None
        fresh_pair = data['valid'] and pair != self.last_report_pair
        status = (data['valid'], data['reason'])
        waitable=(self.independent and self.event_pairs and status==(False,'wheel_gyro_stamp_skew')
                  and self.last_report_status==(True,'ok') and self.last_report_pair is not None
                  and now_ns+5_000_000 < self.previous_deadline)
        if waitable and not deadline:
            if self.pair_wait_ns is None and event:
                self.pair_wait_ns=time.monotonic_ns()
                self.pair_wait.reset()
                return
            if self.pair_wait_ns is not None and time.monotonic_ns()-self.pair_wait_ns<5_000_000:
                return
        if self.pair_wait_ns is not None:
            self.pair_wait.cancel()
            self.pair_wait_ns=None
            if data['valid']:
                self.pair_count+=1
            else:
                self.pair_failed+=1
        pending_capture = bool(self.capture.wheels or self.capture.gyros)
        # Publish a newly usable causal pair in its sensor callback. The steady
        # timer still reports expiry and drains measurements for dated photos,
        # even when those measurements cannot authorize a new live pair.
        if self.event_pairs and not (fresh_pair or status != self.last_report_status or
                (not event and (not data['valid'] or pending_capture))):
            return
        # Keep every source record for camera alignment. A normal position
        # stream may coalesce healthy updates only; a new fault, recovery or
        # imminent deadline bypasses this. A timer never re-dates a pair.
        short_clock=time.monotonic_ns()
        if event and fresh_pair and status==self.last_report_status:
            # An older pair republished to drain pending capture data cannot
            # postpone a newly usable pair. Never batch sparse measurements,
            # a better gyro for the same wheel, or the last reporting period
            # before the original freshness deadline.
            source_step=data['wheel_source_ns']-self.reported_wheel_ns
            if (0 <= source_step < 16_666_667 and short_clock<self.next_publication
                    and now_ns+60_000_000<self.previous_deadline):
                return
        if fresh_pair:
            self.reported_wheel_ns=data['wheel_source_ns']
            self.next_publication=short_clock+16_666_667
            self.previous_deadline=min(data['wheel_source_ns']+200_000_000,
                                       data['gyro_source_ns']+150_000_000)
        data['fresh_pair'] = fresh_pair
        data['pair_wait_ok']=self.pair_count
        data['pair_wait_failed']=self.pair_failed
        data['capture_measurements'] = self.capture.drain()
        data['arrivals']=self.arrivals[-32:]
        self.arrivals=[]
        self.publisher.publish(String(data=json.dumps(data, allow_nan=False)))
        self.last_report_status = status
        if fresh_pair:
            self.last_report_pair = pair


def main(args=None):
    rclpy.init(args=args)
    node = StateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
