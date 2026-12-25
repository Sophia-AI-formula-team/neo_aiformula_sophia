"""Feed the installed vehicle follower from a checked optimization_oa band."""
import json
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Pose2D, Twist
from std_msgs.msg import String
from trajectory_follower.lya_follower_connected_omegat_global import TrajectoryFollower

PLAN_TOPIC = '/front_demo/opti_oa/status'
MONITOR_TOPIC = '/optimization_oa/lya_cmd_vel'
MAX_PLAN_AGE = 0.50
MAX_COMMAND_GAP = 0.40
MAX_ODOM_AGE = 0.25


def reference(data):
    if (data['body_frame'] != 'base_footprint' or data['band_checked'] is not True
            or data['status'] not in ('full_band', 'limited_band')):
        raise ValueError('no checked band')
    path = np.asarray(data['path'], dtype=float)
    if (path.ndim != 2 or path.shape[1] != 3 or len(path) < 3
            or not np.isfinite(path).all() or np.any(np.diff(path[:, 0]) <= 0)
            or path[-1, 0] < 1.5):
        raise ValueError('invalid path')
    # Use the field A/B/C forward distances. Keep all three inside the band.
    start = max(1.5, path[0, 0])
    end = min(3.5, path[-1, 0])
    if end - start < 0.4:
        raise ValueError('insufficient forward span')
    x = np.linspace(start, end, 3)
    y = np.interp(x, path[:, 0], path[:, 1])
    ab, bc = np.arctan2(np.diff(y), np.diff(x))
    return Pose2D(x=float(x[0]), y=float(y[0]), theta=float(ab)), float((bc - ab) / 0.1)


class VelocityOutput:
    """Mirror only commands produced by the follower to the monitoring topic."""

    def __init__(self, command, monitor, logger):
        self.command = command
        self.monitor = monitor
        self.logger = logger
        self.monitor_error_reported = False

    def publish(self, msg):
        self.command.publish(msg)
        try:
            self.monitor.publish(msg)
        except Exception as error:
            if not self.monitor_error_reported:
                self.monitor_error_reported = True
                self.logger.warning(f'LYA monitor publication failed: {error}')


class BandFollower(TrajectoryFollower):
    def __init__(self):
        super().__init__()
        if self.velocity_publisher.topic_name != MONITOR_TOPIC:
            monitor = self.create_publisher(Twist, MONITOR_TOPIC, qos_profile_sensor_data)
            self.velocity_publisher = VelocityOutput(self.velocity_publisher, monitor, self.get_logger())
        # The original LYA creates two independent Pose2D subscriptions. Use
        # one stamped observation to pair pose and omega from the same path.
        for sub in list(self.subscriptions):
            if sub.topic_name in ('/filtered_lane_pose', '/filtered_omega_t'):
                self.destroy_subscription(sub)
        self.odom_stamp = self.plan_stamp = 0
        self.last_command = 0.0
        self.active = False
        self.create_subscription(String, PLAN_TOPIC, self.on_plan, 1)
        self.create_timer(.02, self.watchdog)
        self.get_logger().info(f'optimization_oa LYA target {self.lya.v_t:g} m/s, waiting for checked path')

    def odom_callback(self, msg):
        if msg.child_frame_id != 'base_footprint' or msg.header.frame_id != 'odom':
            self.odom_stamp = 0
            return
        self.odom_stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        super().odom_callback(msg)

    def odom_fresh(self):
        now = self.get_clock().now().nanoseconds
        return 0 <= now - self.odom_stamp < MAX_ODOM_AGE * 1e9

    def stop(self):
        self.active = False
        self.velocity_publisher.publish(Twist())

    def watchdog(self):
        # Capture age qualifies a new observation. The command watchdog measures
        # missing updates from receipt, not from the earlier camera exposure.
        if self.active and (not self.odom_fresh() or
                            time.monotonic() - self.last_command >= MAX_COMMAND_GAP):
            self.stop()

    def on_plan(self, message):
        try:
            data = json.loads(message.data)
            stamp = int(data['stamp_ns'])
            age = self.get_clock().now().nanoseconds - stamp
            if not 0 <= age < MAX_PLAN_AGE * 1e9 or not self.odom_fresh():
                self.stop()
                return
            if stamp <= self.plan_stamp:
                return
            self.plan_stamp = stamp
            target, omega = reference(data)
        except (ValueError, TypeError, KeyError, OverflowError):
            self.stop()
            return
        self.lya.omega_t = omega
        self.active = True
        self.last_command = time.monotonic()
        super().trajectory_callback(target)
        self.watchdog()


def main():
    rclpy.init()
    node = BandFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
            rclpy.shutdown()
        node.destroy_node()


if __name__ == '__main__':
    main()
