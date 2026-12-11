"""Publish a checked semantic band and its centerline for each camera observation."""
import json
import math
from collections import deque

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .common import NS, as_json, ns, planar_pose
from .oa_stage import OaStage


class OptiOaNode(Node):
    def __init__(self):
        super().__init__("opti_oa")
        red_detour = self.declare_parameter("red_detour_enabled", False).value
        odom_topic = self.declare_parameter("red_detour_odom_topic", "/odom").value
        self.poses = deque(maxlen=64)
        if red_detour:
            self.create_subscription(Odometry, odom_topic, self.on_odom, qos_profile_sensor_data)
        self.worker = OaStage(
            self.declare_parameter("vehicle_width_m", 1.75).value,
            self.declare_parameter("clearance_m", .10).value,
            self.declare_parameter("lookahead_m", 11.5).value,
            self.declare_parameter("max_lane_gap_m", 4.).value,
            self.declare_parameter("planning_origin_x_m", 3.).value,
            length_weight=self.declare_parameter("length_weight", 1.).value,
            curvature_weight=self.declare_parameter("curvature_weight", .25).value,
            line_clearance_m=self.declare_parameter("line_clearance_m", .25).value,
            curvature_rate_weight=self.declare_parameter("curvature_rate_weight", .15).value,
            detour_side_weight=self.declare_parameter("detour_side_weight", 5.).value,
            line_trend_weight=self.declare_parameter("line_trend_weight", 2.2).value,
            line_curvature_weight=self.declare_parameter("line_curvature_weight", 4.).value,
            straight_lookahead_m=self.declare_parameter("straight_lookahead_m", 6.9).value,
            band_bottom_width_ratio=self.declare_parameter("band_bottom_width_ratio", 0.).value,
            red_detour_enabled=red_detour,
            red_detour_trigger_m=self.declare_parameter("red_detour_trigger_m", 8.5).value,
            red_detour_interior_side=self.declare_parameter("red_detour_interior_side", 0).value,
            red_detour_layout=self.declare_parameter("red_detour_layout", "center").value,
            red_detour_interior_offset_m=self.declare_parameter("red_detour_interior_offset_m", 1.65).value,
            red_center_hybrid=self.declare_parameter("red_center_hybrid", True).value,
            red_center_first_lap_wait=self.declare_parameter("red_center_first_lap_wait", False).value,
        )
        self.last_stamp = None
        self.route = self.create_publisher(Path, "/front_demo/opti_oa/path", 5)
        self.status = self.create_publisher(String, "/front_demo/opti_oa/status", 5)
        self.band = self.create_publisher(Image, "/front_demo/opti_oa/band", 5)
        self.create_subscription(String, "/front_demo/semantic/observation", self.on_data, 5)

    def on_odom(self, msg):
        stamp = ns(msg.header.stamp)
        if self.poses and (stamp < self.poses[-1][0] or msg.header.frame_id != self.poses[-1][2]):
            self.poses.clear()
        self.poses.append((stamp, msg.child_frame_id, msg.header.frame_id, planar_pose(msg.pose.pose)))

    def on_data(self, msg):
        try:
            semantic = json.loads(msg.data)
            timestamp = int(semantic["stamp_ns"])
            if self.last_stamp is not None and 0 <= self.last_stamp-timestamp <= NS:
                return
            self.last_stamp = timestamp
            pose = next((pose for stamp, body, _, pose in reversed(self.poses)
                         if body == semantic["body_frame"] and 0 <= timestamp-stamp <= 220_000_000), None)
            status, result = self.worker.step(semantic, pose)
            message = Path()
            message.header.frame_id = status["body_frame"]
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(timestamp, NS)
            for x, y, yaw in status["path"]:
                pose = PoseStamped()
                pose.header = message.header
                pose.pose.position.x, pose.pose.position.y = x, y
                pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
                message.poses.append(pose)
            self.route.publish(message)
            self.status.publish(String(data=as_json(status)))
            image = Image()
            image.header.stamp = message.header.stamp
            image.header.frame_id = semantic["image_frame"]
            image.height = semantic["calibration"]["height"]
            image.width = semantic["calibration"]["width"]
            image.encoding = "mono8"
            image.step = image.width
            image.data = (result.band.tobytes() if result is not None
                          else bytes(image.height*image.width))
            self.band.publish(image)
        except (ValueError, KeyError, TypeError, RuntimeError) as error:
            self.get_logger().warning(f"opti_oa frame rejected: {error}")


def main(args=None):
    rclpy.init(args=args)
    node = OptiOaNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
