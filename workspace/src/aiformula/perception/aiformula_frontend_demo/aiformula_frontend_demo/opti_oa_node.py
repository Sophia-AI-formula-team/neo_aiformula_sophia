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

from .common import NS, as_json, interp_pose, ns, planar_pose
from .oa_stage import OaStage


class OptiOaNode(Node):
    def __init__(self):
        super().__init__("opti_oa")
        red_detour = self.declare_parameter("red_detour_enabled", False).value
        odom_topic = self.declare_parameter("red_detour_odom_topic", "/odom").value
        self.poses = deque(maxlen=256)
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
            switch_cost=self.declare_parameter("path_switch_cost", 0.).value,
            refresh_interval_s=self.declare_parameter("path_refresh_s", .60).value,
            direction_weight=self.declare_parameter("line_direction_weight", 0.).value,
            solid_crossing_weight=self.declare_parameter("solid_crossing_weight", 0.).value,
            lane_keep_s=self.declare_parameter("lane_keep_s", 0.).value,
            max_strip_checks=self.declare_parameter("max_strip_checks", 0).value,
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
            red_use_lya_sweep=self.declare_parameter("red_use_lya_sweep", False).value,
            red_enforce_motion_reachability=self.declare_parameter("red_enforce_motion_reachability", True).value,
            red_trace_candidates=self.declare_parameter("red_trace_candidates", False).value,
            red_keep_corridor=self.declare_parameter("red_keep_corridor", False).value,
            red_track_exit=self.declare_parameter("red_track_exit", False).value,
            red_track_exit_connectivity=self.declare_parameter("red_track_exit_connectivity", False).value,
            early_detour_enabled=self.declare_parameter("early_detour_enabled", False).value,
            early_history_s=self.declare_parameter("early_history_s", 2.).value,
            early_max_checks=self.declare_parameter("early_max_checks", 96).value,
        )
        self.last_stamp = None
        self.route = self.create_publisher(Path, "/front_demo/opti_oa/path", 5)
        self.status = self.create_publisher(String, "/front_demo/opti_oa/status", 5)
        self.band = self.create_publisher(Image, "/front_demo/opti_oa/band", 5)
        self.early_preview = self.create_publisher(Image, "/front_demo/opti_oa/early_preview_band", 5)
        input_depth = self.declare_parameter("input_queue_depth", 5).value
        self.create_subscription(String, "/front_demo/semantic/observation", self.on_data, input_depth)

    def on_odom(self, msg):
        stamp = ns(msg.header.stamp)
        if self.poses and (stamp < self.poses[-1][0] or msg.header.frame_id != self.poses[-1][2]
                           or msg.child_frame_id != self.poses[-1][1]):
            self.poses.clear()
            if self.worker.early is not None:
                self.worker.early.reset()
        self.poses.append((stamp, msg.child_frame_id, msg.header.frame_id, planar_pose(msg.pose.pose)))

    def _history_pose(self, timestamp, body_frame):
        before = next((p for p in reversed(self.poses) if p[1] == body_frame and p[0] <= timestamp), None)
        after = next((p for p in self.poses if p[1] == body_frame and p[0] >= timestamp), None)
        if before is None or after is None or before[2] != after[2]:
            return None, None
        pose = interp_pose(timestamp, (before[0], before[3]), (after[0], after[3]), 220_000_000)
        return pose, (before[2], body_frame)

    def on_data(self, msg):
        try:
            semantic = json.loads(msg.data)
            timestamp = int(semantic["stamp_ns"])
            if self.last_stamp is not None and 0 <= self.last_stamp-timestamp <= NS:
                return
            self.last_stamp = timestamp
            pose = next((pose for stamp, body, _, pose in reversed(self.poses)
                         if body == semantic["body_frame"] and 0 <= timestamp-stamp <= 220_000_000), None)
            history_pose, history_frame = self._history_pose(timestamp, semantic["body_frame"])
            status, result = self.worker.step(semantic, pose, history_pose=history_pose,
                                              history_frame=history_frame)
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
            preview = self.worker.early.preview if self.worker.early is not None else None
            image.data = preview[1].tobytes() if preview is not None else bytes(image.height*image.width)
            self.early_preview.publish(image)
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
