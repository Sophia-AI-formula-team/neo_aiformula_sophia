"""Shared ROS launch wiring for bag replay and the Neo vehicle."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def frontend_launch(overrides=None):
    common = {"use_sim_time": ("true", bool)}
    semantic = {
        "image_topic": ("/CAM_FRONT/image_rect_compressed", str),
        "info_topic": ("/CAM_FRONT/camera_info", str),
        "image_kind": ("compressed", str),
        "body_frame": ("base_link", str),
        "analysis_width": ("800", int), "roi_top_ratio": ("0.5", float),
        "scan_near_m": ("2.0", float), "scan_far_m": ("16.0", float),
        "lane_width_m": ("3.35", float), "orange_cone_candidates": ("false", bool),
        "camera_info_is_static": ("false", bool), "red_signal_height_m": ("2.58", float),
    }
    planner = {
        "vehicle_width_m": ("1.75", float), "planning_origin_x_m": ("3.0", float),
        "lookahead_m": ("11.5", float), "clearance_m": ("0.10", float),
        "max_lane_gap_m": ("4.0", float), "straight_lookahead_m": ("6.9", float),
        "band_bottom_width_ratio": ("0.0", float),
        "length_weight": ("1.0", float), "curvature_weight": ("0.25", float),
        "curvature_rate_weight": ("0.15", float), "line_clearance_m": ("0.25", float),
        "path_switch_cost": ("0.0", float), "path_refresh_s": ("0.60", float),
        "line_direction_weight": ("0.0", float), "solid_crossing_weight": ("0.0", float),
        "lane_keep_s": ("0.0", float), "max_strip_checks": ("0", int),
        "line_trend_weight": ("2.2", float), "detour_side_weight": ("5.0", float),
        "line_curvature_weight": ("4.0", float),
        "red_detour_enabled": ("false", bool), "red_detour_layout": ("center", str),
        "red_detour_odom_topic": ("/odom", str), "red_detour_trigger_m": ("8.5", float),
        "red_detour_interior_side": ("0", int), "red_detour_interior_offset_m": ("1.65", float),
        "red_center_hybrid": ("true", bool), "red_center_first_lap_wait": ("false", bool),
        "red_use_lya_sweep": ("false", bool), "red_enforce_motion_reachability": ("true", bool),
        "red_trace_candidates": ("false", bool), "red_keep_corridor": ("false", bool),
        "red_track_exit": ("false", bool), "red_track_exit_connectivity": ("false", bool),
        "early_detour_enabled": ("false", bool), "early_history_s": ("2.0", float),
        "early_max_checks": ("96", int),
    }
    defaults = {**common, **semantic, **planner, "enable_geometry": ("false", bool)}
    overrides = overrides or {}
    unknown = set(overrides) - defaults.keys()
    if unknown:
        raise ValueError("Unknown frontend launch arguments: " + ", ".join(sorted(unknown)))
    declarations = [
        DeclareLaunchArgument(name, default_value=overrides.get(name, default))
        for name, (default, _) in defaults.items()
    ]

    def parameters(spec):
        return {
            name: ParameterValue(LaunchConfiguration(name), value_type=kind)
            for name, (_, kind) in {**common, **spec}.items()
        }

    geometry = parameters({"body_frame": semantic["body_frame"]})
    geometry["odom_topic"] = ParameterValue(LaunchConfiguration("red_detour_odom_topic"), value_type=str)
    return LaunchDescription(declarations + [
        Node(package="aiformula_frontend_demo", executable="semantic",
             parameters=[parameters(semantic)], output="screen"),
        Node(package="aiformula_frontend_demo", executable="opti_oa",
             parameters=[parameters(planner)], output="screen"),
        Node(package="aiformula_frontend_demo", executable="geometric_hash",
             parameters=[geometry], output="screen",
             condition=IfCondition(LaunchConfiguration("enable_geometry"))),
    ])
