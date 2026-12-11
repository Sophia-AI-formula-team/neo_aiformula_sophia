from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        "image_topic": "/CAM_FRONT/image_rect_compressed",
        "info_topic": "/CAM_FRONT/camera_info", "image_kind": "compressed",
        "body_frame": "base_link",
        "use_sim_time": "true", "vehicle_width_m": "1.75", "planning_origin_x_m": "3.0",
        "analysis_width": "800", "scan_near_m": "2.0", "scan_far_m": "16.0",
        "lane_width_m": "3.35", "lookahead_m": "11.5", "clearance_m": "0.1",
        "orange_cone_candidates": "false", "camera_info_is_static": "false",
        "length_weight": "1.0", "curvature_weight": "0.25", "line_clearance_m": "0.25",
        "red_detour_enabled": "false", "red_detour_layout": "center", "red_detour_odom_topic": "/odom",
        "red_detour_trigger_m": "8.5", "red_detour_interior_side": "0",
        "red_detour_interior_offset_m": "1.65", "red_signal_height_m": "2.58",
    }
    declarations = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    common = dict(use_sim_time=ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool))
    semantic = dict(common, **{k: LaunchConfiguration(k) for k in
                               ("image_topic", "info_topic", "image_kind", "body_frame")})
    semantic.update({k: ParameterValue(LaunchConfiguration(k), value_type=t) for k, t in
                     (("analysis_width", int), ("scan_near_m", float), ("scan_far_m", float),
                      ("lane_width_m", float), ("orange_cone_candidates", bool), ("camera_info_is_static", bool),
                      ("red_signal_height_m", float))})
    plan = dict(common, **{k: ParameterValue(LaunchConfiguration(k), value_type=float)
                          for k in ("vehicle_width_m", "planning_origin_x_m", "lookahead_m", "clearance_m",
                                    "length_weight", "curvature_weight", "line_clearance_m",
                                    "red_detour_trigger_m", "red_detour_interior_offset_m")})
    plan.update({k: ParameterValue(LaunchConfiguration(k), value_type=t) for k, t in
                 (("red_detour_enabled", bool), ("red_detour_interior_side", int),
                  ("red_detour_odom_topic", str), ("red_detour_layout", str))})
    nodes = [Node(package="aiformula_frontend_demo", executable=name,
                  parameters=[options], output="screen")
             for name, options in (("semantic", semantic), ("opti_oa", plan))]
    return LaunchDescription(declarations+nodes)
