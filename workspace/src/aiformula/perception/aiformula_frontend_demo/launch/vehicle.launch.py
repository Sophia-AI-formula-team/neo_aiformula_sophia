"""Run the frontend against the existing Neo camera and odometry streams."""
from aiformula_frontend_demo.launch_config import frontend_launch


def generate_launch_description():
    return frontend_launch({
        "image_topic": "/aiformula_sensing/zed_node/left_image/undistorted",
        "info_topic": "/aiformula_sensing/zed_node/left/camera_info",
        "image_kind": "raw",
        "body_frame": "base_footprint",
        "use_sim_time": "false",
        "analysis_width": "640",
        "scan_near_m": "1.0",
        "scan_far_m": "9.0",
        "vehicle_width_m": "0.70",
        "planning_origin_x_m": "0.0",
        "lookahead_m": "4.5",
        "straight_lookahead_m": "3.5",
        "orange_cone_candidates": "true",
        "red_detour_odom_topic": "/aiformula_sensing/gyro_odometry_publisher/odom",
        "path_switch_cost": "0.28",
        "path_refresh_s": "0.60",
        "line_direction_weight": "0.75",
        "solid_crossing_weight": "1.25",
        "lane_keep_s": "0.85",
        "max_strip_checks": "500",
        "red_keep_corridor": "true",
        "red_track_exit": "true",
        "red_track_exit_connectivity": "true",
        "early_detour_enabled": "true",
    })
