"""ROS graph requirements shared by the observer and its launch file."""

LANE_PREFIXES = ("/processed_point_", "/original_processed_point_")
POSE_TYPE = "geometry_msgs/msg/Pose2D"
MOTOR_COMMAND = "/semantic_drive/map_assist_045/diagnostic_cmd_vel"


def lane_point_prefix(publishers):
    """Return the sole prefix with three Pose2D topics from one publisher node."""
    matches = []
    for prefix in LANE_PREFIXES:
        sources = [publishers(prefix + label) for label in "abc"]
        if all(len(point) == 1 and point[0].topic_type == POSE_TYPE for point in sources):
            owners = {(point[0].node_namespace, point[0].node_name) for point in sources}
            if len(owners) == 1:
                matches.append(prefix)
    return matches[0] if len(matches) == 1 else None
