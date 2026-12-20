#!/usr/bin/env bash
# Run in a separate Foxy terminal after the vehicle team selects the active controller.
set -eo pipefail
[[ $# -ge 2 && "$2" == /* && ! -e "$2" ]] || { echo 'bash record.sh a3|shadow|new /absolute/new-bag [extra topics...]'; exit 2; }
profile=$1
out=$2
shift 2
source /opt/ros/foxy/setup.bash
source /home/workspace/install/local_setup.bash
common=(/aiformula_sensing/zed_node/left_image/undistorted
    /aiformula_sensing/zed_node/left/camera_info /tf_static
    /aiformula_sensing/vectornav/velocity_body /aiformula_sensing/vectornav/imu
    /aiformula_sensing/gyro_odometry_publisher/odom /aiformula_sensing/vehicle_info)
case "$profile" in
    a3|new)
        topics=(/aiformula_perception/road_detector/mask_image /aiformula_perception/yolop_a3/detections
            /aiformula_perception/yolop_a3/traffic_light/state /aiformula_perception/yolop_a3/red_pixels_count
            /cone_mask /aiformula_perception/lane_line_publisher/lane_lines/{left,right,center}
            /semantic_drive/map_assist_045/{lya_cmd_vel,status} /aiformula_control/motor_controller/{gate_status,reference_signal}
            /point_flag /oa_1b/flag_stop /aiformula_control/game_pad/cmd_vel /aiformula_control/joy_node/joy)
        if [[ "$profile" == new ]]; then topics+=(/vectornav/experiment); fi ;;
    shadow) topics=(/a3_shadow/{experiment,lane_mask,detections,traffic_light_state,red_pixels_count,obstacle_mask}) ;;
    *) exit 2 ;;
esac
for topic in "$@"; do [[ "$topic" =~ ^/[A-Za-z0-9_/]+$ ]] || exit 2; done
exec ros2 bag record -o "$out" "${common[@]}" "${topics[@]}" "$@"
