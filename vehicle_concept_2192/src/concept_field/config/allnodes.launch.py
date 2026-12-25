import os
import os.path as osp
import time
from pathlib import Path
from typing import Tuple

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

from common_python.launch_util import check_zedx_available_fps, get_frame_ids_and_topic_names
from vehicle.vehicle_util import get_zed_intrinsic_param_path


def wait_for_can_interface(context: LaunchContext) -> Tuple:
    interface = LaunchConfiguration("can_interface").perform(context)
    timeout_sec = float(LaunchConfiguration("can_ready_timeout_sec").perform(context))
    operstate_path = Path("/sys/class/net") / interface / "operstate"
    carrier_path = Path("/sys/class/net") / interface / "carrier"
    logger = get_logger("allnodes.can_ready")
    deadline = time.monotonic() + timeout_sec

    logger.info(f"Waiting up to {timeout_sec:.1f}s for CAN interface '{interface}'")
    while time.monotonic() < deadline:
        try:
            operstate = operstate_path.read_text(encoding="ascii").strip()
            carrier = carrier_path.read_text(encoding="ascii").strip()
        except OSError:
            operstate = "missing"
            carrier = "0"

        if operstate == "up" and carrier == "1":
            logger.info(f"CAN interface '{interface}' is ready")
            return ()
        time.sleep(0.5)

    raise RuntimeError(
        f"CAN interface '{interface}' did not become ready within {timeout_sec:.1f}s "
        f"(operstate={operstate}, carrier={carrier})"
    )


def create_zed_node(context: LaunchContext) -> Tuple[Node]:
    _, topic_names = get_frame_ids_and_topic_names()
    grab_resolution = LaunchConfiguration("grab_resolution").perform(context)
    grab_frame_rate = LaunchConfiguration("grab_frame_rate").perform(context)
    pub_downscale_factor = LaunchConfiguration("pub_downscale_factor").perform(context)
    # Only this Concept camera process loads the measured 60 Hz component.
    camera_env = {}
    if int(grab_frame_rate) == 60 and float(LaunchConfiguration("pub_frame_rate").perform(context)) == 60:
        folder = Path(get_package_share_directory("concept_field")) / "config"
        if not (folder / "libzed_camera_component.so").is_file():
            raise FileNotFoundError("Missing Concept 60 Hz ZED component")
        camera_env["LD_LIBRARY_PATH"] = os.pathsep.join(filter(None, (str(folder), context.environment.get("LD_LIBRARY_PATH"))))
    is_valid_fps = check_zedx_available_fps(grab_resolution, grab_frame_rate)

    return (
        Node(
            package="zed_wrapper",
            executable="zed_wrapper",
            additional_env=camera_env,
            name="zed_node",
            namespace="/aiformula_sensing",
            output="screen",
            condition=IfCondition("true" if is_valid_fps else "false"),
            parameters=[
                LaunchConfiguration("config_common_path"),
                LaunchConfiguration("config_camera_path"),
                {
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "general.grab_resolution": LaunchConfiguration("grab_resolution"),
                    "general.grab_frame_rate": int(grab_frame_rate),
                    "general.pub_downscale_factor": float(pub_downscale_factor),
                },
            ],
            remappings=[
                ("~/left/image_rect_color", topic_names["sensing"]["zedx"]["left_image"]["undistorted"]),
                ("~/right/image_rect_color", topic_names["sensing"]["zedx"]["right_image"]["undistorted"]),
                ("~/imu/data", topic_names["sensing"]["zedx"]["imu"]),
            ],
        ),
    )


def create_socket_can_receiver():
    node = LifecycleNode(
        package="ros2_socketcan",
        executable="socket_can_receiver_node_exe",
        name="socket_can_receiver",
        namespace="/aiformula_sensing",
        output="screen",
        parameters=[
            {
                "interface": LaunchConfiguration("can_interface"),
                "enable_can_fd": LaunchConfiguration("enable_can_fd"),
                "interval_sec": LaunchConfiguration("receiver_interval_sec"),
                "filters": "0:0",
                "use_bus_time": False,
            }
        ],
        remappings=[("from_can_bus", "/aiformula_sensing/vehicle_info")],
    )
    configure = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=node,
            on_start=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(node),
                        transition_id=Transition.TRANSITION_CONFIGURE,
                    ),
                ),
            ],
        )
    )
    activate = RegisterEventHandler(
        event_handler=OnStateTransition(
            target_lifecycle_node=node,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    ),
                ),
            ],
        )
    )
    return node, configure, activate


def create_socket_can_sender():
    node = LifecycleNode(
        package="ros2_socketcan",
        executable="socket_can_sender_node_exe",
        name="socket_can_sender",
        namespace="/aiformula_control",
        output="screen",
        parameters=[
            {
                "interface": LaunchConfiguration("can_interface"),
                "enable_can_fd": LaunchConfiguration("enable_can_fd"),
                "timeout_sec": LaunchConfiguration("sender_timeout_sec"),
            }
        ],
        remappings=[("to_can_bus", "/aiformula_control/motor_controller/reference_signal")],
    )
    configure = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=node,
            on_start=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(node),
                        transition_id=Transition.TRANSITION_CONFIGURE,
                    ),
                ),
            ],
        )
    )
    activate = RegisterEventHandler(
        event_handler=OnStateTransition(
            target_lifecycle_node=node,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    ),
                ),
            ],
        )
    )
    return node, configure, activate
