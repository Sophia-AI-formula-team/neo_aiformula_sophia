"""Connect the OA path to LYA using the existing allnodes motor controller."""

from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration


MOTOR_COMMAND = "/aiformula_control/game_pad/cmd_vel"
TEST_COMMAND = "/optimization_oa/lya_cmd_vel"


def start_follower(context):
    drive = LaunchConfiguration("drive").perform(context) == "true"
    target = MOTOR_COMMAND if drive else TEST_COMMAND
    follower = Path(__file__).resolve().with_name("oa_lya.py")
    return [ExecuteProcess(
        cmd=[sys.executable, "-B", str(follower), "--ros-args", "--disable-external-lib-logs",
             "-r", f"{MOTOR_COMMAND}:={target}",
             "-r", "/tf:=/optimization_oa/lya_tf",
             "-r", "/tf_static:=/optimization_oa/lya_tf_static"],
        output="screen",
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drive", default_value="false", choices=["false", "true"],
                              description="Use the existing allnodes motor command topic when true"),
        SetEnvironmentVariable("OPENBLAS_NUM_THREADS", "1"),
        SetEnvironmentVariable("OMP_NUM_THREADS", "1"),
        OpaqueFunction(function=start_follower),
    ])
