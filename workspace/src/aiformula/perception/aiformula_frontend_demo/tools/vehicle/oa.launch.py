"""Run OA against the camera and odometry already provided by allnodes."""

import os
from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources.python_launch_file_utilities import get_launch_description_from_python_launch_file
from launch_ros.actions import SetParameter


def frontend_share():
    package = "aiformula_frontend_demo"
    try:
        return Path(get_package_share_directory(package))
    except PackageNotFoundError:
        # A direct "ros2 launch ./oa.launch.py" may only have the car underlay.
        setup = Path(__file__).resolve().parent / "install" / "local_setup.bash"
        if not setup.is_file():
            raise RuntimeError(f"Build the OA workspace first: {setup} is missing") from None
        loaded = subprocess.run(
            ["/bin/bash", "-c", 'source "$1" >&2 && exec /usr/bin/env -0', "oa", str(setup)],
            check=True,
            stdout=subprocess.PIPE,
        )
        environment = dict(
            os.fsdecode(item).split("=", 1) for item in loaded.stdout.split(b"\0") if item
        )
        for name in ("AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH", "PYTHONPATH", "LD_LIBRARY_PATH", "PATH"):
            if name in environment:
                os.environ[name] = environment[name]
        sys.path[:0] = [
            path for path in environment.get("PYTHONPATH", "").split(os.pathsep)
            if path and path not in sys.path
        ]
        return Path(get_package_share_directory(package))


def generate_launch_description():
    launch_path = frontend_share() / "launch" / "vehicle.launch.py"
    frontend = get_launch_description_from_python_launch_file(str(launch_path))
    udp_bridge = Path(__file__).resolve().with_name("oa_udp_joy.py")
    return LaunchDescription([
        DeclareLaunchArgument("udp_joy", default_value="true", choices=["true", "false"],
                              description="Connect the UDP DS4 to the running allnodes session"),
        SetEnvironmentVariable("OPENBLAS_NUM_THREADS", "1"),
        SetEnvironmentVariable("OMP_NUM_THREADS", "1"),
        SetParameter(name="max_input_age_s", value=0.18),
        SetParameter(name="input_queue_depth", value=1),
        *frontend.entities,
        ExecuteProcess(cmd=[sys.executable, "-B", "-u", str(udp_bridge)], output="screen",
                       condition=IfCondition(LaunchConfiguration("udp_joy"))),
    ])
