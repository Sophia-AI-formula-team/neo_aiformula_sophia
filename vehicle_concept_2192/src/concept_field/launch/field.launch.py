from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction

from concept_field.bringup import build,share


def generate_launch_description():
    args={'mode':'shadow','profile':'C','speed':'1.0','authority':'none','panel':'true',
          'weights':'','calibration':'','device':'cuda','use_sim_time':'false',
          'camera_info_topic':'/aiformula_sensing/zed_node/left/camera_info',
          'can_interface':'can0','can_ready_timeout_sec':'10','enable_can_fd':'false',
          'receiver_interval_sec':'0.1','sender_timeout_sec':'0.01',
          'grab_resolution':'HD1080','grab_frame_rate':'60','pub_frame_rate':'60.0','pub_downscale_factor':'3.0',
          'config_common_path':share('vehicle','config','zedx','common.yaml'),
          'config_camera_path':share('vehicle','config','zedx','zedx.yaml')}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in args.items()]
                             +[OpaqueFunction(function=build)])
