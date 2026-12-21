"""Vehicle wiring from the included neo snapshot. Reuse native sensor and CAN actions."""
import math,os
import runpy
import tempfile
import time

import yaml
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import (EmitEvent, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, SetLaunchConfiguration)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue

from .control import speed_limit


def share(package, *parts):
    return str(Path(get_package_share_directory(package), *parts))


def include(package, filename, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share(package, 'launch', filename)),
        launch_arguments=arguments.items())


def hardware_owners(proc=Path('/proc')):
    found=[]
    for p in proc.glob('[0-9]*'):
        try:
            name=Path(os.readlink(p/'exe')).name
            if name not in ('zed_wrapper','vectornav','socket_can_receiver_node_exe','socket_can_sender_node_exe'):continue
            parent=(p/'status').read_text().split('PPid:')[1].split()[0]
            label='OA ' if b'oa.launch.py' in (proc/parent/'cmdline').read_bytes() else ''
            found.append(label+name+' PID '+p.name)
        except (OSError,IndexError):continue
    return found


def conflict(names):
    import subprocess
    msg='车辆设备正在使用，请先退出对应程序。'+', '.join(sorted(names))
    if os.environ.get('DISPLAY'):
        try:subprocess.Popen(['notify-send','-u','critical','Concept 启动冲突',msg],start_new_session=True)
        except OSError:pass
    raise RuntimeError(msg)


def check_ownership(context):
    """Refuse a second motor chain before opening a physical CAN sender."""
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    local=hardware_owners()
    if local:conflict(local)
    ros = Context()
    rclpy.init(args=[], context=ros)
    probe = rclpy.create_node('concept_launch_probe', context=ros)
    executor = SingleThreadedExecutor(context=ros)
    executor.add_node(probe)
    try:
        deadline = time.monotonic() + 1.8
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.1)
            # The public motor/sender may be in an older namespace on installed vehicles.
            owners = {name for name, ns in probe.get_node_names_and_namespaces()
                      if name in ('socket_can_sender', 'socket_can_receiver', 'motor_controller', 'zed_node', 'joy_node')}
            public='/aiformula_control/motor_controller/reference_signal'
            if probe.count_subscribers(public):owners.add(public)
            owners.update(t for t in (
                    '/aiformula_control/motor_controller/reference_signal','/concept/auto_cmd',
                    '/concept/field/operator','/concept/internal/motor_cmd',
                    '/concept/internal/perception/packed','/aiformula_sensing/vehicle_info',
                    '/aiformula_sensing/zed_node/left_image/undistorted','/aiformula_sensing/vectornav/imu',
                    '/aiformula_control/game_pad/cmd_vel','/concept/gate/status') if probe.count_publishers(t))
            if owners:conflict(owners)
    finally:
        executor.shutdown()
        probe.destroy_node()
        rclpy.shutdown(context=ros)
    return []


def zed_actions(context, native, directory):
    # Keep sensor acquisition independent of the image traffic sent to ROS.
    grab_hz = float(LC('grab_frame_rate').perform(context))
    publish_hz = float(LC('pub_frame_rate').perform(context))
    if not all(math.isfinite(rate) and rate > 0 for rate in (grab_hz, publish_hz)):
        raise ValueError('ZED acquisition and publication rates must be positive and finite')
    original = Path(LC('config_common_path').perform(context))
    config = yaml.safe_load(original.read_text(encoding='utf-8'))
    general = config['/**']['ros__parameters']['general']
    general['pub_frame_rate'] = min(grab_hz, publish_hz)
    overlay = Path(directory, 'zed-common.yaml')
    overlay.write_text(yaml.safe_dump(config), encoding='utf-8')
    return GroupAction(actions=[SetLaunchConfiguration('config_common_path', str(overlay)),
                                *native['create_zed_node'](context)])


def sensor_actions(context, send):
    native = runpy.run_path(share('concept_field','config','allnodes.launch.py'))
    native['wait_for_can_interface'](context)
    return compose_sensor_actions(context,native,send)


def compose_sensor_actions(context,native,send):
    """Build the launch description without probing or opening a bus."""
    import xacro

    joy_config = share('concept_field','config','joy.yaml')
    remap = '/aiformula_control/joy_node/joy_l2_throttle'
    # The original launcher generates a URDF inside the installed vehicle share.
    # Render the same chassis into a private temporary file for this launch.
    description = xacro.process_file(share('vehicle', 'xacro', 'ai_car1.xacro')).toxml()
    temporary = tempfile.TemporaryDirectory(prefix='concept-chassis-')
    urdf = Path(temporary.name, 'ai_car1.urdf')
    urdf.write_text(description, encoding='utf-8')
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: temporary.cleanup())])),
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace='/aiformula_sensing',
             parameters=[{'robot_description': ParameterValue(description, value_type=str)}]),
        Node(package='joint_state_publisher', executable='joint_state_publisher', namespace='/aiformula_sensing',
             arguments=[str(urdf)]),
        zed_actions(context, native, temporary.name),
        include('concept_field', 'vectornav.launch.py'),
        include('odometry_publisher','gyro_odometry_publisher.launch.py',imu_topic='/aiformula_sensing/vectornav/imu'),
        Node(package='joy', executable='joy_node', name='joy_node', namespace='/aiformula_control',
             parameters=[joy_config], remappings=[('joy', '/aiformula_control/joy_node/joy')]),
        Node(package='concept_field', executable='field_throttle', name='l2_throttle_joy_remap',
             namespace='/aiformula_control',
             remappings=[('joy_in', '/aiformula_control/joy_node/joy'), ('joy_out', remap)]),
        *native['create_socket_can_receiver'](), *(native['create_socket_can_sender']() if send else ()),
    ]


def build(context):
    arg=lambda k:LC(k).perform(context)
    mode=arg('mode')
    profile=arg('profile')
    if profile!='C':raise ValueError('use Concept C with local direct or LYA')
    live=mode=='vehicle'
    onboard=mode in ('shadow','vehicle')
    if mode not in ('shadow','vehicle','replay'):
        raise ValueError('Choose shadow, replay or vehicle')
    speed=speed_limit(profile,float(arg('speed')))
    panel=arg('panel')=='true'
    if arg('panel') not in ('true','false') or (onboard and not panel):
        raise ValueError('Vehicle tests require a visible panel')
    if arg('use_sim_time')!='false':
        raise ValueError('Field kit uses the real clock')
    if live and (arg('authority')!='cleared' or context.environment.get('FIELD_LIVE_REQUEST')!='operator'):
        raise ValueError('Use the explicit vehicle launcher after clearing the test area')
    if mode=='replay':
        if context.environment.get('ROS_LOCALHOST_ONLY')!='1' or any(
            (nic/'type').is_file() and (nic/'type').read_text().strip()=='280'
            for nic in Path('/sys/class/net').iterdir()):
            raise ValueError('replay requires an isolated host with no CAN interfaces')
    if onboard and (context.environment.get('CONCEPT_BENCH_EPOCH_NS') or
                     'bench_clock' in context.environment.get('LD_PRELOAD','')):
        raise ValueError('Bench clock forbidden on vehicle')
    config=lambda f:share('concept_field','config',f)
    buttons=config('dualshock4.yaml')
    calib=arg('calibration') or config('honda.json')
    if not Path(calib).is_file():
        raise FileNotFoundError(calib)
    actions=[LogInfo(msg='Concept Field 2.19.2 / '+profile+' / '+mode+' / output initially OFF'),
             SetParameter(name='use_sim_time',value=False)]
    if not context.environment.get('FASTRTPS_DEFAULT_PROFILES_FILE'):
        actions.append(SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',config('vehicle-fastdds.xml')))
    if onboard:
        actions.extend([OpaqueFunction(function=check_ownership),
                        OpaqueFunction(function=lambda c:sensor_actions(c,live))])
    if not live:
        actions.append(Node(package='concept_field',executable='field_sink'))
    sender='/aiformula_control/socket_can_sender' if live else '/concept/replay/virtual_receiver'
    public='/aiformula_control/motor_controller/reference_signal'
    motor_remaps=[
        ('sub_speed_command','/concept/internal/motor_cmd'),
        ('pub_can','/concept/internal/motor_can'),
        ('/aiformula_control/joy_node/joy_l2_throttle','/concept/internal/unused_motor_joy'),
        ('/semantic_drive/motor_session','/concept/internal/unused_motor_session'),
        ('/semantic_drive/map_status','/concept/internal/unused_motor_map_status')]
    inline=profile=='C' and os.environ.get('CONCEPT_FRAME_LINK','inline')=='inline'
    params=dict(field_profile=profile,target_speed_mps=speed,inline_vision=inline,run_mode=mode)
    camera=dict(calibration=calib,device=arg('device'),weights=arg('weights'),camera_info_topic=arg('camera_info_topic'))
    if inline:
        params.update(camera)
    actions.extend([
        Node(package='motor_controller',executable='motor_controller',name='motor_controller',namespace='/concept/hardware',
             parameters=[config('wheel.yaml'),share('motor_controller','config','motor_controller.yaml'),buttons,
                         {'command_timeout_sec':.15}],remappings=motor_remaps),
        Node(package='concept_vehicle_state',executable='concept_vehicle_state',output='screen',
             parameters=[dict(publish_on_measurement=True,independent_live=True)]),
        Node(package='concept_control_gate',executable='concept_control_gate',output='screen',
             parameters=[buttons,dict(field_profile=profile,run_mode=mode,can_sender_node=sender,max_auto_speed_mps=speed)],
             remappings=[] if live else [(public,'/concept/replay/reference_signal')]),
        Node(package='concept_field',executable='field_drive',output='screen',
             parameters=[params])
    ])
    if not inline:
        actions.append(include('concept_yolop','concept_yolop.launch.py',**camera,
                               local_frame_transport='true',profile_timing='false'))
    if panel:
        ui=Node(package='concept_field',executable='field_panel',output='screen',
                parameters=[dict(field_profile=profile,run_mode=mode,target_speed_mps=speed)],
                sigterm_timeout='45',sigkill_timeout='75')
        actions.extend([RegisterEventHandler(OnProcessExit(target_action=ui,on_exit=[
            EmitEvent(event=Shutdown(reason='field panel closed'))])),ui])
    return actions
