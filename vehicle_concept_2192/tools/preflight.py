"""Assemble launch descriptions and check installed artifacts. No ROS nodes or device access."""
import argparse,hashlib,importlib,math,os,runpy,sys,time
from pathlib import Path
from ament_index_python.packages import get_package_prefix,get_package_share_directory
import yaml

root=Path(__file__).resolve().parents[1]
software={'concept_field':'field_drive field_panel field_throttle field_sink','concept_vehicle_state':'concept_vehicle_state',
          'concept_control_gate':'concept_control_gate','concept_yolop':'concept_yolop_node','motor_controller':'motor_controller'}
hardware={'zed_wrapper':'zed_wrapper','vectornav':'vectornav vn_sensor_msgs','joy':'joy_node',
          'ros2_socketcan':'socket_can_receiver_node_exe socket_can_sender_node_exe',
          'robot_state_publisher':'robot_state_publisher','joint_state_publisher':'joint_state_publisher'}
weight=root/'YOLOP_D/b1.pth'

def provenance():
    """Detect missing Python files and an old install over a new source tree."""
    prefix=root/'install'
    for pkg in software:
        if Path(get_package_prefix(pkg)).resolve()!=prefix:
            raise RuntimeError(pkg+' 来自错误的工作区')
        code=Path(importlib.import_module(pkg).__file__).resolve().parent
        if prefix not in code.parents:
            raise RuntimeError(pkg+' Python 导入路径错误 '+str(code))
        pkgdir=root/'src'/pkg
        for p in (pkgdir/pkg).rglob('*.py'):
            q=code/p.relative_to(pkgdir/pkg)
            if p.read_bytes()!=q.read_bytes():
                raise RuntimeError('安装文件与源码不一致，请重建 '+str(q))
        if pkg=='concept_field':
            for f in [x.name for x in (pkgdir/pkg).glob('*.json')]:
                if (pkgdir/pkg/f).read_bytes()!=(code/f).read_bytes():raise ValueError('Wrong model '+f)
        share=Path(get_package_share_directory(pkg))
        for folder in ('config','launch'):
            for p in (pkgdir/folder).glob('*'):
                if p.is_file() and p.suffix in ('.py','.yaml','.json','.xml') and (share/folder/p.name).read_bytes()!=p.read_bytes():
                    raise RuntimeError('安装配置与源码不一致 '+str(p))
    print('OK 5 个包的安装位置、代码和配置')

def layout():
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from concept_field import bringup
    from concept_yolop.geometry import load_projection
    from common_python.launch_util import get_frame_ids_and_topic_names,check_zedx_available_fps
    share=Path(get_package_share_directory('concept_field'))
    desc=runpy.run_path(str(share/'launch/field.launch.py'))['generate_launch_description']()
    c=LaunchContext()
    for entity in desc.entities:
        if isinstance(entity,DeclareLaunchArgument):
            entity.execute(c)
    c.launch_configurations['weights']=str(weight)
    if c.launch_configurations['mode']!='shadow' or c.launch_configurations['authority']!='none':
        raise RuntimeError('unsafe startup default')
    cfg=share/'config'
    n=runpy.run_path(str(cfg/'allnodes.launch.py'))
    from concept_yolop.node import CAMERA
    _,topics=get_frame_ids_and_topic_names()
    if topics['sensing']['zedx']['left_image']['undistorted']!=CAMERA:
        raise RuntimeError('neo 左相机话题与校准不符')
    if topics['sensing']['vectornav']['imu']!='/aiformula_sensing/vectornav/imu':
        raise RuntimeError('neo IMU 话题与车辆状态不符')
    if not check_zedx_available_fps('HD1080','60'):
        raise RuntimeError('相机配置不支持 HD1080/60')
    load_projection(cfg/'honda.json')
    for key in ('config_camera_path','config_common_path'):
        if not Path(c.launch_configurations[key]).is_file():
            raise FileNotFoundError(c.launch_configurations[key])
    # Only construct actions, never execute the launch or invoke wait_for_can_interface.
    if not bringup.build(c):
        raise RuntimeError('invalid default')
    observer=bringup.compose_sensor_actions(c,n,False)
    vehicle=bringup.compose_sensor_actions(c,n,True)
    if len(vehicle)-len(observer)!=3:
        raise RuntimeError('检查 SocketCAN 发送器和生命周期配置')
    c.launch_configurations['mode']='vehicle'
    try:
        bringup.build(c)
    except ValueError as exc:
        if 'explicit vehicle launcher' not in str(exc):
            raise
    else:
        raise RuntimeError('vehicle launch accepted without authority')
    print('OK 相机、IMU、车体描述和两套启动配置已解析，未启动 ROS 节点')

def dependency_names(pkgs):
    bad=[]
    for p,commands in pkgs.items():
        try:
            lib=Path(get_package_prefix(p))/'lib'/p
        except LookupError:
            bad.append(p)
            continue
        bad.extend(p+'/'+cmd for cmd in commands.split() if not os.access(str(lib/cmd),os.X_OK))
    return bad


if __name__=='__main__':
    provenance()
    layout()
    missing=dependency_names(software)
    if '--before-launch' in sys.argv:
        import torch
        if not torch.cuda.is_available():raise RuntimeError('CUDA 不可用')
        missing+=dependency_names(hardware)
    if missing:raise RuntimeError('缺少组件 '+str(missing))
