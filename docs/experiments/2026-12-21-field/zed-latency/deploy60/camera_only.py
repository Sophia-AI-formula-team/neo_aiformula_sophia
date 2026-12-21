"""Run only Concept's ZED action from installed launch defaults, in an isolated domain."""
import os,runpy,tempfile
from pathlib import Path
from launch import LaunchDescription,LaunchService
from launch.actions import DeclareLaunchArgument,OpaqueFunction,TimerAction,EmitEvent
from launch.events import Shutdown
from concept_field.bringup import share,zed_actions
assert os.environ['ROS_DOMAIN_ID']=='87' and os.environ['ROS_LOCALHOST_ONLY']=='1'
gen=runpy.run_path(share('concept_field','launch','field.launch.py'))['generate_launch_description']
args=[a for a in gen().entities if isinstance(a,DeclareLaunchArgument)]
native=runpy.run_path(share('concept_field','config','allnodes.launch.py'))
with tempfile.TemporaryDirectory() as tmp:
 def camera(ctx):
  values=ctx.launch_configurations
  assert float(values['grab_frame_rate'])==float(values['pub_frame_rate'])==60.
  return [zed_actions(ctx,native,tmp)]
 service=LaunchService()
 service.include_launch_description(LaunchDescription(args+[OpaqueFunction(function=camera),TimerAction(period=16.,actions=[EmitEvent(event=Shutdown(reason='camera-only test complete'))])]))
 raise SystemExit(service.run())
