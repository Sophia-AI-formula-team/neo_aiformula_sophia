"""Verify the actual selected overlay. Does not construct a ROS node or send a message."""
import importlib
from pathlib import Path
import os, sys
from ament_index_python.packages import get_package_share_directory

root=Path(__file__).resolve().parents[1]
prefix=(root/'install').resolve()
for package in ('concept_field','motor_controller','concept_yolop','concept_vehicle_state','concept_control_gate'):
    share=Path(get_package_share_directory(package)).resolve()
    owner=Path(importlib.import_module(package).__file__).resolve()
    if prefix not in owner.parents or prefix not in share.parents:
        raise RuntimeError('Wrong installed package: %s, %s'%(share,owner))
    print('OK',package,owner.relative_to(prefix))

from concept_field.panel import FieldPanel
from concept_field.drive import Driver
from concept_vehicle_state.node import StateNode
from concept_field.cycle import FieldCycle
from concept_control_gate.session import Settings
from concept_control_gate.node import GateNode
from concept_yolop.node import CameraNode,default_path
from motor_controller.motor_controller import MotorController
assert default_path().is_file()
for key in ['direct','lya']:
    controller=FieldCycle(Settings(key,2.,3.5,.9,.7))
    assert bool(controller.follow)==(key=='lya')
