"""Offline counterfactual. No ROS or motors. Wheel distance approximates map arc."""
from concept_field.profile27 import Profile
from concept_field.time_teacher import TimedSurvey
from concept_field.perception import BODY_W
from pathlib import Path
import json,numpy as np
q=Profile();q.configure(3.5,'adaptive',2.);q.turn_limit=1.675
m=TimedSurvey(True,q)
radius=3.5*q.gain[0]/(min(.332,.105*3.5)*q.gain[1])
for ns,v,reason,obs,pose in json.loads(Path(__file__).with_name('sample.json').read_text()):
 x,y,h,s,missing=pose
 if s>295:break
 m.xy=np.array([x,y]);m.yaw=h;m.distance=s;m.arc=s;m.last_t=None
 m.push(ns/1e9,0.,0.,obs,BODY_W,radius)
 if m.map is not None:
  print('candidate',ns,'R',radius,'arc',m.length,'samples',len(m.grid),'paired',m.map['paired'].sum(),'gaps',m.map['gaps'])
  print('finite',np.isfinite(m.plan['line']).all(),np.isfinite(m.plan['pace']).all(),'zero quality',sum(m.map['quality']==0))
  break
else: print('no hit',m.fault)
