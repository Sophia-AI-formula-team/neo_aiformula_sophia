"""Synthetic boundary cases around an already established start section."""
import math
import numpy as np
from concept_field.road_memory import Orbit,SurveyOdometry
from types import SimpleNamespace as NS
view=dict(fit=[0.,0.,0.],adjacent=dict(width=[3.,3.],age=0.,radius=.05,observed_m=5.,edge_age=[0.,0.]))
def cross(mode):
 m=Orbit();m.origin=0;m.history=[[0.,0.,0.,0.,2.,2.,1.]]
 m.arc=m.distance=100.;m.yaw=math.tau;m.crossing=None
 hits=[]
 m.build=lambda *args:hits.append(1)
 for j in (0,1):
  x=(-.3,.3)[j]*(-1 if mode=='reverse' else 1)
  y=4. if mode=='lateral' else 0.
  h=math.pi if mode=='opposite' else (0 if mode=='straight' else math.tau)
  m.odometry=NS(at=lambda stamp:(x,y,h,100.5+.5*j,int(mode=='wheel_gap' and j)))
  m.last_t=None
  m.push(1.+j*(1.3 if mode=='long_gap' else .32),2.,0.,{} if mode=='no_road' and j else view,.38,10.)
 assert len(hits)==int(mode=='forward'),(mode,hits)
 print('PASS',mode,len(hits))
for mode in ('forward','reverse','lateral','opposite','straight','wheel_gap','no_road','long_gap'):cross(mode)
o=SurveyOdometry()
def add(t,v):
 o.add(dict(sample_mode='independent_live',valid=True,wheel_source_ns=t,gyro_source_ns=t,gyro=0.,leftRpm=v,rightRpm=v))
add(1000000000,100);add(1100000000,100);d=o.distance
add(1100000000,500);add(1090000000,500)
assert o.distance==d and abs(o.at(1050000000)[0]-d/2)<1e-8
add(1600000000,100)
assert o.at(1270000000) is None and o.distance==d
print('PASS duplicate/out-of-order, interpolation, no extrapolation across wheel loss')
