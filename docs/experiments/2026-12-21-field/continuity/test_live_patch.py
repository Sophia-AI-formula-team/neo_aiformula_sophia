"""Offline checks. No ROS context or motor output."""
import sys,time,json,os,threading,math
from types import SimpleNamespace as NS
from pathlib import Path
import numpy as np
from concept_field.drive import Driver
from concept_field.cycle import FieldCycle
from concept_control_gate.core import Gate
from concept_control_gate.session import Settings
from concept_control_gate.limits import FieldLimits
sys.path.append(str(Path.home()/'.local/share/af-pad'))
from bridge import Bridge,NEUTRAL
def pad(concept=True):
 b=Bridge.__new__(Bridge);b.topic='offline'
 b.concept=concept;b.ready_at=0;b.last=10.;b.active=True;b.idle_until=0.;b.previous=(NEUTRAL.copy(),[0]*13);b.live=True
 b.sent=10.;b.log=[];b.publish=lambda a,k:b.log.append((a,k))
 return b
idle=[0,0,-32767,0,0,-32767,0,0,0]
held=idle.copy();held[2]=32767
b=pad();b.reset('udp_timeout');assert not b.log
assert b.accept(10.14,idle)==b'L' and len(b.log)==1
assert b.accept(10.15,held)==b'L' and b.log[-1][0][2]==-1.
for reason,dt,concept in [('pad_lost',.12,True),('udp_timeout',.21,True),('udp_timeout',.12,False)]:
 b=pad(concept);b.reset(reason);assert b.accept(10+dt,idle)==b'W' and not b.active
b=pad();b.previous=([0,0,-1.,0,0,1.,0,0],[0]*13)
b.reset('udp_timeout');assert b.log==[(NEUTRAL,[0]*13)] and b.accept(10.12,held)==b'W'
print('UDP short neutral, held loss, long gap, physical loss and MapAssist PASS')
os.environ['FIELD_SETTINGS']=Settings('direct',2,3.5,.4,.4).encode()
f=FieldLimits('C',3.5);f.last_wheel=f.last_gyro=1
f.panel_source=1100000000;f.panel_at=1.1
f.observe(800000000,1.,1000000000,1.)
assert f.ready(1100000000,1.10,resume_request=True)=='ok'
assert f.ready(1100000000,1.10)!='ok'
f.observe(810000000,0.,1100000000,1.1)
assert f.ready(1100000000,1.10,resume_request=True)!='ok'
g=Gate();g.enabled=True;g.recover_gap=True
g.joy(False,(0.,0.),1.09,1.1,1.1)
assert g.resume(1.10,1.10)
assert g.command((1.,0.),1.09,1.11,1.11)=='before_resume_or_duplicate'
assert g.command((1.,0.),1.12,1.32,1.32)=='accepted'
g.joy(True,(-.3,.2),1.33,1.33,1.33)
assert g.paused and g.demand(1.34,1.34)==(-.3,.2)
assert g.command((1.,0.),1.34,1.35,1.35)=='inactive'
g.joy(False,(0.,0.),1.36,1.36,1.36)
assert g.paused and g.demand(1.37,1.37)==(0.,0.)
assert g.resume(1.38,1.38)
assert g.command((1.,0.),1.39,1.66,1.66)=='expired_image'
assert g.demand(1.66,1.66)==(0.,0.)
print('resume readiness, old image refusal and manual priority PASS')
hits=[]
c=NS(enabled=True,ctrl=NS(response=NS(enabled=False,gate=lambda d:None)),reset=lambda:hits.append(True))
a=dict(output_enabled=True,manual_held=False,estop=False,paused=False,state_fresh=True,joy_fresh=True,auto_fresh=False)
FieldCycle.gate(c,a);assert not hits
FieldCycle.gate(c,dict(a,manual_held=True));assert hits
print('controller retained across adaptation gap, reset on takeover PASS')
results=[]
u=NS(inbox=threading.Condition(),guard=threading.RLock(),done=False,latest_observation=None,camera=NS(frame_timing_ms={}),get_clock=lambda:NS(now=lambda:NS(nanoseconds=100)))
def consume(entry,start,ns,f,p,frame,tm):results.append((ns,frame['bgr'].item(),frame['scores'].item()))
u.process=consume
for k in range(5):
 img=np.array([k]);det=dict(boxes=img,labels=img,scores=img)
 Driver.on_observation(u,NS(sec=0,nanosec=k),'cam','test',img,img,img,det)
 img[0]=55
w=threading.Thread(target=Driver.plan_latest,args=(u,),daemon=True);w.start()
time.sleep(.1)
with u.inbox:u.done=True;u.inbox.notify_all()
w.join(1);assert results==[(4,4,4)] and not w.is_alive()
print('latest only, frame/score ownership, clean shutdown PASS')
