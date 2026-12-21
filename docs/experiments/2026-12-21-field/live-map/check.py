import os,sys,sqlite3,json,time,math
from pathlib import Path
from collections import deque,Counter
from types import SimpleNamespace as NS
from concept_field.cycle import FieldCycle
from concept_control_gate.session import Settings
from concept_field.drive import Driver
from concept_field.panel import LapView,W
from concept_yolop.node import Predictor
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage,Joy
import cv2,numpy as np
assert os.getenv('ROS_DOMAIN_ID')=='87' and os.getenv('ROS_LOCALHOST_ONLY')=='1'
folder=Path(__file__).parent
db=sqlite3.connect(str(next(folder.glob('*.db3'))))
def records(name,cls):
 for t,data in db.execute('select timestamp,data from messages join topics on topics.id=topic_id where name=? order by timestamp',(name,)):
  yield t,deserialize_message(data,cls)
joy=list(records('/aiformula_control/joy_node/joy',Joy))
print('joy',len(joy),'max ms',max((b[0]-a[0])/1e6 for a,b in zip(joy,joy[1:])))
a=Settings('direct',3.5,3.5,.4,.3)
c=FieldCycle(a);m=c.ctrl.local.memory
s=NS(cycle=c,trail=deque(maxlen=4000),auto_active=False)
net=Predictor()
times=[];counts=Counter()
for i,(_,img) in enumerate(records('/concept/view/input/compressed',CompressedImage)):
 ns=img.header.stamp.sec*10**9+img.header.stamp.nanosec
 bgr=cv2.imdecode(np.frombuffer(img.data,np.uint8),1)
 now=ns+155000000
 state=dict(leftRpm=70,rightRpm=70,gyro=.05,valid=True,wheel_source_ns=now,gyro_source_ns=now)
 if i==12:
  c.enabled=True;c.gate(dict(field='C',output_enabled=True,manual_held=True,paused=True))
  assert not c.enabled and c.ctrl.local.memory is m and c.ctrl.clean==0
 if i==22:
  dist=m.distance;c.stop('camera_expired')
  assert c.ctrl.local.memory is m and m.distance==dist and not m.proposal
 if i==30:
  old=c;c=FieldCycle(Settings('direct',3.5,3.5,0.,0.,measure_only=True));c.inherit_map(old.ctrl);s.cycle=c;start=m.distance
 t=time.monotonic()
 frame=net.predict(bgr)
 inf=time.monotonic()
 d=c.step(ns,now,state,*frame)
 counts[d.reason]+=1
 times.append([(inf-t)*1e3,(time.monotonic()-inf)*1e3])
 assert d.reason!='processing_fault',c.fault
 if i>=30:assert d.speed==0 and d.yaw==0
 view=Driver.lap_view(s)
 if i==55:break
assert m.distance>start and len(s.trail)>2
assert c.step(ns+1,ns+261000001,state,*frame).reason=='camera_expired'
assert c.ctrl.local.memory is m
print('PASS map',m.distance,len(s.trail),len(m.history),counts,'p50/90',np.percentile(times[3:],[50,90],axis=0))
app=W.QApplication([]);w=LapView();w.resize(265,345)
w.updated=time.monotonic();w.data=json.loads(json.dumps(view,default=lambda v:v.tolist(),allow_nan=False))
assert w.grab().save(str(folder/'view.png'))
print('PASS Qt offscreen')
