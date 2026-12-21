"""Offline trigger comparison only. Does not run a planner or send any requests."""
from concept_field.road_memory import Orbit
from concept_field.perception import BODY_W
import json,math,datetime,numpy as np
from pathlib import Path
frames=json.loads(Path(__file__).with_name('sample.json').read_text())
def fmt(t):return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:12]
class Trace(Orbit):
 def build(self,a,r):
  print('crossing candidate',fmt(self.last_t),len(a),'span',round(a[-1,0]-a[0,0],1))
  self.hit=True
for mode in ('old_reset','retained_frame_motion','retained_wheel_pose'):
 m=Trace();longest=0;hits=0;prev=None
 print(mode)
 for ns,v,reason,obs,pose in frames:
  x,y,h,s,lost=pose
  if s>296:break
  if mode=='retained_wheel_pose':
   m.xy=np.array([x,y]);m.yaw=h;m.distance=s;m.arc=s;m.last_t=None
   v=(0.,0.)
  else:
   if not v or reason in ('camera_expired','state_unavailable'):
    if mode=='old_reset':m=Trace()
    continue
   if v[0]<-.15 or v[0]>4 or abs(v[1])>1.35:continue
   if m.last_t is not None and ns/1e9-m.last_t>.30:
    m.last_t=None;m.previous=None;m.crossing=None
  m.push(ns/1e9,*v,obs,BODY_W,10.)
  longest=max(longest,m.distance)
  if getattr(m,'hit',False):hits+=1;m.hit=False
  if m.origin is not None and len(m.history)>m.origin:
   a,x0,y0,h0,*_=m.history[m.origin]
   _,cx,cy,ch,*_=m.history[-1]
   along=(cx-x0)*math.cos(h0)+(cy-y0)*math.sin(h0)
   across=(cy-y0)*math.cos(h0)-(cx-x0)*math.sin(h0)
   if prev and prev<0<=along and abs(ch-h0)>math.pi:
    print('cross',fmt(ns/1e9),round(across,2),round(math.degrees(math.remainder(ch-h0,math.tau)),2))
   prev=along
 print('max m',round(longest,2),'hits',hits)
