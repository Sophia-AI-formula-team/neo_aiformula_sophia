from fast import *
from concept_field.road_memory import Orbit,SurveyOdometry,direction,wrap
from concept_field.perception import BODY_W
import numpy as np
m=Orbit();m.odometry=SurveyOdometry()
itr=iter([x for x in s if x.get("valid") and x.get("t")])
row=next(itr)
prev=None
points=[]
for d in p:
 ns=d['capture_ns'];t=ns*1e-9
 while row and row['t']<t+.10:
  m.odometry.add(row);row=next(itr,None)
 if not d.get('observed') or d['reason']=='camera_expired':continue
 if m.last_t is not None and t-m.last_t>.30:
  if t-m.last_t>=1:m.crossing=None
  m.last_t=None;m.previous=None
 n=len(m.history)
 obs=d['tracking'].get('observed_road') or {}
 m.push(t,*d['observed'],obs,BODY_W,10.)
 if len(m.history)==n or m.origin is None:continue
 s0,x0,y0,h0,*_=m.history[m.origin]
 if not points:print('estimated marker',fmt(t),m.history[m.origin])
 arc,x,y,h,*_=m.history[-1]
 dif=np.array([x-x0,y-y0])
 along=dif@direction(h0)
 across=dif@direction(h0+math.pi/2)
 heading=math.degrees(wrap(h-h0))
 point=(fmt(t),*[round(float(z),2)for z in (arc,along,across,heading,np.mean(obs['adjacent']['width']))])
 if prev is not None and prev<0<=along:print('crossing',points[-1],point)
 prev=along
 points.append(point)
print('nearest after marker + 40m', sorted([x for x in points if x[1]>s0+40],key=lambda x:math.hypot(x[2],x[3]))[:3])
print('last point',points[-1]);print('end',m.distance,m.xy,m.yaw,len(points),m.close_t)
