"""Passive timing and motion samples. No control publishers or service calls."""
import time,os,sys,json,csv
from pathlib import Path
from collections import deque
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_msgs.msg import String
pid=int(sys.argv[1])
start=time.monotonic()
rclpy.init()
n=rclpy.create_node('field_input_observer',enable_rosout=False,start_parameter_services=False)
f=open('passive.csv','x',buffering=1)
out=csv.writer(f)
out.writerow(['receipt_ns','source','stamp_ns','gap_ms','age_ms','command','yaw','right','left','reason'])
prev={};gate={};last=0;history=deque();counts={}
e=open('samples.jsonl','x',buffering=1)
def log(k,t,*values):
 now=time.time_ns()
 out.writerow([now,k,t,round((now-prev.get(k,now))/1e6,2),round((now-t)/1e6,2),*values])
 prev[k]=now;counts[k]=counts.get(k,0)+1
def joy(k,m):
 log(k,m.header.stamp.sec*10**9+m.header.stamp.nanosec)
def status(m):
 global gate
 gate=json.loads(m.data)
 log('gate',int(gate['t']*1e9),gate['linear_mps'],gate['yaw_rps'],'','',gate['reason'])
def wheel(m):
 global last
 d=json.loads(m.data);t=d.get('wheel_source_ns') or 0
 if not gate or not d.get('valid') or t<=last:return
 u=gate['linear_mps'];y=gate['yaw_rps'];l=d['leftRpm'];r=d['rightRpm']
 active=gate['mode']=='manual' and gate['joy_fresh'] and gate['converter_ready'] and abs(t/1e9-gate['t'])<.3
 if active:log('wheel',t,u,y,r,l)
 if t-last>200000000 or abs(y)>.01 or (not active and max(abs(l),abs(r))>2):history.clear()
 last=t
 if abs(y)>.01:return
 history.append((t,u if active else 0,r,l))
 while history and t-history[0][0]>2000000000:history.popleft()
 if not active or not u:return
 sign=1 if u>0 else -1
 moving=[]
 for a in reversed(history):
  if min(a[2]*sign,a[3]*sign)<6 or a[1]*sign<=0:break
  moving.append(a)
 if len(moving)<3:return
 dur=(t-moving[-1][0])/1e9
 before=[a for a in history if a[0]<moving[-1][0] and max(abs(a[2]),abs(a[3]))<=2]
 kind=None
 if .2<=dur<.3 and before and moving[-1][0]-before[-1][0]<=250000000:kind='onset_observed'
 if dur>=1.2 and max(a[1] for a in moving)-min(a[1] for a in moving)<.04:kind='rolling_observed'
 if kind and t-prev.get(kind,0)>1000000000:
  prev[kind]=t
  print(json.dumps(dict(kind=kind,t=t,request=moving[-1][1],seconds=dur,right=r,left=l)),file=e)
for k,topic in [('raw','joy'),('mapped','joy_l2_throttle')]:
 n.create_subscription(Joy,'/aiformula_control/joy_node/'+topic,lambda m,k=k:joy(k,m),qos_profile_sensor_data)
n.create_subscription(String,'/concept/gate/status',status,qos_profile_sensor_data)
n.create_subscription(String,'/concept/vehicle_state',wheel,qos_profile_sensor_data)
try:
 while Path('/proc/%d'%pid).exists() and time.monotonic()-start<7200 and f.tell()<32000000:
  rclpy.spin_once(n,timeout_sec=.4)
finally:
 print(counts);f.close();e.close();n.destroy_node();rclpy.shutdown()
