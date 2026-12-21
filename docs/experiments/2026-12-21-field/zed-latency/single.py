import time,rclpy,csv,statistics
from rclpy.executors import SingleThreadedExecutor,_rclpy
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
class Timing(SingleThreadedExecutor):
 def _take_subscription(self,sub):
  with sub.handle as capsule:
   result=_rclpy.rclpy_take(capsule, sub.msg_type, sub.raw)
   if result:
    msg,info=result
    if not rows:print(info,flush=True)
    h=msg.header.stamp;rows.append([delay,h.sec*10**9+h.nanosec,info.get('source_timestamp',0),info.get('received_timestamp',0),time.time_ns()])
    return msg
qos_profile_sensor_data.depth=1
rclpy.init()
n=rclpy.create_node('image_age_only',enable_rosout=False,start_parameter_services=False)
ex=Timing();ex.add_node(n);rows=[]
def cb(m):
 if delay:time.sleep(delay/1000.)
n.create_subscription(Image,'/opti_oa_field/left/image',cb,qos_profile_sensor_data)
for delay in [0,62,0,62]:
 start=time.monotonic();i=len(rows)
 while time.monotonic()-start<5:ex.spin_once(timeout_sec=.1)
 print(delay,len(rows)-i,flush=True)
with open('single.csv','w') as f:csv.writer(f).writerows(rows)
ex.shutdown();n.destroy_node();rclpy.shutdown()
for d in (0,62):
 v=[r for r in rows if r[0]==d]
 for a,b in [(1,2),(2,3),(3,4),(2,4),(1,4)]:
  z=sorted((r[b]-r[a])/1e6 for r in v)
  if z:print(d,a,b,[round(z[int(len(z)*q)],2) for q in [.05,.5,.95]])
