import rclpy,time,csv
from sensor_msgs.msg import Image
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import MultiThreadedExecutor
qos_profile_sensor_data.depth=1
rclpy.init()
ex=MultiThreadedExecutor(num_threads=3)
rows=[]
nodes=[]
for i in range(3):
 n=rclpy.create_node('z_time_'+str(i),enable_rosout=False,start_parameter_services=False)
 nodes.append(n)
 def cb(msg,i=i):
  t=time.time_ns()
  rows.append((i,msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec,t))
  if i:time.sleep(.062)
 if i<2:n.create_subscription(Image,'/opti_oa_field/left/image',cb,qos_profile_sensor_data)
 else:
  def diag(msg):
   for status in msg.status:
    if 'zed' in status.name.lower(): print(status.message,[(v.key,v.value) for v in status.values if v.key in ('Capture','Video/Depth')],flush=True)
  n.create_subscription(DiagnosticArray,'/diagnostics',diag,qos_profile_sensor_data)
 ex.add_node(n)
end=time.monotonic()+12
while time.monotonic()<end:ex.spin_once(timeout_sec=.1)
ex.shutdown()
with open('callbacks.csv','w') as f:csv.writer(f).writerows(rows)
print(len(rows))
rclpy.shutdown()
