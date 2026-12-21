import rclpy,time,csv,os,sys
from concept_yolop.node import CameraNode,HONDA
assert os.environ['ROS_DOMAIN_ID']=='87' and os.environ['ROS_LOCALHOST_ONLY']=='1'
rclpy.init(args=['--ros-args','-p','calibration:=/home/conceptws/install/share/concept_field/config/honda.json'])
rows=[]
def frame(stamp,frame_id,profile,*a):
 t=time.time_ns()
 assert profile==HONDA
 q=n.frame_timing_ms
 rows.append((stamp.sec*10**9+stamp.nanosec,t,*[q[k] for k in ('capture_to_image_callback','decode_and_projection','inference','restrict_predictions')]))
n=CameraNode(frame_consumer=frame)
try:
 end=time.monotonic()+18
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.15)
  if rows and time.time_ns()-rows[0][1]>12e9:break
 print('frames',len(rows),'graph',n.predictor.cuda_graph_active,'reject',n.geometry_rejected,'stale',n.stale_input_total,flush=True)
 with open(sys.argv[1],'w') as f:csv.writer(f).writerows(rows)
finally:
 n.destroy_node();rclpy.shutdown()
