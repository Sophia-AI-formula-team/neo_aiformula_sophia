"""Isolated Foxy smoke. No publisher or subscription on real CAN_OUT."""
import os,sys,sqlite3,tempfile,time,subprocess,signal
from types import SimpleNamespace as NS
from pathlib import Path
assert os.getenv('ROS_LOCALHOST_ONLY')=='1' and os.getenv('ROS_DOMAIN_ID')=='87'
import rclpy
from rclpy.serialization import deserialize_message
from rclpy.qos import qos_profile_sensor_data
from concept_field.recorder import TOPICS
from concept_control_gate.node import GateNode, Frame, CAN_OUT, MOTOR_IN, JOY
from std_msgs.msg import String
assert CAN_OUT not in TOPICS
topic='/concept/record/reference_signal'
assert topic in TOPICS
rclpy.init()
n=rclpy.create_node('offline_bag_test',enable_rosout=False,start_parameter_services=False)
pub=n.create_publisher(Frame,topic,qos_profile_sensor_data)
actual=[]
sink=NS(topic_name=CAN_OUT,publish=actual.append)
fake=NS(can=sink,record_can=pub,trace={},get_clock=n.get_clock,gate=NS(enabled=False,reason='test',manual_held=False),field=NS(profile='C'),frame_serial=0,drive_history=[],wheel_response=NS(sent=lambda *a:None),output_was_zero=True,edge_number=0,output_edges=[])
sender=NS(node_namespace='/test',node_name='socket_can_sender')
readers=[sender]
fake.sender='/test/socket_can_sender'
fake.get_subscriptions_info_by_topic=lambda t:readers
fake.get_node_names_and_namespaces=lambda:[('socket_can_sender','/test')]
fake.cmd=NS(topic_name='/concept/internal/motor_cmd')
fake.now=time.time
fake.count_publishers=lambda t:int('unused_motor' not in t and not t.endswith('tracking_cmd'))
assert GateNode.graph_ok(fake)
readers.append(NS(node_namespace='/test',node_name='foreign'))
assert not GateNode.graph_ok(fake) and 'can_readers' in fake.trace['graph_conflict']
readers.pop()
original=fake.count_publishers
for t in (CAN_OUT,MOTOR_IN,JOY,'/concept/auto_cmd','/concept/vehicle_state','/concept/drive/tracking_cmd'):
 fake.count_publishers=lambda name:original(name)+(name==t)
 assert not GateNode.graph_ok(fake) and fake.trace['graph_conflict']['topic']==t
fake.count_publishers=original
with tempfile.TemporaryDirectory() as tmp:
 from concept_field.recorder import BagRecorder
 recorder=BagRecorder(tmp)
 path=Path(recorder.start().path)
 try:
  for i in range(250):
   rclpy.spin_once(n,timeout_sec=.025)
   if pub.get_subscription_count()==1:break
  else:raise RuntimeError('recorder not found')
  time.sleep(.3)
  for i in range(25):
   assert n.count_subscribers(CAN_OUT)==0 and GateNode.graph_ok(fake)
   GateNode.publish_frame(fake,bytes([i]*8))
   time.sleep(.035)
  time.sleep(.3)
 finally:
  recorder.close()
  for _ in range(300):
   if recorder.status().state not in ("starting","recording","stopping"):break
   time.sleep(.05)
  print(recorder.status().state)
 db=sqlite3.connect(str(next(path.glob('*.db3'))))
 rows=[deserialize_message(data,Frame) for data, in db.execute('select data from messages join topics on topics.id=topic_id where name=? order by messages.id',(topic,))]
 assert len(rows)==len(actual)==25 and all(bytes(a.data)==bytes(b.data) and a.header==b.header and a.id==b.id for a,b in zip(actual,rows)),len(rows)
 print('PASS 25/25 frames, matching timestamp, ID, payload, zero CAN_OUT subscribers; graph protection tests passed')
n.destroy_node();rclpy.shutdown()
