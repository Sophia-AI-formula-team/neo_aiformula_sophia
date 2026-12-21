from laptest import app,state,folder,c
from concept_field.panel import FieldPanel,G,W
from types import SimpleNamespace as NS
from concept_control_gate.session import Settings
from sensor_msgs.msg import CompressedImage
from rclpy.serialization import deserialize_message
import os,sqlite3,time
os.environ['FIELD_LOG_DIR']=str(folder/'demo')
os.environ['FIELD_SETTINGS']=Settings('direct',3.5,3.5,.4,.3).encode()
class Fake:
 def get_clock(self):return NS(now=lambda:NS(nanoseconds=time.time_ns()))
 def declare_parameter(self,key,default):
  return NS(value={'target_speed_mps':3.5,'field_profile':'C','run_mode':'vehicle'}[key])
 def create_publisher(self,*a,**kw):pass
 create_subscription=create_client=create_publisher
p=FieldPanel(Fake());p.timer.stop()
p.lap_view.data=state;p.lap_view.updated=time.monotonic()
p.show();app.processEvents()
print('panel',p.width(),p.height(),p.camera.size(),p.lap_view.size())
assert p.lap_view.width()>=170 and p.camera.width()>250
assert p.grab().save(str(folder/'main.png'))
p.audit.close()
