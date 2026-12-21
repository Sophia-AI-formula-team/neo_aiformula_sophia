from pathlib import Path
import os,json,time,tempfile
from concept_field import bringup
from concept_field.panel import FieldPanel,W
from types import SimpleNamespace as NS
from concept_control_gate.session import Settings
folder=Path(__file__).parent
app=W.QApplication([])
with tempfile.TemporaryDirectory() as d:
    d=Path(d)
    (d/'1').mkdir();(d/'1/cmdline').write_bytes(b'ros2 launch oa.launch.py')
    (d/'2').mkdir();(d/'2/exe').symlink_to('/test/zed_wrapper')
    (d/'2/status').write_text('PPid: 1')
    assert bringup.hardware_owners(d)==['OA zed_wrapper PID 2']
print('hardware',bringup.hardware_owners())
os.environ['FIELD_LOG_DIR']=str(folder/'demo')
os.environ['FIELD_SETTINGS']=Settings('direct',3.5,3.5,.4,.3).encode()
class Fake:
 def get_clock(self):return NS(now=lambda:NS(nanoseconds=time.time_ns()))
 def declare_parameter(self,key,default):
  return NS(value={'target_speed_mps':3.5,'field_profile':'C','run_mode':'vehicle'}[key])
 def create_publisher(self,*a,**kw):pass
 create_subscription=create_client=create_publisher
p=FieldPanel(Fake());p.timer.stop()
p.render()
print('startup',p.note.text())
assert 'ZED' in p.note.text()
for line in next((Path.home()/'concept-field/logs').glob('*133408*jsonl')).open():
 t,k,s=json.loads(line)
 if t>1797827865009162000:break
 if k=='gate':p.status=s
 if k=='state':p.motion(NS(data=json.dumps(s)))
 if k=='plan':p.plan(NS(data=json.dumps(s)))
a=p.display_track
print('track',a.dist,len(a.trail),len(a.rows),a.segment)
assert a.dist>200 and len(a.rows)>20
data=dict(version=0,stage='collect',distance=0.,reference=[],near=[],objects=[],gaps=0,match=None)
assert a.compose(dict(data,stage='closed')).get('estimate') is None
p.map_update(NS(data=json.dumps(data)))
p.resize(1150,680);p.show();app.processEvents()
print('sizes',p.camera.size(),p.lap_view.size())
assert p.lap_view.grab().copy(0,58,p.lap_view.width(),p.lap_view.height()-104).save(str(folder/'map.png'))
p.audit.close()
