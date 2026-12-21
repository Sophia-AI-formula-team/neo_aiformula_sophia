import os,time,math,json
from pathlib import Path
from collections import deque
from types import SimpleNamespace as NS
from concept_field.cycle import FieldCycle
from concept_field.lap_record import observe
from concept_control_gate.session import Settings
from concept_field.drive import Driver
from concept_field.panel import LapView,W
assert os.getenv('ROS_DOMAIN_ID')=='87'
folder=Path(__file__).parent
c=FieldCycle(Settings('direct',3.5,3.5,.4,.3))
m=c.ctrl.local.memory
s=NS(cycle=c,trail=deque(maxlen=4000),auto_active=True)
view=dict(fit=[1.5,0,0],adjacent=dict(age=0.,observed_m=8.,radius=.02,width=[3.2,3.2],edge_age=[0.,0.]))
snap={}
d=NS(report=dict(paths=[[[i*.2,.001*i*i] for i in range(40)]],choice=0),speed=2.,seen=[])
for i in range(610):
 t=100.+i/10.
 if i in (100,180):
  c.reset();assert m is c.ctrl.local.memory
 s.auto_active=not 100<=i<180
 m.push(t,3.,.15,view,.5,12.)
 observe(m,None)
 if i%2==0:state=Driver.lap_view(s,d)
 if i==250:snap['partial']=state
 if m.pending is not None:m.pending.result(timeout=45)
 if m.failed:raise RuntimeError(m.failed)
 if m.map is not None and m.audit.get('match') and i%2==0:
  snap['closed']=state;break
assert len(snap)==2,(m.version,m.fault,m.failed)
assert len(state['pace'])==len(state['reference'])>20
c.reset();assert c.ctrl.local.memory.map is m.map
app=W.QApplication([]);w=LapView();w.resize(330,420)
for name,state in snap.items():
 w.data=json.loads(json.dumps(state,allow_nan=False));w.updated=time.monotonic()
 assert w.grab().save(str(folder/(name+'.png')))
 print('PASS',name,state['length'],len(state['reference']),state['match'])
