"""Offline only. No ROS init, device access, motor publishers or services."""
import os,sys,time,json,tempfile
from types import SimpleNamespace as N
from pathlib import Path
import numpy as np
from concept_control_gate.floor_probe import VminTrial
from concept_control_gate.session import Settings
from concept_control_gate.core import Gate
from concept_control_gate.limits import FieldLimits
from concept_control_gate.node import GateNode
from concept_field.drive import vmin_view
from concept_field.panel import FieldPanel,W
cfg=Settings('direct',2.,3.5,0.,0.,measure_only=True)
os.environ['FIELD_SETTINGS']=cfg.encode()
f=FieldLimits('C',3.5)
g=Gate()
g.enabled=g.ready=True
g.joy_at=f.panel_at=0.
f.held=True;g.paused=False
for attr,key,val in [(g,'manual_held',True),(g,'estop',True),(f,'held',False),(g,'paused',True),(g,'enabled',False),(g,'joy_at',-1.),(f,'distance',.81),(f,'heading',.11),(f,'rate',.27),(f,'speed',.61),(f,'panel_at',-.2)]:
 old=getattr(attr,key);setattr(attr,key,val)
 assert VminTrial(0).guard(.01,f,g,True),key
 setattr(attr,key,old)
assert VminTrial(0).guard(.01,f,g,False)
assert VminTrial(-4).guard(.01,f,g,True)
for fault in ('asym','gap','stall','static','normal'):
 p=VminTrial(0)
 for i in range(180):
  t=i*.02;v=p.command
  rpm=0 if fault=='static' or (not p.start and v<.4) or (p.start and fault=='stall') else 25
  p.sample(t+(.25 if i>10 and fault=='gap' else 0),v,0.,rpm,0 if fault=='asym' else rpm)
  if p.error or p.result:break
 print(fault,p.error,p.result)
 if fault=='normal':assert p.result==(.4,.35)
 else:assert p.error and p.result is None
m=np.ones((360,640),bool)
frame=dict(road=m,lane=~m,bgr=np.full((360,640,3),110,np.uint8),boxes=np.empty((0,4)),labels=np.empty(0,int),scores=np.empty(0))
assert vmin_view(frame,(),(0.,0.),.12)=='no_lane_support'
from concept_field.perception import FX,FY,CX,CY,HEIGHT
y,x=np.indices(m.shape)
edge=1.45*FX*(y-CY)/(FY*HEIGHT)
frame.update(road=abs(x-CX)<edge,lane=abs(abs(x-CX)-edge)<5.)
assert vmin_view(frame,(),(0.,0.),.12)=='ok',vmin_view(frame,(),(0.,0.),.12)
assert vmin_view(dict(frame,road=~m),(),(0.,0.),.12)!='ok'
assert vmin_view(dict(frame,boxes=np.array([[318.,205.,361.,276.]]),scores=np.array([.35]),labels=np.array([91])),(),(0.,0.),.12)=='probe_blocked'
print('clear, missing road, F01 cone OK')
clock=[100000000000]
now=time.monotonic()
f=FieldLimits('C',3.5)
g=Gate();g.enabled=g.ready=True;g.joy_at=now
z=N(field=f,gate=g,trial=None,vmin_view='ok',vmin_stamp=clock[0]-100000000,vmin_rest=now-1.,run_mode='vehicle',config_ready=True,probe=True,graph_ok=lambda:True,state_fresh=lambda:True,report=lambda:None,stop=lambda:None,now=lambda:clock[0]/1e9,get_clock=lambda:N(now=lambda:N(nanoseconds=clock[0])),trace=dict(received=0,accepted_count=0),recent_requests=[],limit=3.5,dispatch_accepted=lambda event:None)
for k in ('operator','end_trial','trial_ready','supervise','auto'):setattr(z,k,getattr(GateNode,k).__get__(z))
def heart(held):
 clock[0]+=1000000
 z.operator(N(data=json.dumps(dict(ns=clock[0]-1,window='offline',profile='C',pressed=held,vmin=held))))
def camera(v):
 clock[0]+=10000000
 s,ns=divmod(clock[0]-1000000,10**9)
 z.auto(N(header=N(stamp=N(sec=s,nanosec=ns),frame_id='base_link'),twist=N(linear=N(x=v,y=0.,z=0.),angular=N(x=0.,y=0.,z=0.))))
heart(False);heart(True);assert z.trial and not g.paused
camera(.5);assert g.auto==(.20,0.),z.trace
heart(False);assert g.paused and z.trial is None
heart(True);assert g.paused
heart(False);g.ready=True;z.vmin_rest=now-1;heart(True);assert z.trial
camera(0.);assert g.paused and not z.trial
print('hold, step cap, release, no rearm, blocked view OK')
with tempfile.TemporaryDirectory() as tmp:
 os.environ.update(HOME=tmp,FIELD_LOG_DIR=tmp,QT_QPA_PLATFORM='offscreen')
 app=W.QApplication([])
 node=N(declare_parameter=lambda k,v:N(value={'field_profile':'C','target_speed_mps':3.5,'run_mode':'vehicle'}[k]),create_publisher=lambda *a:N(publish=lambda msg:None),create_subscription=lambda *a:None,create_client=lambda *a:None,get_clock=z.get_clock)
 p=FieldPanel(node)
 report=dict(settings=json.loads(cfg.encode()),mode='paused',t=time.time(),reason='vmin_done',paused=True,converter_ready=True,state_fresh=True,joy_fresh=True,output_enabled=True,manual_held=False,floor_probe=dict(start=None,sustain=None,text=''),vmin_result=[.4,.35],vmin_stopped=False)
 def update():
  p.gate(N(data=json.dumps(report)));p.render()
 update()
 assert not p.pending_settings and not p.buttons['hold'].isHidden() and p.buttons['go'].isHidden()
 p.held=True;report['vmin_stopped']=True;update();assert not p.pending_settings
 p.held=False;update()
 assert p.pending_settings['values']['start']==.4 and p.pending_settings['values']['sustain']==.35 and not p.pending_settings['values']['measure_only']
 report.update(config_id=p.pending_settings['id'],config_ready=True,settings=p.pending_settings['values'],floor_probe=None,vmin_result=None)
 update()
 assert (Path(tmp)/'concept-field/session219.json').is_file() and not p.requests
 assert p.buttons['hold'].isHidden() and not p.buttons['go'].isHidden()
 print('Qt: stopped + release, saved, no auto-resume OK')
 report.update(vmin_stopped=True,vmin_active=False,paused=True,output_enabled=False,settings=json.loads(cfg.encode()),floor_probe=dict(start=None,sustain=None,text=''),vmin_result=None)
 update()
 assert p.override_btn.isEnabled()
 W.QInputDialog.getDouble=lambda *args:(0.,True)
 p.override_vmin()
 assert not p.pending_settings
 W.QInputDialog.getDouble=lambda *args:(.42,True)
 p.override_vmin()
 values=p.pending_settings['values']
 assert values['start']==values['sustain']==.42 and not values['measure_only']
 assert values['first']==cfg.first and values['flying']==cfg.flying
 report.update(config_id=p.pending_settings['id'],settings=values,floor_probe=None)
 update()
 assert not p.requests and p.override_btn.text()=='Vmin 0.42'
 assert json.loads((Path(tmp)/'concept-field/session219.json').read_text())==values
 print('manual override, zero rejection, saved settings, no auto GO OK')
for ms in (31,96,10,30):
 for first in [(0,20),(20,0)]:
  trial=VminTrial(0)
  trial.sample(0,.20,0.,*first)
  trial.sample(ms/1000,.20,0.,21,20)
  assert not trial.error and not trial.result and trial.command==.20
  for i in range(1,90):
   trial.sample(ms/1000+.02*i,trial.command,0.,27,13)
  assert trial.result==(.20,.15)
print('4 measured delays x both directions + unequal RPM OK')
