import json,os,gzip,math,sys,time
from pathlib import Path
from collections import deque
from types import SimpleNamespace as NS
import numpy as np
from concept_field import laps
from concept_field.profile27 import Profile
from concept_field.road_memory import Road,SurveyOdometry
from concept_field.lap_record import observe
from concept_field.drive import Driver
from concept_field.panel import LapView,W
from concept_field.perception import BODY_W
assert os.environ.get('ROS_DOMAIN_ID')=='87'
folder=Path(__file__).parent
print('code',sys.modules['concept_field.drive'].__file__)
events=list(map(json.loads,gzip.open(folder/'input.jsonl.gz','rt')))
laps.init()
class Local:
 def get(self,*a):return None,'none'
def run(mode):
 q=Profile();q.configure(3.5,'adaptive',2.);q.turn_limit=1.675
 rd=Road(Local(),q,3.5,True);m=rd.memory=laps.Survey(True,q)
 driver=NS(cycle=NS(ctrl=NS(local=rd)),trail=deque(maxlen=4000),auto_active=True,survey_odom=SurveyOdometry())
 if mode!='baseline':m.odometry=driver.survey_odom
 matches=[];unsupported=0;missing=0;seen=0;submits=0;snap=None
 for log_ns,k,d in events:
  if k=='state':
   Driver._state(driver,NS(data=json.dumps(d)))
   continue
  ns,v,reason,obs=d
  if not v or reason in ('camera_expired','state_unavailable') or v[0]<-.15 or v[0]>4 or abs(v[1])>1.35:continue
  rd.local.stats=obs
  rd.get(ns*1e-9,None,None,None,*v)
  observe(m,None)
  if seen%3==0:state=Driver.lap_view(driver)
  seen+=1
  if m.audit.get('stage')=='odom_gap':missing+=1
  if m.pending:
   print(mode,'candidate',m.crossing_result,'observations',len(m.history))
   submits+=1
   m.pending.result(timeout=60)
  if m.failed or m.fault:raise RuntimeError((m.failed,m.fault))
  if m.map is not None:
   if snap is None:
    print('loop',m.length,'paired',int(m.map['paired'].sum()),'total',len(m.grid),'gaps',len(m.map['gaps']),'max_gap',max(b-a for a,b in m.map['gaps']))
    print('version',m.version,'zero quality',sum(m.map['quality']==0))
    assert np.isfinite(m.plan['line']).all() and np.isfinite(m.plan['pace']).all()
    assert not np.any(m.map['quality'][~m.map['paired']])
    snap=Driver.lap_view(driver)
   if 'match' in m.audit:
    if m.distance>310 and not hasattr(m,'test310'):
     print('310 median',np.median(matches),len(matches));m.test310=True
    if not m.supported(m.phase):
     m.guide(NS(adjacent=True),obs,BODY_W)
     assert m.audit['alpha']==0. and m.proposal is None
     unsupported+=1
    matches.append(m.audit['match'])
    if len(matches)==1:snap=Driver.lap_view(driver)
  if m.distance>370:break
 print(mode,'submitted',submits,'distance',m.distance,'lost',missing,'matches',len(matches),'median',np.median(matches)if matches else None,'last',m.audit)
 if mode=='baseline':return
 print('unsupported zero weight',unsupported);assert unsupported>0
 assert submits==1 and len(matches)>0 and snap['stage']=='closed' and m.version==1
 (folder/'closed.json').write_text(json.dumps(snap,allow_nan=False))
 app=W.QApplication([]);w=LapView();w.resize(385,495);w.data=snap;w.updated=time.monotonic()
 assert w.grab().save(str(folder/'closed.png'))
for mode in ('baseline','sensor'):run(mode)
