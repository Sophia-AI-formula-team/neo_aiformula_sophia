import os,sys,glob,time,json,cv2,numpy as np,pickle,bisect,collections,math,sqlite3,struct,cProfile,pstats
from pathlib import Path
from concept_field.cycle import FieldCycle
from concept_control_gate.session import Settings
from concept_field.road_memory import SurveyOdometry
from concept_field import fast27
cv2.setNumThreads(1)
db=sqlite3.connect('file:'+glob.glob('bag/*db3')[0]+'?immutable=1',uri=True)
def records(topic):
 for t,raw in db.execute('select timestamp,data from messages where topic_id=(select id from topics where name=?) order by timestamp',(topic,)):
  yield t,json.loads(raw[8:8+int.from_bytes(raw[4:8],'little')-1])
state=list(records('/concept/vehicle_state'))
st=[t for t,s in state]
plans={d['capture_ns']:d for _,d in records('/concept/decision')}
gates=list(records('/concept/gate/status'))
def replay(log,files):
 od=SurveyOdometry();last=0;si=gi=0;res=[]
 for f in files:
  ns=int(f.stem)
  if ns not in plans:continue
  p=plans[ns];entry=p['issued_ns']-round(p['dt_ms']['planning']*1e6)
  if ns-last>300000000:
   c=FieldCycle(Settings(**p['settings']));gi=bisect.bisect_left([t for t,d in gates],entry-150000000);si=bisect.bisect_left(st,entry-600000000)
   od=SurveyOdometry()
  last=ns
  while gi<len(gates) and gates[gi][0]<=entry:
   c.gate(gates[gi][1]);gi+=1
  while si<len(state) and state[si][0]<=entry:
   od.add(state[si][1]);si+=1
  jpg,r,l,det=pickle.loads(f.read_bytes())
  im=cv2.imdecode(np.frombuffer(jpg,'uint8'),1)
  road,lane=[np.unpackbits(j).reshape(360,640).view(bool)for j in (r,l)]
  c.ctrl.local.memory.odometry=od
  t=time.monotonic()
  d=c.step(ns,entry,state[si-1][1],im,road,lane,det)
  elapsed=(time.monotonic()-t)*1000
  if d.reason=='processing_fault':raise RuntimeError(c.fault)
  rep=d.report or {}
  res.append([ns,d.reason,d.speed,d.yaw,elapsed,len(d.seen),rep.get('avoid'),rep.get('margin_m'),rep.get('smooth'),rep.get('gap_m')])
 print(log,'native',bool(fast27.NATIVE),len(res),collections.Counter(x[1]for x in res),np.percentile([x[4]for x in res],[50,90,95,99]))
 Path(log+'.json').write_text(json.dumps(res))
if __name__=='__main__':
 files=sorted(Path('cache').glob('*.pkl'))
 if not Path('cases').exists():Path('cases').write_text('\n'.join(str(f) for f in files))
 files=list(map(Path,Path('cases').read_text().splitlines()))
 pr=cProfile.Profile()
 if 'PROFILE'in os.environ:pr.enable()
 replay(sys.argv[1],files)
 if 'PROFILE'in os.environ:
  pr.disable();pstats.Stats(pr).strip_dirs().sort_stats('cumtime').print_stats(35)
