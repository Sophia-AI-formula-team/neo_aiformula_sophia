from pathlib import Path
import os,pickle,bisect,numpy as np,cv2,sys,time,collections,json
from concept_field.cycle import FieldCycle
from concept_control_gate.session import Settings
from concept_field.road_memory import SurveyOdometry
from concept_field import fast27
assert os.environ.get('ROS_DOMAIN_ID')=='87'
cv2.setNumThreads(1)
root=Path(__file__).parent
samples,state,gates=pickle.loads((root/'frames.bin').read_bytes())
st=[t for t,s in state]
gt=[t for t,d in gates]
last=si=gi=0;res=[]
for ns,(entry,settings,jpg,r,l,raw) in samples.items():
 if ns-last>300000000:
  c=FieldCycle(Settings(**settings));gi=bisect.bisect_left(gt,entry-150000000);si=bisect.bisect_left(st,entry-600000000)
  od=SurveyOdometry()
 last=ns
 while gi<len(gates) and gates[gi][0]<=entry:
  c.gate(gates[gi][1]);gi+=1
 while si<len(state) and state[si][0]<=entry:
  od.add(state[si][1]);si+=1
 im=cv2.imdecode(np.frombuffer(jpg,'uint8'),1)
 road,lane=[np.unpackbits(np.frombuffer(j,'uint8')).reshape(360,640).view(bool)for j in (r,l)]
 det={k:np.frombuffer(b,dt).reshape(shape).copy()for k,(b,dt,shape)in raw.items()}
 c.ctrl.local.memory.odometry=od
 t=time.monotonic()
 d=c.step(ns,entry,state[si-1][1],im,road,lane,det)
 elapsed=(time.monotonic()-t)*1000
 if d.reason=='processing_fault':raise RuntimeError(c.fault)
 rep=d.report or {}
 res.append([ns,d.reason,d.speed,d.yaw,elapsed,len(d.seen),rep.get('avoid'),rep.get('margin_m'),rep.get('smooth'),rep.get('gap_m')])
print(sys.argv[1],bool(fast27.NATIVE),len(res),collections.Counter(x[1]for x in res),np.percentile([x[4]for x in res],[50,90,95,99]))
(root/(sys.argv[1]+'.json')).write_text(json.dumps(res))
