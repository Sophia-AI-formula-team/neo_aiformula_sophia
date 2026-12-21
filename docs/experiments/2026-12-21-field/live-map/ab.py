exec(open(str(__import__('pathlib').Path(__file__).with_name('check.py'))).read().split('a=Settings(')[0])
import cProfile,pstats
from concept_field.fast27 import NATIVE
from std_msgs.msg import String
from bisect import bisect_right
import pickle
cache=folder/'frames.pkl'
if not cache.exists():
 net=Predictor()
 samples=[]
 for _,img in records('/concept/view/input/compressed',CompressedImage):
  ns=img.header.stamp.sec*10**9+img.header.stamp.nanosec
  bgr=cv2.imdecode(np.frombuffer(img.data,np.uint8),1)
  samples.append((ns,net.predict(bgr)))
 cache.write_bytes(pickle.dumps(samples))
data=pickle.loads(cache.read_bytes())
states=[(t,json.loads(msg.data)) for t,msg in records('/concept/vehicle_state',String)]
times=[t for t,d in states]
plans={v['capture_ns']:v for _,msg in records('/concept/decision',String) for v in [json.loads(msg.data)]}
settings=Settings(**next(iter(plans.values()))['settings'])
print('native',bool(NATIVE),len(data),'plans',len(plans),settings)
dur=[];outs=[];pr=cProfile.Profile()
for repeat in range(4):
 c=FieldCycle(settings)
 res=[]
 if repeat==3:pr.enable()
 for ns,frames in data:
  if ns not in plans:continue
  v=plans[ns];entry=int(v['issued_ns']-v['dt_ms']['planning']*1e6)
  i=bisect_right(times,entry)-1
  if i<0:continue
  t=time.perf_counter()
  d=c.step(ns,entry,states[i][1],*frames)
  elapsed=1000*(time.perf_counter()-t)
  if repeat in (1,2):dur.append(elapsed)
  if d.reason=='processing_fault':raise RuntimeError(c.fault)
  res.append([d.reason,d.speed,d.yaw])
 if repeat==3:pr.disable()
 outs.append(res)
print('p50 p95',np.percentile(dur,[50,95]),Counter(r[0] for r in res))
(folder/('native.json' if NATIVE else 'numpy.json')).write_text(json.dumps(res))
pstats.Stats(pr).strip_dirs().sort_stats('cumtime').print_stats(14)
