"""Paired timing model, not a hardware output test.
Use log exposure/inference arrivals, compute times from each Jetson pass.
Queue newest only. Do not synthesize extra vision frames between recordings.
"""
import glob,json,collections
from pathlib import Path
P={}
for line in open(glob.glob('*152551*jsonl')[0]):
 t,k,x=json.loads(line)
 if k=='plan':P[x['capture_ns']]=x
 if k=='lap_map':last=x
print('map',[(k,last[k])for k in ('stage','distance','x','y','yaw','version','match')])
def run(name,extra):
 queue=[];stats=collections.Counter();ds=[]
 def evaluate(rows):
  if not rows:return
  clock=0;i=0;end=None
  while i<len(rows):
   clock=max(clock,rows[i][0])
   while i+1<len(rows) and rows[i+1][0]<=clock:i+=1;stats['dropped']+=1
   ready,stamp,cost,speed=rows[i]
   receipt=clock+cost+1.
   ds.append(receipt-stamp)
   if end is not None:
    stats['positive_pairs']+=1
    if receipt>end:stats['deadline_misses']+=1
   end=None
   if receipt-stamp>260:stats['late']+=1
   elif speed>0:end=min(stamp+300.,receipt+250.)
   clock=receipt+extra
   i+=1
 for ns,reason,v,w,ms,*_ in json.load(open('test/'+name+'.json')):
  p=P[ns];m=p['dt_ms']
  stamp=ns/1e6;ready=p['issued_ns']/1e6-m['planning']-m['codec']
  if queue and stamp-queue[-1][1]>300:evaluate(queue);queue=[]
  queue.append((ready,stamp,ms,v))
 evaluate(queue)
 print(name,'overhead',extra,stats,'p95',round(sorted(ds)[int(.95*len(ds))],1))
for extra in (2,6,10):
 for name in ['baseline','updated','installed']:run(name,extra)
