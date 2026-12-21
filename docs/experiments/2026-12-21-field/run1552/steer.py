from fast import *
T=int(ranges[2][0])+1
for d in a:
 if T+1<=d['received_ns']*1e-9<T+2:
  x=pt[d['capture_ns']]
  tr=x['tracking']
  print(fmt(d['received_ns']),x['reason'],'v,w_obs,v,w_req',[round(y,3) for y in (x['observed']+x['requested'])],'fit',[round(y,3)for y in tr['observed_road']['fit']],'smooth',tr.get('smooth'),'avoid',tr.get('avoid'))
import glob,json
for line in open(glob.glob('*jsonl')[0]):
 if '"lap_map"' not in line[:50]:continue
 t,k,d=json.loads(line)
 if d.get('sections'):
  print('first section',fmt(d['capture_ns']),d['distance'],d['sections'][0],len(d['sections']))
  break
print('range seconds',sum(u-t for t,u in ranges))
for n in range(10):
 P=[pt[d['capture_ns']] for d in a if any(t<=d['received_ns']*1e-9<u for t,u in ranges) and d['capture_ns'] in pt and len(pt[d['capture_ns']]['objects'])==n]
 if P:print('objects',n,len(P),'planning',stat([x['dt_ms']['planning'] for x in P]),'request',stat([x['dt_ms']['request'] for x in P]))
