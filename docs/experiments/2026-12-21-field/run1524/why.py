from fast import *
for T,U in ranges:
 counts=C();intervals=[];prox=[]
 for q,j in zip(o,o[1:]):
  t=q['stamp_ns']
  if not (T*1e9<=t<=U*1e9 and q['why']=='waiting_fresh_auto' and q['zero']):continue
  prev=next(d for d in reversed(a)if d['received_ns']<=t and d['result']=='accepted')
  nex=next(d for d in a if d['received_ns']>prev['received_ns'])
  gg=min(g,key=lambda x:abs(x['t']-t/1e9))
  age=(t-prev['capture_ns'])/1e6
  rec=(t-prev['received_ns'])/1e6
  dt=pt[nex['capture_ns']]['dt_ms']
  error=gg.get('state_error') or {}
  off=(t-error.get('received_ns',0))/1e6
  cause='image_age' if age>=300 else 'reject' if nex['result']=='expired_image' and nex['received_ns']<=t else 'other'
  counts[cause]+=1
  intervals.append((j['stamp_ns']-t)/1e6)
  data=[dt[k] or 0 for k in ['input','inference','codec','planning','request']]
  prox.append(data)
  print(fmt(t),cause,round(age,1),round(rec,1),round((nex['received_ns']-t)/1e6,1),nex['result'], *[round(r)for r in data],round(off,1),gg['state_fresh'])
 print(counts,stat(intervals),sum(intervals),'next',list(map(stat,zip(*prox))))
print('signed motion')
for i in range(0,46):
 t=st[0]+i*1e10;seg=[(k,v)for k,v in S if t<=k<t+1e10];ds=[(y-x)*u/1e9 for (x,w),(y,u) in zip(seg,seg[1:]) if y-x<2e8]
 if sum(map(abs,ds))>1:print(fmt(t),round(sum(ds),1),round(sum(map(abs,ds)),1),round(min(v for x,v in seg),1),round(max(v for x,v in seg),1))
