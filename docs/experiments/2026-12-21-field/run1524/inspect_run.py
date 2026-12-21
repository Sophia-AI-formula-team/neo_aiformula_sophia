import json,datetime,math,glob,collections,statistics
def fmt(t):return datetime.datetime.fromtimestamp(t if t<1e12 else t/1e9).strftime('%H:%M:%S.%f')[:12]
g=[];p=[];s=[];o=[];a=[];l=[];b=[];ev=collections.Counter()
for row in open(glob.glob('*jsonl')[0]):
 try:t,k,d=json.loads(row)
 except:break
 ev[k]+=1
 if k=='dispatch':a+=d
 if k in ['button','service']:b.append([fmt(t),d])
 if k=='state':s.append(d)
 if k=='gate':g.append(d)
 if k=='plan':p.append(d)
 if k=='software_output':o.append(d)
 if k=='lap_map':l.append(d)
C=collections.Counter
if __name__=='__main__':
 print(ev,fmt(t));print(b[-15:]);print(o[-1]);print(C((r['mode'],r['reason'])for r in g));print(C(x['reason']for x in s));print(C((x['kind'],x['result'])for x in a));print(p[-1].keys())
 prev=None
 for x in g:
  if x['mode']!=prev:print(fmt(x['t']),x['mode'],x['reason'],round(x['linear_mps'],1),x.get('state_error',{}));prev=x['mode']
 print(C(x['stage'] for x in l));print(max(x['distance'] for x in l));print([x for x in s if x['reason']=='unsupported_can_rpm_range'][-1:])
