import math,glob,datetime,json,collections,statistics,bisect
def fmt(t):return datetime.datetime.fromtimestamp(t*1e-9).strftime('%H:%M:%S.%f')[:12]
P=[];st={};r={};seq=[];events=collections.Counter()
for row in open(glob.glob('*.jsonl')[0]):
 t,k,d=json.loads(row);events[k]+=1
 if k=='plan':P.append(d)
 if k=='state' and d.get('valid'):
  st[d['wheel_source_ns']]=(d['leftRpm']+d['rightRpm'])*math.pi*.127/60
  r[d['gyro_source_ns']]=d['gyro']
print(events)
print('phase',collections.Counter((x['settings']['first'],x['settings']['flying'],(x.get('tracking') or {}).get('phase_cap'))for x in P))
print('reasons',collections.Counter(x['reason'] for x in P));print('missing',P[0]['seq'],P[-1]['seq'],len(P))
print('road',collections.Counter(tuple(sorted(((x['tracking'] or {}).get('observed_road')or {}).keys()))for x in P).most_common(4))
times=sorted(st);gts=sorted(r);z=0;poses=[];x=y=h=s=missing=0;last=times[0]
for t in times:
 dt=(t-last)*1e-9;last=t
 while z+1<len(gts) and gts[z+1]<=t:z+=1
 if dt>.2 or abs(t-gts[z])>150000000:missing+=dt
 else:
  ds=st[t]*dt;da=r[gts[z]]*dt
  x+=ds*math.cos(h+da/2);y+=ds*math.sin(h+da/2);h+=da;s+=abs(ds)
 poses.append((x,y,h,s,missing))
def pose(t):return poses[min(len(poses)-1,bisect.bisect_left(times,t))]
def pp(t):return [fmt(t)]+[round(v,2) for v in pose(t)]
print('bounds',pp(times[0]),pp(times[-1]))
def usable(d):
 o=(d['tracking'] or {}).get('observed_road')or {};a=o.get('adjacent')
 return bool(a and a['age']<=.35 and 'fit'in o and a['observed_m']>2.)
def sec(d):
 o=d['tracking']['observed_road'];a=o['adjacent'];c,b,_=o['fit'];w=statistics.mean(a['width']);q=1-(a['radius']+.5*max(a['edge_age']))/w
 t=d['capture_ns'];x,y,h,s,m=pose(t)
 return (t,x-c*math.sin(h),y+c*math.cos(h),h+math.atan(b),s,w,q)
S=[sec(d)for d in P if usable(d)]
s0=next(v for v in S if v[4]>=v[5] and v[6]>.5)
print('origin if retained',pp(s0[0]),s0[1:])
def offset(v):
 t,x,y,h,s,w,q=v;_,x0,y0,h0,*_=s0;dx=x-x0;dy=y-y0
 return (dx*math.cos(h0)+dy*math.sin(h0),dy*math.cos(h0)-dx*math.sin(h0),math.degrees(math.remainder(h-h0,math.tau)),w)
for a,b in zip(S,S[1:]):
 if b[4]-s0[4]>60 and offset(a)[0]<0<=offset(b)[0]:print('cross',pp(a[0]),pp(b[0]),offset(a),offset(b))
near=sorted([a for a in S if a[4]-s0[4]>60],key=lambda a:math.hypot(*offset(a)[:2]))
print('near',[(pp(a[0]),[round(v,2) for v in offset(a)])for a in near[:3]])
print('long gaps',[(round(b[4]-a[4],2),fmt(a[0]),fmt(b[0]))for a,b in sorted(zip(S,S[1:]),key=lambda p:p[0][4]-p[1][4])[:6]])
for i in range(0,500,25):
 w=[t for t,v in zip(times,poses) if i<=v[3]<i+25]
 if not w:continue
 U=[a for a in S if i<=a[4]<i+25]
 print('bin',i,pp(w[0]),'road',len(U))
reset={'camera_expired','state_unavailable','processing_fault','sample_gap','geometry_unverified','image_blank','invalid_order','bad_motion','invalid_request'}
def inspect(lo,hi):
 rows=[x for x in P if lo<=pose(x['capture_ns'])[3]<=hi]
 cut=[x['capture_ns'] for x in rows if x['reason'] in reset]
 edges=[rows[0]['capture_ns']]+cut+[rows[-1]['capture_ns']]
 runs=[(pose(b)[3]-pose(a)[3],abs(pose(b)[2]-pose(a)[2]),fmt(a),fmt(b))for a,b in zip(edges,edges[1:])]
 print('range',lo,hi,len(rows),'reset',collections.Counter(x['reason'] for x in rows if x['reason'] in reset),'longest distance',max(runs),'yaw',max(runs,key=lambda v:v[1]),'usable',sum(usable(x) for x in rows))
inspect(0,500)
cross=next(b for a,b in zip(S,S[1:]) if b[4]-s0[4]>60 and offset(a)[0]<0<=offset(b)[0])
inspect(s0[4],cross[4])
loop=[d for d in P if s0[0]<=d['capture_ns']<=cross[0]]
print('loop',len(loop),collections.Counter((d['tracking'] or {}).get('phase_cap') for d in loop),[(fmt(d['capture_ns']),d['reason']) for d in loop if d['reason'] in reset][-3:])
gap=[d for d in loop if 120<pose(d['capture_ns'])[3]<180]
print('gap',len(gap),collections.Counter(d['reason'] for d in gap),sum('fit' in ((d['tracking'] or {}).get('observed_road') or {}) for d in gap))
samples=[];old_t=0
for d in P:
 t=d['capture_ns'];v=d['observed'];obs=(d['tracking'] or {}).get('observed_road') or {}
 samples.append([t,v,d['reason'],{k:obs[k] for k in ('adjacent','fit') if k in obs},list(pose(t))])
json.dump(samples,open('closure/sample.json','w'))
print('gap approach',[(fmt(d['capture_ns']),d['reason'],usable(d))for d in loop[-11:]])
