import glob,json,datetime,collections,math,statistics
p=[];g=[];a={};road=[];state=[]
for l in open(glob.glob('*.jsonl')[0]):
 t,k,d=json.loads(l)
 if k=='plan':
  p.append(d)
  r=(d.get('tracking') or {}).get('observed_road') or {}
  if r.get('adjacent') and 'fit'in r:road.append((d['capture_ns'],r))
 if k=='gate':g.append(d)
 if k=='state' and d.get('valid'):state.append([d['wheel_source_ns'],(d['leftRpm']+d['rightRpm'])*.5*2*math.pi*.127/60,d['gyro_source_ns'],d['gyro']])
 if k=='dispatch':
  for e in d:
   if e['kind']=='vision':a[e['capture_ns']]=e
def fmt(t):return datetime.datetime.fromtimestamp(t).strftime('%H:%M:%S.%f')[:12]
def stats(v):
 if not v:return []
 v=sorted(v);return [round(v[int(len(v)*q)],2) for q in [.5,.95]]
print(len(p),len(a),len(state),len(road),road[0][1]['adjacent'],road[0][1]['fit'])
ranges=[];lo=None
for x in g:
 if x['mode']=='auto' and lo is None:lo=x['t']
 if x['mode']!='auto' and lo is not None:
  ranges.append((lo,x['t']));lo=None
def report(v,dur):
 if not v:return
 print(len(v),round(len(v)/dur,2),'Hz',collections.Counter(u['reason'] for u in v).most_common(5), 'positive',sum(u['requested'][0]>0 for u in v),'late',sum(u['dt_ms']['request']>260 for u in v))
 print({k:stats([u['dt_ms'][k] for u in v]) for k in v[0]['dt_ms']})
 print('ok >170',sum(u['reason']=='ok' and u['dt_ms']['request']>170 for u in v),'gate',stats([(a[u['capture_ns']]['received_ns']-u['issued_ns'])/1e6 for u in v if u['capture_ns'] in a]),'result',collections.Counter(a[u['capture_ns']]['result'] for u in v if u['capture_ns'] in a))
for x,y in ranges:
 print(fmt(x),fmt(y))
 if y-x>.5:report([u for u in p if x<=u['issued_ns']/1e9<y],y-x)
allauto=[u for u in p if any(x<=u['issued_ns']/1e9<y for x,y in ranges)]
print('all');report(allauto,sum(y-x for x,y in ranges))
print('late');report([u for u in allauto if u['reason']=='camera_expired'],1)
print('ok');report([u for u in allauto if u['reason']=='ok'],1)
print('backend',collections.Counter(u['geometry_backend'] for u in p))
