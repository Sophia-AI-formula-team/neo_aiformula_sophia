from inspect_run import *
import bisect
pt={x['capture_ns']:x for x in p}
S=sorted({x['wheel_source_ns']:(x['leftRpm']+x['rightRpm'])*math.pi*.127/60 for x in s if x['valid']}.items())
st,sv=zip(*S)
def vel(ns):return round(sv[max(0,bisect.bisect_right(st,ns)-1)],2)
def stat(arr):
 v=sorted(arr);return [round(v[int(len(v)*q)],2) for q in (.5,.9,.95,.99,0.99999)] if v else []
ranges=[];t0=None
for x in g:
 if x['mode']=='auto' and t0 is None:t0=x['t']
 if t0 and x['mode']!='auto':
  ranges.append((t0,x['t']));print('AUTO',fmt(t0),fmt(x['t']),x['reason']);t0=None
print('settings',C(str(d['settings'])for d in p).most_common(3));print('first output',o[:3])
for t0,t1 in ranges:
 t0*=1e9;t1*=1e9
 A=[x for x in a if t0<=x['received_ns']<=t1]
 D=[x for x in A if x['result']=='accepted']
 O=[x for x in o if t0<=x['stamp_ns']<=t1]
 print('range',fmt(t0),fmt(t1),len(A),C(x['result']for x in A),C(x.get('suppressed')for x in D),len(D)/((t1-t0)/1e9))
 print('positive',sum(x['speed_mps']>0 and not x.get('suppressed')for x in D),'zero',C(pt[x['capture_ns']]['reason']for x in D if not x['speed_mps']))
 print('latency ms, spacing, speed',stat([(x['received_ns']-x['capture_ns'])*1e-6 for x in A]),stat([(y['received_ns']-x['received_ns'])*1e-6 for x,y in zip(D,D[1:])]),stat([abs(v)for t,v in S if t0<=t<t1]))
 print('edges',C((x['why'],x['zero']) for x in O))
 print('zero intervals',[(fmt(x['stamp_ns']),round((y['stamp_ns']-x['stamp_ns'])*1e-6),x['why'],vel(x['stamp_ns']))for x,y in zip(O,O[1:]) if x['zero'] and (y['stamp_ns']-x['stamp_ns'])>100e6][:16])
 print('last edges',[(fmt(x['stamp_ns']),x['why'],x['zero'])for x in O[-4:]])
 print('last plans',C((pt[x['capture_ns']]['reason'],x.get('suppressed'))for x in A if x['received_ns']>=t1-3.5e9))
 print('last',D[-1])
print('travel',sum((t2-t)*v*1e-9 for (t,_),(t2,v) in zip(S,S[1:])if t2-t<=2e8),sum((t2-t)*abs(v)*1e-9 for (t,_),(t2,v) in zip(S,S[1:])if t2-t<=2e8))
print('map',len(l[-1]['sections']),len(l[-1]['trail']),l[-1]['distance'],l[-1]['x'],l[-1]['y'],l[-1]['yaw'])
