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
