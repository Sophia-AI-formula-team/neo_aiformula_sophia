import pickle,statistics,collections,math,datetime
C=collections.Counter
def fmt(t):return datetime.datetime.fromtimestamp(t if t<1e12 else t/1e9).strftime('%H:%M:%S.%f')[:12]
g,p,s,o,a,l,ranges=pickle.load(open('quick','rb'))
import bisect
pt={x['capture_ns']:x for x in p}
S=sorted({x['wheel_source_ns']:(x['leftRpm']+x['rightRpm'])*math.pi*.127/60 for x in s if x['valid']}.items())
st,sv=zip(*S)
def vel(ns):return round(sv[max(0,bisect.bisect_right(st,ns)-1)],2)
def stat(arr):
 v=sorted(arr);return [round(v[int(len(v)*q)],2) for q in (.5,.9,.95,.99,0.99999)] if v else []
