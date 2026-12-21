exec(open('diagnose.py').read().split('print(len(p)')[0])
import bisect
from collections import deque
def stream(x,y):
 v=sorted(dict((q[x],q[y]) for q in state).items())
 return [i[0] for i in v],[i[1] for i in v]
wt,wv=stream(0,1);gt,gv=stream(2,3)
x=y=h=dist=arc=missing=0.; trail=[];sects=[]
i=j=r=0;last=wt[0];ranges=[]
ts=[]
for t,v in zip(wt,wv):
 dt=(t-last)*1e-9;last=t
 while j+1<len(gt) and gt[j+1]<=t:j+=1
 while i+1<len(g) and g[i+1]['t']*1e9<=t:i+=1
 if dt>.2 or abs(t-gt[j])>150000000:
  missing+=dt;continue
 ds=v*dt;da=gv[j]*dt
 x+=ds*math.cos(h+da/2);y+=ds*math.sin(h+da/2);h+=da;dist+=abs(ds)
 if not trail or math.hypot(trail[-1][0]-x,trail[-1][1]-y)>.12:
  trail.append([x,y,int(g[i]['mode']=='auto')]);ts.append(fmt(t/1e9))
 while r<len(road) and road[r][0]<=t:
  stamp,o=road[r];r+=1
  adj=o['adjacent']
  if t-stamp>100000000 or adj['age']>.35 or adj['observed_m']<=2:continue
  c,b,_=o['fit'];a=h+math.atan(b);cx=x-c*math.sin(h);cy=y+c*math.cos(h)
  if sects and dist-arc<.12:continue
  ww=[max(0,w-.38-adj['radius']-.12*age) for w,age in zip(adj['width'],adj['edge_age'])]
  sects.append([cx,cy,-math.sin(a),math.cos(a),*ww,int(dist-arc<1.25)]);arc=dist
print('distance',dist,x,y,h,missing,'n',len(trail),len(sects),'maxspeed',max(wv),'periods',ts[::max(1,len(ts)//8)])
view=dict(x=x,y=y,yaw=h,distance=dist,version=0,stage='collect',gaps=sum(a[-1]==0 for a in sects),trail=trail,sections=sects,reference=[],near=[],objects=[],pace=[],match=None)
json.dump(view,open('actual.json','w'))
