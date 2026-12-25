"""依据局部路面和当前目标轨迹进行提前选边，坐标向左为正。"""
import math
import numpy as np
from .perception import BODY_W

def steer(planner,p,seen,v,model):
    if not hasattr(p,'preference') or not getattr(p,'adjacent',False):return
    fit,width,_,audit=p.preference
    c,b,k=fit
    lo,hi=-width[0]+BODY_W+.20,width[1]-BODY_W-.20
    if hi-lo<1.:return

    options=[]
    for o in seen:
        if o.x<.65 or o.age>.45 or o.hits<2:continue
        x=o.x
        # 局部道路的切向。弯中行驶的邻车不应直接当成横穿。
        slope=b+k*x
        norm=math.hypot(1.,slope)
        at=(o.y-c-x*(b+.5*k*x))/norm
        if not lo-.35<=at<=hi+.35:continue
        drift=(o.vy-slope*o.vx)/norm if o.hits>=4 else 0.
        closing=max(1.2,v-min(0.,o.vx))
        eta=x/closing
        if eta>5. and v>=1.2:continue
        if abs(drift)<.16:drift=0.
        future=at+drift*min(eta,1.5)
        # 估计通过时间与横向占用。这里仅改变通过筛查后的得分。
        clearance=BODY_W+o.radius+.48+.24*min(abs(drift),1.)
        options.append((eta,x,at,future,clearance,o.kind))
    if not options:return
    options.sort()
    eta,x,at,anticipated,_,kind=options[0]
    # 同一时间需要通过的多个物体取区间并集，重复框不会造成双重代价。
    intervals=[(lo,hi)]
    for t,_,y,z,r,_ in options:
        if t>eta+1.25:break
        u=min(y,z)-r;w=max(y,z)+r
        intervals=[(f,g)for j,l in intervals for f,g in ((j,min(l,u)),(max(w,j),l))if g>f]
    if not intervals:return
    old=getattr(planner,'live_target',-c)
    q=max(intervals,key=lambda a:(a[1]-a[0])-.30*abs(.5*sum(a)-old))
    # 选留有余地的通路中心，容许先前建议被本帧相反侧的观测推翻。
    goal=.5*sum(q)
    # 让车留有再调整的余量，避免因为一个远处目标就走到路缘。
    goal=np.clip(goal,lo*.66,hi*.66)
    planner.live_target=goal
    influence=min(1.,max(0.,(5.-eta)*.75))*min(1.,(x+.5)/2)
    p.approach=(goal,influence)
    p.live=(float(x),float(at),float(anticipated),float(goal),float(influence),int(kind))
    audit['traffic']=p.live
    if hasattr(p,'time_target'):
        line,speed=p.time_target
        p.time_target=(line+influence*(goal-line),speed)
