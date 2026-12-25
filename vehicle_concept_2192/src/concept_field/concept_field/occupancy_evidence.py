"""仿真专用。当前检测分数与地面重投影分别留痕，不能单靠丢框撤销旧目标。"""
import math
import numpy as np
from .consistency import motion_evidence

def evidence(box,a):
    if a is None or len(a)<3 or not np.isfinite(a).all():return 0.
    l,t,r,b=box
    cells=min(64.,min(44,r-l)*min(44,b-t)/25.)
    # 复用地面复核已有的整块相关性和未解释的前景惩罚。每张旧图都要纳入，
    # 不能特意挑出最像路面的两张。缺失亮度、遮挡和离地解释都提供反证。
    ll=a[:,10]-cells*(2.*a[:,5]+np.maximum(0.,a[:,0]-.55))
    if np.count_nonzero(ll>0)<2:return 0.
    # 多个比值共用一张当前图，沿用两视点相同的 1/2 相关系数假设。
    # 这是排序依据的启发式校正，不声称输出为经校准的概率。
    return float(max(0.,2.*ll.sum()/(len(ll)+1.)))

def check_track_start(obs,links,g,limits,reviews):
    if limits is None or not obs or len(links)==len(obs):return obs,links
    keep=[];updated={}
    cut=limits.new_track_min
    for i,o in enumerate(obs):
        if i in links:updated[len(keep)]=links[i]
        elif o.box and o.partial:
            from .fragment import ground
            check=ground(o,g)
            if check is not None:
                span,views=check
                a=motion_evidence(g,(*o.box[:3],min(o.box[3],357)))
                agreement=sum(c>.55 and err<20 for c,err in views)
                # 要求多次重投影一致，或近邻视点极强的地面对应且无明显前景。
                if a is not None and (agreement>=2 or (views[0][0]>.90 and views[0][1]<7. and a[0,5]<.05)) and a[0,10]>max(0.,math.log(o.score/max(1.e-8,1.-o.score))):
                    reviews.append((o.x,'ground_partial',o.score,o.y,o.raw_kind,o.box,a[0,10],span,views))
                    continue

        elif o.box and not o.partial and 0.<o.score<1.:
            data=motion_evidence(g,o.box)
            motion=evidence(o.box,data)
            if motion>0.:
                raw=math.log(o.score)-math.log1p(-o.score)
                adjusted=1./(1.+math.exp(min(100.,motion-raw)))
                if adjusted<cut:
                    reviews.append((round(o.x,3),'ground_at_creation',round(o.score,4),round(o.y,3),o.raw_kind,o.box,
                                    round(adjusted,5),round(motion,5),len(data)))
                    continue
        keep.append(o)
    return keep,updated
