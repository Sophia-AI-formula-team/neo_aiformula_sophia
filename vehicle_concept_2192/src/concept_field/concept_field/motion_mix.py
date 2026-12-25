"""根据运动历史估计未来侧移。运行时只读取车体坐标、由轮速与陀螺回推的历史和当前的轨迹估计。"""
import math,json
from pathlib import Path
import numpy as np

def vector(o):
    hist=getattr(o,'long_obs',())
    if len(hist)<5 or o.parked or o.cross or not o.strong or o.age>0.:
        return None
    a=np.asarray(hist[-43:],dtype=np.float64)
    if a[0,0]-a[-1,0]<.35:return None
    # 以当前目标位置的径向和切向为轴，镜像对称。不读取类别、绝对时刻、场次标识或原图。
    t,x,y,u,w,rad,tan=a.T
    norm=math.hypot(o.x,o.y)
    c=o.x/max(norm,.01);s=o.y/max(norm,.01)
    sign=math.copysign(1.,s)
    dx=x-o.x;dy=y-o.y
    dr=c*dx+s*dy;dt=sign*(c*dy-s*dx)
    lag=t-t[-1]
    # 偏离射线方向的运动更可信。用同一深度测量建立多个长短不同的运动预测供离线比较。
    A=np.stack([dr,dt,sign*dy],1)
    m0=sign*o.vy
    z=[min(15.,norm),abs(s),t[-1],min(4.,t[0]),o.vx,m0,sign*o.acc,float(o.partial),
        dr[-1],dt[-1],abs(m0),o.transverse]
    hypotheses=[0.,m0]
    for horizon in [.55,1.30,2.60,4.20]:
        k=np.searchsorted(-lag,-horizon)
        h=A[k:];v=lag[k:]
        n=len(v)
        q=v.mean()-v
        slope=q@h/max(.01,q@q)
        err=h-h.mean(0)-q[:,None]*slope
        spread=np.sqrt(np.mean(err**2,0))
        z.extend([v[0],n,*slope,*spread,*np.ptp(h,axis=0)])
        if horizon in (1.30,2.60):hypotheses.append(slope[2])
    return np.array(z),np.clip(hypotheses,-1.4,1.4)*sign


class MotionModel:
    """四种侧向速度估计的凸组合。模型只改变未来横移预测，不改跟踪器的量测和关联。"""
    def __init__(self,payload):
        self.mean=np.asarray(payload['mean'])
        self.scale=np.asarray(payload['scale'])
        self.layers=[(np.asarray(w),np.asarray(b)) for w,b in payload['layers']]
        assert self.mean.shape==self.scale.shape==(56,) and np.all(self.scale>0.)
        assert self.layers[-1][1].shape==(4,)

    def estimate(self,x,options):
        z=np.clip((x-self.mean)/self.scale,-5.,5.)
        for w,b in self.layers[:-1]:
            z=np.maximum(0.,z@w+b)
        w,b=self.layers[-1]
        z=z@w+b
        e=np.exp(z-np.max(z,axis=-1,keepdims=True))
        return np.sum(options*e,axis=-1)/np.sum(e,axis=-1)

    def forecast(self,o):
        from dataclasses import replace
        # 当前有完整框时继续使用直接的时序三维估计。只在被裁切、方位退化时才需要学习的替代估计。
        if not o.partial:return o
        f=vector(o)
        if f is None:return o
        vy=float(self.estimate(*f))
        if not math.isfinite(vy):return o
        from .motion27 import stationary_center
        # 折返的前后两段斜率可能相互抵消。用整段实测位置对同一三维点的残差来约束学习权重。
        # 残差达到现有静止估计器的上限时，保留最近的侧面运动预测。
        _,uncertainty=stationary_center(o.long_obs,o.radius)
        if not o.side_points:return o
        # 只在完整框与可见侧边的观测时段有交集时融合。侧边已由一整段新数据支持时，
        # 历史静态模型不能否决刚开始的横穿。交叠按两个窗口的时长计算，和车型、类别、路段无关。
        t0=o.side_points[0][0];t1=o.side_points[-1][0]
        if t0<=t1 or o.long_obs[-1][0]>=t0:return o
        overlap=(t0-max(t1,o.long_obs[-1][0]))/(t0-t1)
        stationary=(1.-uncertainty**2)*overlap
        return replace(o,vy=stationary*vy+(1.-stationary)*o.vy)


def read_model():
    return MotionModel(json.loads(Path(__file__).with_name('motion_mix.json').read_bytes()))
