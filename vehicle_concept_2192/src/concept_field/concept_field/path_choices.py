"""可行轨迹特征。空间占用针对整车，在任一时刻与最后观测的相对位置进行比较，不输入目标类别。"""
import numpy as np
from .perception import BODY_R,BODY_F,BODY_W
from .path_value import features,Value

def summary(raw,d,prior,base):
    # 只依赖车载观测与当前物理参数。所有截面单位均为米或秒。
    n=len(raw)
    norm=np.clip((raw-base.net['mean'])/base.net['std'],-6.,6.)
    y0=base.evaluate(norm,base.net)[:,0]
    y1=base.evaluate(norm,base.alternative)[:,0]
    ye=base.evaluate(np.clip((raw-base.empty['mean'])/base.empty['std'],-6.,6.),base.empty)[:,0]
    def central(z):
        return np.clip((z-z.mean())/(z.std()+.17),-3.,3.)
    # 路径在实测位置上经过、按目前速度外推、提早或稍晚到达时的最近距离。
    # 观察不到第二物体时，第二列对最小距离没有贡献。
    common=raw[:,66:102].reshape(n,2,18)
    tail=raw[:,110:128].reshape(n,2,9)
    def reduce(a):
        return np.where(common[:,:,0]>0,a,3.).min(axis=1)
    stationary=reduce(tail[:,:,5])
    linear=reduce(tail[:,:,8])
    timing=reduce(np.minimum(tail[:,:,3],tail[:,:,4]))
    clearance=reduce(common[:,:,10])
    uncertainty=reduce(tail[:,:,2])
    # 车尾驶离时刻。已观测到的直线运动若中途停步/减速，可能使原有空隙消失。
    x,y,t,h=(d[k]for k in ('x','y','t','h'))
    post=np.full(n,3.);atrest=np.full(n,3.)
    c,s=np.cos(h),np.sin(h)
    for a in (0,1):
        if not common[0,a,0]:continue
        _,xx,yy,rr,age,vx,vy=common[0,a,:7]
        # 检查运动方向刚好反转的极端情形。仅提供给网络，不硬删动作。
        dx=xx-x+min(vx,0.)*np.minimum(2.25,t)
        alt=yy-y-vy*np.minimum(1.4,t)
        along=dx*c+alt*s; lat=alt*c-dx*s
        gap=np.hypot(np.maximum(0.,np.maximum(-BODY_R-along,along-BODY_F)),np.maximum(0.,np.abs(lat)-BODY_W))
        post=np.minimum(post,gap.min(axis=1)-rr)
        # 纵向对齐时，如果目标停在先前可见的位置，对车尾还有多少余量。
        idx=np.argmin(abs(x-xx-BODY_R),axis=1)
        atrest=np.minimum(atrest,abs(y[np.arange(n),idx]-yy)-rr-BODY_W)
    scaled=d['pace']/raw[:,4]
    dist=np.minimum(d['edge'],d['gap'])
    coarse=np.minimum(stationary,np.minimum(linear,clearance))
    clip=lambda z:np.clip(z,-.65,1.15)
    span=np.stack((central(y0),central(y1),central(ye),central(prior),
           scaled,np.minimum(.9,d['edge']),np.minimum(1.,d['gap']),np.minimum(.6,dist),
           clip(stationary),clip(timing),clip(post),clip(atrest),clip(coarse),clip(uncertainty),
           -raw[:,11],-raw[:,13],-abs(raw[:,0]), raw[:,0],-abs(raw[:,9]),
           -np.abs(raw[:,107]),-np.abs(raw[:,108]),raw[:,3]*np.minimum(.5,dist)),axis=1)
    return span

def context(raw,span):
    # 透视远端容易有多个检测框。读两处相对运动和整组候选的净空分布。
    j=np.array([4,5,6,7,8,14,15,23,24,25,26,27,28,52,53,54,55,56,57,58,59,63,
        66,67,68,69,70,71,72,73,74,80,84,85,86,87,88,89,90,91,92,98,102,103,104])
    return np.r_[raw[0,j],span[:,4:].mean(0),span[:,4:].std(0),span[:,4:].max(0),len(raw)]
