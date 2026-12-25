"""车载侧的动作输入。感知与规划的未来推演独立于离线裁判。"""
from .path_value import features
from .perception import BODY_F,BODY_R,BODY_W
import numpy as np

def envelope(paths,seen,m):
    x,y,h,t=(paths[k]for k in ('x','y','h','t'))
    n=len(x)
    # 同一组未来车姿下的时间偏移。可观测运动延续、停止、反向三种外推都给学习器，
    # 不在这里指定哪一种会发生。每条路线同时标出最接近车头和车尾的两个时刻。
    topo=np.r_[np.array([1.,0.,-1.]),np.array([.76,1.24])]
    low=np.full((len(topo),n),2.5)
    loose=np.full_like(low,2.5)
    timings=np.zeros_like(low)
    aligned=np.zeros_like(low)
    c=np.cos(h);s=np.sin(h);i=np.arange(n)
    factors=topo[:,None,None]
    for ob in seen:
        if ob.x<-BODY_R-ob.radius or ob.x>x.max()+2.5+ob.radius:continue
        # 速度和位置由相机、轮速与陀螺共同估计。对远时距作饱和处理，不延伸到无意义的位置。
        dx=ob.x-x+min(0.,ob.vx)*np.minimum(t,2.)
        dy=ob.y-y+np.clip(factors*ob.vy*t,-3.,3.)
        a=c*dx+s*dy;b=c*dy-s*dx
        dd=np.hypot(np.maximum(0.,np.maximum(a-BODY_F,-BODY_R-a)),np.maximum(0.,np.abs(b)-BODY_W))-ob.radius
        k=dd.argmin(axis=2)
        row=np.arange(len(topo))[:,None]
        distances=dd[row,i,k];use=distances<low
        timings=np.where(use,t[i,k],timings)
        aligned=np.where(use,b[row,i,k],aligned)
        low=np.minimum(low,distances)
        mask=a<=0.
        loose=np.minimum(loose,np.where(mask,dd,3.).min(axis=2))
    return np.column_stack([low.T,loose.T,timings.T,aligned.T])

def values(prior,d,p,seen,model,age,net,complete=False):
    f=features(prior,d,p,seen,model,age,128)
    if not complete and not f[0,66]:return f,None
    # 闭环旧网络仅作特征；速度、道路余量、实测时滞等均按该帧重新预测。
    z=np.clip((f-net.net['mean'])/net.net['std'],-6.,6.)
    a=net.evaluate(z,net.net)[:,0]
    b=net.evaluate(z,net.alternative)[:,0]
    y=net.evaluate(np.clip((f-net.empty['mean'])/net.empty['std'],-6.,6.),net.empty)[:,0]
    base=np.stack([a,b,y,prior],1)
    crit=np.column_stack([f,envelope(d,seen,model),
        (base-base.mean(0))/(base.std(0)+.1)])
    return f,crit
