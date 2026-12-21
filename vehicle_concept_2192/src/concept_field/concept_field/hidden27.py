"""相机只剩半个框时，沿最后几次完整观测推算可能占用。所有坐标随当前车姿更新。"""
import numpy as np
import math
from .perception import BODY_R, BODY_W, BODY_F, CX, CY, FX, FY, HEIGHT

def cropped(o):
    # 本功能只处理镜头裁切。画面中央的正常漏帧由原跟踪器处理。
    # 若当前物体的最近完整观测没有裁切，再按本拍车姿检查投影的左右端和地面接触点。
    if o.partial or o.x<=0.:return True
    u=CX-FX*o.y/o.x
    half=FX*o.radius/o.x
    return u-half<=0. or u+half>=640. or CY+FY*HEIGHT/o.x>=360.

def estimate(o):
    # 这条分支不会创立任何目标。只有已确认且运动能被历史测量解释时才有第二种预测。
    hist=getattr(o,'long_obs',())
    if len(hist)<5 or not o.strong or o.parked or hist[-1][0]<=0. or not cropped(o):
        return ()
    age=hist[-1][0]
    data=np.asarray([a for a in hist if a[0]-age<=1.25])
    if len(data)<5 or data[0,0]-age<.4:return ()
    t=data[:,0]-age
    # 以末次未裁切帧为原点拟合直线。沿视线的定距误差通常大过横向误差。
    z=data[:,1:3]
    w=1./np.square(data[:,5]+data[:,6])
    mu=np.average(t,weights=w)
    moment=(w*(t-mu))@(t-mu)
    if moment<1.e-6:return ()
    center=w@z/w.sum()
    velocity=-(w*(t-mu))@(z-center)/moment
    anchor=center+velocity*mu
    residual=z-anchor+t[:,None]*velocity
    noise=math.sqrt((w@(residual[:,1]**2)+1.)/moment)
    # 检验静止模型是否仍足以解释横移。相机边缘框心跳动不用于拟合。
    if abs(velocity[1])<=2.*noise or not np.isfinite(velocity).all():return ()
    return age,*anchor,*velocity

def sweep(cue,x,y,h,t,radius):
    """停车预案上，每一时刻比较整车和目标可能在途中停下的连续位置，取最近间隙。"""
    age,ax,ay,vx,vy=cue
    c,s=np.cos(h),np.sin(h)
    dx=ax-x;dy=ay-y
    along=c*dx+s*dy;across=c*dy-s*dx
    horizon=age+t
    u=(c*vx+s*vy)*horizon;w=(c*vy-s*vx)*horizon
    length=np.maximum(u*u+w*w,1.e-10)
    def dist(a,b):
        return np.hypot(np.maximum(0.,np.maximum(-BODY_R-a,a-BODY_F)),np.maximum(0.,np.abs(b)-BODY_W))
    gap=np.minimum(dist(along,across),dist(along+u,across+w))
    for px in (-BODY_R,BODY_F):
        for py in (-BODY_W,BODY_W):
            r=np.clip(((px-along)*u+(py-across)*w)/length,0.,1.)
            gap=np.minimum(gap,np.hypot(along+r*u-px,across+r*w-py))
    # 穿过矩形但不经过角点的线段也算相交。
    a=np.where(abs(u)<1.e-10,1.e-10,u)
    b=np.where(abs(w)<1.e-10,1.e-10,w)
    lo=(-BODY_R-along)/a;hi=(BODY_F-along)/a
    low=(-BODY_W-across)/b;high=(BODY_W-across)/b
    entry=np.maximum(0.,np.maximum(np.minimum(lo,hi),np.minimum(low,high)))
    leave=np.minimum(1.,np.minimum(np.maximum(lo,hi),np.maximum(low,high)))
    gap[entry<=leave]=0.
    # 步间到最近采样时刻的相对位移上界。原始制动检查同时保留。
    move=np.hypot(np.diff(x,axis=1),np.diff(y,axis=1))
    move+=math.hypot(BODY_R,BODY_W)*np.abs(np.diff(h,axis=1))+math.hypot(vx,vy)*np.diff(t,axis=1)
    return np.min(np.minimum(gap[:,:-1],gap[:,1:])-.5*move,axis=1)-radius
