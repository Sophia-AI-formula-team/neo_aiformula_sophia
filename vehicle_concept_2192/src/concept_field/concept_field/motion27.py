"""局部移动物体估计。相机斜看弯道时，框底误差主要沿视线，不能直接解释成横向穿行。"""
import math
import numpy as np

def push(samples,dt,v,w,keep=1.65):
    if not samples:return ()
    a=w*dt;c=math.cos(a);s=math.sin(a)
    dx=v*dt if abs(a)<.0001 else v*s/w
    dy=v*dt*a*.5 if abs(a)<.0001 else v*(1-c)/w
    return tuple((t+dt,c*(x-dx)+s*(y-dy),c*(y-dy)-s*(x-dx),c*u+s*b,c*b-s*u,sv,sp)
                 for t,x,y,u,b,sv,sp in samples if t+dt<=keep)

def current(x,y):
    norm=math.hypot(x,y)
    # 框底一像素的纵向不确定度约与距离平方成正比。横向射线约束更可靠。
    return (0.,x,y,x/norm,y/norm,.075+.009*x*x,.024+.0055*x)

def estimate(history):
    rows=np.asarray(history)
    t,x,y,u,b,sv,sp=rows.T
    if len(t)<5 or t[0]<.30:return None
    # 用所有历史观测在当前车身系中的视线、距离同时拟合。常数项为位置，一次项为速度。
    # 把二阶项收向零，抑制几帧框底跳动拟出很大的虚假加速度。
    v=np.column_stack([np.ones_like(t),-t,.5*t*t])
    first=np.concatenate([v*u[:,None],v*b[:,None]],axis=1)
    second=np.concatenate([-v*b[:,None],v*u[:,None]],axis=1)
    matrix=np.vstack([first/sv[:,None],second/sp[:,None]])
    z=np.r_[(x*u+y*b)/sv,(y*u-x*b)/sp]
    a=np.diag([.00001,4.,14.,.00001,2.,6.])
    w=matrix.T
    out=np.linalg.solve(w@matrix+a,w@z)
    r=abs(matrix@out-z)
    if np.max(r)>2.2:
        w=w/np.maximum(1.,r/2.2)
        out=np.linalg.solve(w@matrix+a,w@z)
    px,vx,ax,py,vy,ay=out
    # 同一条历史既检验匀速/加速，又检验静止。采用高斯边缘似然，额外的速度和加速度自由度
    # 要能解释相应的投影残差才有权重。遮挡时不拿漏检当静止证据。不会按标签直接抹掉速度。
    pos=matrix[:,[0,3]]
    static=np.linalg.solve(pos.T@pos+np.eye(2)*1.e-7,pos.T@z)
    new=matrix@out-z
    old=pos@static-z
    w0=1./np.maximum(1.,abs(new)/2.2)
    full=matrix.T*w0@matrix+a
    mini=pos.T*w0@pos+np.eye(2)*.00001
    # 正规矩阵均为正定。比值反映充分激励后可解释的维度。
    log_volume=np.linalg.slogdet(full)[1]-np.linalg.slogdet(mini)[1]-math.log(4.*14.*2.*6.)
    log_odds=.5*(w0@(old**2-new**2)-out@a@out-log_volume)
    mobile=1./(1.+math.exp(-min(45.,max(-45.,log_odds))))
    vx*=mobile;vy*=mobile;ay*=mobile
    px+=(1.-mobile)*(static[0]-px)
    py+=(1.-mobile)*(static[1]-py)
    if abs(px-x[-1])>.5+sv[-1] or abs(py-y[-1])>.29+abs(b[-1])*sv[-1]:return None
    return tuple(float(k) for k in (px,np.clip(vx,-.8,.8),py,np.clip(vy,-1.4,1.4),np.clip(ay,-.52,.52)))


def stationary_center(history,radius):
    # 框底常落在底座较近的一侧。多视点同时估计中心位置和沿视线的未知脚点偏移。
    # 视差不足时后验保留原始距离，位置相同的多帧不会虚构额外纵深。
    t,x,y,c,s,sv,sp=np.asarray(history).T
    sv=np.hypot(sv,.04*t);sp=np.hypot(sp,.017*t)
    line=np.column_stack([c,s,-np.ones_like(c)])/sv[:,None]
    ray=np.column_stack([-s,c,np.zeros_like(c)])/sp[:,None]
    A=np.vstack([line,ray])
    b=np.r_[(c*x+s*y)/sv,(c*y-s*x)/sp]
    reg=np.diag([1.e-7,1.e-7,1./max(.03,radius*.7)**2])
    fit=np.linalg.solve(A.T@A+reg,A.T@b)
    W=A.T/np.maximum(1.,abs(A@fit-b)/1.6)
    z=np.linalg.solve(W@A+reg,W@b)
    return z[:2],float(min(1.,np.sqrt(np.mean((A@z-b)**2))/2.))

def stationary(history):
    t,x,y,u,b,sv,sp=np.asarray(history).T
    if t[0]<.60:return False
    mid=len(t)//2
    # 同一地标的深度有系统误差。由中位数求位置，从前后半段比较横移和视角。
    dx=np.median(x[mid:])-np.median(x[:mid])
    dy=np.median(y[mid:])-np.median(y[:mid])
    spread=np.median(np.abs(y-np.median(y)))
    axis=dy*u[-1]-dx*b[-1]
    return bool(abs(dx)<.52 and abs(dy)<.125 and abs(axis)<.18 and spread<.11 and abs(y[-1]-np.median(y))<.24)
