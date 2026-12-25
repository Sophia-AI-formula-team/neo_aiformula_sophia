"""用相机还看得见的一条竖边估计画面边缘的横移。

被图像裁掉的框中心会随车靠近而漂移。把靠近光轴的可见边缘投影到地面，
在当前车体系拟合短时侧向运动。框下沿也被裁掉时不能使用这份量测。
"""
import math
from . import motion27
from .perception import CX,FX

def observe(obs):
    l,t,r,b=obs.box
    if b>=351 or l<=CX<=r:return ()
    visible=r if r<CX else l
    near=(CX-visible)*obs.x/FX
    return (motion27.current(obs.x,near),)

def posterior(points,prior_rate=0.):
    """在同一车体系联合估计前后位置和左右速度。框底像素误差沿视线同时改变 x 和 y。"""
    import numpy as np
    age,x,y,u,b,sv,sp=np.asarray(points,dtype=float).T
    # 侧边的可见边界带有形变。两维共用相同的深度扰动。
    along=np.hypot(sv,.09)
    across=np.sqrt(sp*sp+.022**2+(.35*age*age)**2)
    # 先拟合可沿行驶方向缓慢运动的目标。再询问额外的横移能否解释剩余投影误差。
    dx=np.r_[u/along,-b/across]
    dy=np.r_[b/along,u/across]
    t=np.tile(-age,2)
    A=np.column_stack([dx,dy,dx*t])
    z=dx*np.tile(x,2)+dy*np.tile(y,2)
    h=t*dy
    Q=np.diag([1.e-9,1.e-9,1./.4**2])
    w=np.ones_like(h)
    W=A.T
    for retry in (0,1):
        g=np.linalg.solve(W@A+Q,W@np.column_stack([z,h]))
        err=z-A@g[:,0];phi=h-A@g[:,1]
        prec=1./.85**2
        q=prec+float((h*w)@phi)
        slope=float((h*w)@err)/q
        if retry:break
        # 投影偶尔跳动时，两种运动假说用同一批经降权的量测。
        raw=err-slope*phi
        w=1./np.maximum(1.,np.abs(raw)/2.5)
        W=A.T*w
    ll=.5*(slope*slope*q-math.log(q/prec))
    prob=1./(1.+math.exp(-max(-40.,min(40.,ll))))
    # 若原有运动已经可以解释画面，不因“确实在移动”就把先前轨迹改掉。
    # 复用相同投影矩阵，分别同静止、同原有侧速比较一次。
    innovation=(slope*q-(q-prec)*prior_rate)/q
    change=.5*(innovation*innovation*q-math.log(q/prec))
    return float(g[1,0]-prob*slope*g[1,1]),float(prob*slope),float(min(ll,change))

def estimate(points,y,vy,radius):
    if len(points)<3 or points[0][0]<.18:return y,vy
    side=math.copysign(1.,y)
    if any(q*side<0. for _,_,q,*_ in points):return y,vy
    inner,v,evidence=posterior(points,vy)
    # 在等先验下，只有边际似然比超过 19:1 才改写旧的运动方向。
    # 这里比较的是整组边缘运动对静止假设的证据，不是检测器的分类分数。
    if evidence<math.log(.95/.05) or side*v>=0.:return y,vy
    # 拟合条件仅用于更靠近车体的预测。没有证据时保留原轨迹。
    yy=side*min(side*y,side*inner+radius)
    return yy,side*max(-1.4,min(side*vy,side*v))
