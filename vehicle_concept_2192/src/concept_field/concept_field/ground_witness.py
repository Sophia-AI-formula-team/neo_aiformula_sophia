"""车越靠近，原来被投影到地上的一点会变大。只用实际出现过的框和后续视差复核占用。"""
import math
import numpy as np
from .perception import FX,FY,CX,CY,HEIGHT

def projected(o):
    if not o.box or o.partial or o.blind_cross or o.cross or o.interval or o.x<=0.:
        return None
    l,t,r,b=o.box
    if b<=CY:return None
    k=FY*HEIGHT/((b-CY)*o.x)
    u=CX-FX*o.y/o.x
    p=CY+FY*HEIGHT/o.x
    half=.5*k*(r-l)
    a=tuple(map(round,[u-half,p-k*(b-t),u+half,p]))
    return a if 0<a[0]<a[2]<640 and CY<a[1]<a[3]<360 else None

def witness(o,g,others):
    """若静止假设、未被遮挡以及不同视点的平面解释都成立，累计这段证据的里程跨度。"""
    box=projected(o)
    if box is None or g.im is None or not g.refs or len(o.long_obs)<3:
        return 0.,0.,()
    # 同一区域有现时目标就不能以地面证据解释整块图像。
    for p in others:
        if not p.box or p.age>0.:continue
        l,t,r,b=p.box
        if min(r,box[2])>max(l,box[0]) and min(b,box[3])>max(t,box[1]):
            return 0.,0.,()
    a=np.asarray(o.long_obs)
    t,x,y,c,s,sr,st=a.T
    dx=x-o.x;dy=y-o.y
    # 以测量本身的径向深度、切向像素精度检验“同一个地面点”。没有移动证据仍须图像证实。
    error=((c*dx+s*dy)/sr)**2+((c*dy-s*dx)/st)**2
    n=max(1,2*len(a)-2)
    # 卡方分布的保守上界。动过、不能重新投影或缺少纹理都保留障碍。
    if error.sum()>n+2.*math.sqrt(n*math.log(20.))+2.*math.log(20.):return 0.,0.,()
    _,support=g.bound(box,o.radius,o.x,o.peak)
    if not support:return 0.,0.,()
    # 没有新视差时重复看同一幅图不能累计证据，横穿过镜头的物体也不能靠里程计清除。
    travel=min(g.history,key=lambda r:abs(r[1]-o.age))[0]
    return travel,support,box
