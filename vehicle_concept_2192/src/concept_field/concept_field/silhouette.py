"""独立的近地小车轮廓证据。分类器分数保留原值，单个弱框没有建轨资格。"""
import cv2, numpy as np,math
from .perception import CX,CY,HEIGHT,FX,FY
from .objects27 import Track
class Hull:
    def __init__(self):
        self.last=[]
    def observe(self,img,det,v,w,dt,tracks):
        # 路面上的紧凑暗前景，必须跨帧且有检测器类别证据。色差按本帧亮度归一。
        grey=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)
        cut=.54*float(np.median(grey[250::6,160:480:4]))
        mask=cv2.morphologyEx((grey[176:]<cut).astype('uint8'),cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
        boxes=np.asarray(det['boxes']);labels=np.asarray(det['labels']);s=np.asarray(det['scores'])
        hints=boxes[((labels==3)|(labels==91))&(s>=.20)]
        c=math.cos(w*dt);sn=math.sin(w*dt)
        history=[]
        for x,y,size,n,e,age,box in self.last:
            dx=x-v*dt
            history.append((c*dx+sn*y,c*y-sn*dx,size,n,e,age+dt,box))
        new=[];evidence=[]
        for ll,tt,ww,hh,area in cv2.connectedComponentsWithStats(mask,8)[2][1:]:
            if area<23 or ww<7 or hh<5 or area<ww*hh*.22:continue
            l,t,r,b=map(int,[ll,tt+176,ll+ww,tt+176+hh])
            if b<=CY+7 or b>350 or l<=2 or r>=638:continue
            x=FY*HEIGHT/(b-CY);y=(CX-(l+r)*.5)*x/FX
            size=ww*x/FX
            if not(.42<size<1.58 and .19<hh*x/FY<.96 and .65<ww/hh<3.65):continue
            if abs(y)>7. or x<1.:continue
            hit=any(min(r,z)-max(l,a)>.35*ww and min(b,u)-max(t,h)>.26*hh for a,h,z,u in hints)
            def deviation(p):
                a,h,_,_,_,age,_=p
                return abs(a-x)/(.7+age*4+.011*x*x)+abs(y-h*x/max(.3,a))/(.38+age*2.)
            q=min(history,key=deviation,default=None)
            n=1;e=int(hit)
            if q and deviation(q)<1.45:
                n+=q[3];e+=q[4];history.remove(q)
            new.append((x,y,size,n,e,0.,(l,t,r,b)))
        self.last=new+[q for q in history if q[5]<.21]
        for x,y,size,n,e,age,box in self.last:
            if n<3 or e<2 or x>19 or age>.21:continue
            if any(abs(q.x-x)<max(1.,.025*x*x) and abs(q.y-y)<.7 for q in tracks):continue
            radius=max(.47,min(.74,.5*size))
            evidence.append(Track(x,y,radius,3,0.,hits=n,age=age,origin='contour',box=box,prior_radius=radius))
        return tuple(evidence)
