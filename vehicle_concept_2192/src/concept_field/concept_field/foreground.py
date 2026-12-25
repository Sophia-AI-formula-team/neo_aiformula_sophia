"""近场地面被突然遮挡的独立观测。只读 RGB 与轮速/陀螺，不接收检测框和置信度。"""
import numpy as np,math,cv2
from .perception import HEIGHT,FX,FY,CX,CY
from .support import PLANES

class Change:
    # 稀疏采样足以区分近场宽物体与短小噪声。上边沿对应地平线。
    scale=4
    top=round(CY)
    size=(640//scale,(360-top)//scale)
    proj=np.array([[scale,0.,1.],[0.,scale,top+1],[0.,0.,1.]])
    def __init__(self):
        self.history=[]
    def measure(self,img,v,w,dt):
        if img is None or dt<=0 or dt>.30:
            self.history=[]
            if img is None:return []
        a=w*dt
        c,s=math.cos(a),math.sin(a)
        dx=v*dt if abs(a)<1.e-6 else v*s/w;dy=v*dt*a*.5 if abs(a)<1.e-6 else v*(1.-c)/w
        step=np.array([[c,-s,dx],[s,c,dy],[0.,0.,1.]])
        ref=[(m@step,p)for m,p in self.history]
        self.history=[(np.eye(3),img),*ref[:1]]
        if len(ref)<2:return []
        a,b=self.size
        current=img[self.top+1:self.top+1+b*self.scale:self.scale,1::self.scale]
        H,Q=PLANES[0]
        prior=[]
        # 如果曾经看到过这块路面，逆投影到两个过去时间。无纹理不被当作竖立证据。
        for m,p in ref:
            z=cv2.warpPerspective(p,H@m@Q@self.proj,(a,b),flags=cv2.WARP_INVERSE_MAP|cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
            prior.append(z)
        x,y=prior
        def error(p,q):
            bb,gg,rr=cv2.split(cv2.absdiff(p,q))
            return cv2.max(bb,cv2.max(gg,rr))
        # 历史本来就不一致的区域不给新遮挡证据。随当时画面的曝光与纹理估计噪声。
        shift=cv2.min(error(current,x),error(current,y))
        e=cv2.subtract(shift,error(x,y))
        mu,sd=cv2.meanStdDev(e)
        floor=max(24.,float(mu[0,0])+3.*float(sd[0,0]))
        if float(cv2.minMaxLoc(e)[1])<=floor:return []
        mask=cv2.threshold(e,floor,255,cv2.THRESH_BINARY)[1]
        n,labels,boxes,_=cv2.connectedComponentsWithStats(mask,8)
        out=[]
        for l,t,u,h,area in boxes[1:]:
            # 由连续遮挡下沿反投影，检查实际的遮挡面积与尺度，不能由线宽的量化误差生成实体。
            col=(l+.5*u)*self.scale
            bottom=min(359,self.top+(t+h)*self.scale);depth=FY*HEIGHT/max(1.,bottom-CY)
            if depth>3. or h*self.scale*depth/FY<.42 or u*self.scale*depth/FX<.12 or area<.4*u*h:continue
            box=(int(l*self.scale),int(self.top+t*self.scale),int((l+u)*self.scale),int(bottom))
            out.append((float(depth),float((CX-col)*depth/FX),float(.5*u*self.scale*depth/FX),box))
        return out

class Occlusion:
    """与类别跟踪独立。只把车身近场内突然消失的一块可见地面交给同一套轨迹检查。"""
    def __init__(self):
        self.sensor=Change()
        self.last=()

    def update(self,img,v,w,dt,tracks):
        from .perception import BODY_W,BODY_R
        from .objects27 import Track
        new=self.sensor.measure(img,v,w,dt)
        history=[]
        if dt>0 and dt<=.30:
            a=w*dt;c=math.cos(a);s=math.sin(a)
            for o in self.last:
                x=c*(o.x-v*dt)+s*(o.y-.5*v*w*dt*dt)
                y=c*(o.y-.5*v*w*dt*dt)-s*(o.x-v*dt)
                if o.age+dt<=.75 and x>-BODY_R-o.radius:
                    history.append((x,y,o.radius,o.box,o.age+dt))
        # 中轴投影两侧的车体宽度。匿名遮挡仅补充观察不足的车前，不根据任何种类放大到整条车道。
        occupied=[]
        for x,y,r,box,age in [*(q+(0.,) for q in new),*history]:
            radius=max(.30,r)
            if not age and abs(y)>BODY_W+radius:continue
            # 若已有足够大的独立测量覆盖同一位置，则不用同一遮挡生成第二个目标。
            if any(math.hypot(q.x-x,q.y-y)<=q.radius+radius and q.radius>=r for q in (*tracks,*occupied)):continue
            occupied.append(Track(x,y,radius,0,0.,age=age,origin='occlusion',box=box,prior_radius=radius))
        self.last=tuple(occupied)
        return self.last
