"""车身局部路面重建。x 朝前、y 向左。只接收当前相机图层和短时轮速/陀螺。"""
import numpy as np
import cv2, math
from .perception import Corridor, FX, FY, CX, CY, HEIGHT, BODY_W

# 远处纵向每一像素的跨度变大，不能把同一像素重复计成多次观测。
VR=np.array([346,334,320,306,294,282,270,261,253,246,239,233,228,223,219,216,
             213,210,207,205,203,201,199,198,197,196,195,194],dtype=np.int32)
Z=FY*HEIGHT/(VR-CY)
U=np.arange(640)
LAT=(CX-U[None,:])*Z[:,None]/FX
BASIS=np.column_stack([np.ones_like(Z),Z,.5*Z**2])
def _fit(y,w):
    # 覆盖有限时显式压低高阶项的影响，用迭代加权降低横漆和路面缺块的影响。
    base=w/(1.+(Z/6.8)**2)
    v=base
    for _ in range(3):
        m=BASIS.T*v
        coef=np.linalg.solve(m@BASIS+np.diag([.01,.065,1.7]),m@y)
        centre=BASIS@coef
        v=base/np.maximum(1.,abs(centre-y)/(.14+.025*Z))
    return coef,centre

class LocalRoad:
    def __init__(self):
        self.width=3.43
        self.past=None
        self.stats={}
        from .adjacent import Adjacent
        self.adjacent=Adjacent()

    def _old(self,t,speed,yaw):
        if self.past is None:return None
        t0,x,y=self.past
        dt=t-t0
        if not 0<dt<.35:return None
        a=dt*yaw; c=math.cos(a);s=math.sin(a)
        dx=x-speed*dt;dy=y-.5*speed*yaw*dt*dt
        return np.interp(Z,dx*c+dy*s,dy*c-dx*s)

    def get(self,t,road,lane,bgr,speed,yaw):
        p,why=self.current(t,road,lane,bgr,speed,yaw)
        return self.adjacent.fuse(p,why,self.stats,t,speed,yaw,Z,VR,lane,road,self.width,bgr)
    def current(self,t,road,lane,bgr,speed,yaw):
        if road.shape!=(360,640) or lane.shape!=(360,640):raise ValueError('camera_size')
        r=road[VR].astype(bool);l=lane[VR].astype(bool)
        self.stats={}
        # 实车的绿色路肩偶尔也被标成 road。仅当前方大片连续绿色且同帧存在
        # 颜色不同的沥青与分隔线时否决，水泥色偏或细小反光不作独立边界。
        if bgr is not None:
            g=bgr[300:358:3,268:392:3].astype(np.int16)
            inside=(g[:,:,1]-g[:,:,2]>12)&(g[:,:,1]-g[:,:,0]>6)
            if inside.mean()>.65:
                z=bgr[193:351:4,28:612:5].astype(np.int16)
                asphalt=(np.ptp(z,axis=2)<16)&(z[:,:,1]<174)&(z[:,:,1]>46)
                if asphalt.mean()>.065 and np.any(l):
                    self.stats=dict(near_green=float(inside.mean()))
                    self.past=None
                    return None,'verge_ahead'
        if not r[:5,292:368].any() or r[:5,300:360].mean()<.20:return None,'no_near_road'
        # 多个近截面同时只有一条窄缝时，禁止按历史车道全宽展开。
        inroad=r[:6] & (abs(LAT[:6])<.75)
        span=(inroad.sum(axis=1)*Z[:6]/FX)
        if np.count_nonzero(span<2*BODY_W+.04)>=5:
            return None,'narrow_passage'
        if not l[2:].any():return None,'no_lane_support'
        old=self._old(t,speed,yaw)
        # 一条通道在图像内可能被标线、暗缝、阴影和桶分成几块。
        # 以邻近截面的行驶区为种子，向两边找有标线支持的实际边缘。
        tip=np.maximum(0.,Z*.025)
        rows=[]
        bits=np.diff(np.pad(r.astype(np.int8),((0,0),(1,1))),axis=1)
        yy,xx=np.nonzero(bits)
        indices=np.searchsorted(yy,np.arange(len(Z)+1))
        yy,ll=np.nonzero(np.diff(np.pad(l.astype(np.int8),((0,0),(1,1))),axis=1))
        ids=np.searchsorted(yy,np.arange(len(Z)+1))
        d=self.width/2
        pred=0. if old is None else old[0]
        vel=0.;prev_depth=Z[0];missing=0;marks=0
        for j,z in enumerate(Z):
            dz=z-prev_depth
            y=pred+vel*dz
            if old is not None and abs(old[j]-y)<.64+.035*z:y=.42*old[j]+.58*y
            spans=xx[indices[j]:indices[j+1]]
            # 近截面优先寻找与车头相连的区域。弯中历史车道中心可能在视野外，或被障碍遮住。
            # 沿本地观测宽度逐步接回该中心，路缘检查继续使用原始标线。
            search=y if old is None else y-float(old[0])*math.exp(-(z-Z[0])/self.width)
            best=None
            for i in range(0,len(spans),2):
                a,b=int(spans[i]),int(spans[i+1])-1
                lo,hi=LAT[j,b],LAT[j,a];wid=hi-lo
                if wid<.24:continue
                gap=max(0.,lo-search,search-hi)
                if gap>(.68 if j<4 else 1.18)+.035*z:continue
                score=gap-.09*min(wid,self.width)+.15*abs(np.clip(search,lo,hi)-search)
                if best is None or score<best[0]:best=score,a,b,lo,hi
            if best is None:
                missing+=1
                if (j<=3 and missing>=2) or missing>=3:break
                continue
            missing=0
            _,a,b,lo,hi=best
            p=ll[ids[j]:ids[j+1]]
            lines=[]
            for k in range(0,len(p),2):
                if (p[k+1]-p[k])*z/FX<.60+.02*z:
                    lines.append((CX-.5*(int(p[k+1])+int(p[k])-1))*z/FX)
            # 真实边界通常连续。只把窄、纵向连贯的线纳入测距，不把图像裁剪边界当作标线。
            stretch=math.sqrt(1.+min(.8,vel*vel))
            half=d*stretch
            R,L=lo,hi
            rw,lw=(.42 if b<601 else 0.),(.42 if a>37 else 0.)
            rm=lm=False
            for side in (-1,1):
                edge=hi if side>0 else lo
                expected=y+side*half
                valid=[u for u in lines if abs(u-edge)<.24+.018*z or
                       (abs(u-expected)<.52+.025*z and (u-edge)*side>-.19 and (u-edge)*side<1.3)]
                if not valid:continue
                value=min(valid,key=lambda h:abs(h-edge)+.40*abs(h-expected))
                if side>0:L=value;lw=1.;lm=True
                else:R=value;rw=1.;rm=True
            if rm and lm and L-R<2.2:
                if abs(L-y-half)<abs(R-y+half):rw=0.;rm=False
                else:lw=0.;lm=False
            if L-R<2.30 or L-R>4.35*stretch:
                if not rm and not lm and max(rw,lw)>0.:
                    if abs(R-y+half)>abs(L-y-half):rw=0.
                    else:lw=0.
                elif rm!=lm:
                    if rm:lw=0.
                    else:rw=0.
            marks+=int(lm)+int(rm)
            total=rw+lw
            val=(rw*(R+half)+lw*(L-half))/max(.01,total) if total else y
            if total:
                adj=np.clip(val-y,-(.18+dz*.27),.18+dz*.27)
                weight=.84 if rm or lm else .53
                if dz>.03:vel=.65*vel+.35*max(-1.,min(1.,(y+adj*weight-pred)/dz))
                pred=y+weight*adj;prev_depth=z
            rows.append((j,R,L,rw,lw,rm,lm,val,total,stretch))
        if len(rows)<7 or rows[0][0]>2 or Z[rows[-1][0]]<1.82:return None,'road_too_short'
        if marks<2:return None,'no_lane_support'
        ind,R,L,rw,lw,rm,lm,val,w,s=np.asarray(rows).T
        idx=ind.astype(int)
        z=Z[idx]
        # 只有两侧都能看到标线才更新宽度。避免把弯道远方投影和缺口当成车道变宽。
        pair=(rm>0)&(lm>0)&((L-R)/s>2.72)&((L-R)/s<4.18)&(z<5.2)&(z>1.52)
        if pair.sum()>=3:self.width=.91*self.width+.09*float(np.median(((L-R)/s)[pair]))
        if (w>0).sum()<4:return None,'no_lane_support'
        y=np.zeros(len(Z));weight=np.zeros(len(Z))
        y[idx]=val;weight[idx]=w
        cf,mid=_fit(y,weight)
        # 抑制相邻帧间车道局部跳变。只有本帧得到至少两个标线观测才允许平滑。
        if old is not None:
            match=np.abs(old-mid)<(.42+.035*Z)
            mid=np.where(match,.60*mid+.40*old,mid)
        m=mid[idx]
        hw=.5*self.width*np.sqrt(1+np.clip(cf[1]+cf[2]*z,-.87,.87)**2)
        # 路面缺口与障碍独立处理。若同侧标线可信则保留该边界，不能靠回归将近处实线推走。
        left=m+hw;right=m-hw
        for side,observed,present,sign in ((left,L,lm,1),(right,R,rm,-1)):
            trust=(present>0)&(abs(observed-side)<.60+.035*z)
            side[trust]=.33*side[trust]+.67*observed[trust]
            # 近处只有一根实线时也检查车身余量。
            near=(present>0)&(z<2.2)&(observed*sign<.56)
            side[near]=observed[near]
        # 车头在 x=0.28，1.4m 处的弯道边线属于候选检查，不能当作已在轮下。
        near=(z<=1.64)
        shift=cf[1]*(z[near]-.28)+.5*cf[2]*(z[near]**2-.28**2)
        # 图像下缘可见的是前方约一米。左右实测线分别求车头处截距和外推误差。
        # 远端曲率不能把这一米的线转成轮下的斜线。缺证据或残差大时保留旧判定。
        margins=[];qualified=[]
        for side,seen,edge,sign in ((L,lm,left,1),(R,rm,right,-1)):
            margin=float(np.median((edge[near]-shift)*sign)-BODY_W)
            ii=(seen>0)&(z<2.18)
            if ii.sum()>=3:
                back=(side[ii]-cf[1]*(z[ii]-.28)-.5*cf[2]*(z[ii]**2-.28**2))*sign
                margin=min(margin,float(np.median(back)-BODY_W))
            precise=False
            if margin<.22 and ii.sum()>=5:
                k=(seen>0)&(z<3.45)
                x=z[k]-.28; y=side[k]*sign
                if len(x)>=10 and x[0]<.87 and x[-1]>2.74 and np.max(np.diff(x))<.56:
                    A=np.column_stack([np.ones_like(x),x,x*x])
                    P=np.linalg.pinv(A)
                    fit=P@y
                    residual=y-A@fit
                    sigma=np.sqrt((residual@residual)/(len(x)-3))
                    bound=max(.024,1.7*sigma*np.linalg.norm(P[0]))
                    local=fit[0]-BODY_W-bound
                    if sigma<.036 and max(abs(residual))<.072 and abs(fit[2])<.12 and abs(fit[1])<.70 and bound<.085:
                        margin=float(local);precise=True
            margins.append(margin);qualified.append(precise)
        margin=min(margins)
        self.stats=dict(marks=marks,depth=float(z[-1]),width=self.width,fit=cf.tolist(),margin=margin,history=old is not None,near_line=qualified)
        result=Corridor(z,right,left,rw>0,lw>0,.5*(right+left),marks,self.width,margin)
        if margin<.015:return result,'edge_under_body'
        self.past=t,z.copy(),result.axis.copy()
        return result,'ok'
