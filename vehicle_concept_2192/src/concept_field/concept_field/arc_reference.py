"""部分可信的闭环地图。只有已看清两条通道并能在本帧复核时才应用远端参考。"""
import numpy as np
import math
from .road_memory import smooth,normal,unit,difference,magnitude
from .line_value import Preference
from .perception import BODY_W

def reference(center,widths,q,R):
    ds=magnitude(difference(center))
    step=ds.mean();count=len(ds)
    front=unit(difference(center))
    side=normal(front)
    k=smooth((side*difference(front)).sum(1)/np.maximum(.5*step,ds),2./step)
    # 在弧长 s 上优化相对中间线的横向偏移 d，左右镜像路面给相反的 d。
    # 长度增量约为 -k*d + 0.5*d'²。只对弯曲的变化和超过可实现转弯能力的部分加价。
    # 没有“内道”“左转”或赛道位置的输入。
    D=(np.roll(np.eye(count),-1,axis=0)-np.eye(count))/step
    L=D.T@D
    curv=-L+np.diag(k*k)
    excess=.5*R*R
    zeta=(.26*R)**2
    H=L+zeta*(L@L)+np.diag((1.-q)**2/np.maximum(1.,widths.mean(1))**2)
    rate=1./(np.linalg.norm(H,np.inf)+excess*np.linalg.norm(curv,np.inf)**2)
    # 已扣除车宽、测量误差。未观测路段不提供跨道空间。
    extent=np.maximum(0.,widths-BODY_W)*q[:,None]
    lo=-extent[:,0];hi=extent[:,1]
    a=1.;x=np.zeros(count);y=x.copy()
    for _ in range(440):
        v=k+curv@y
        g=H@y-k+excess*(curv.T@(v-np.clip(v,-1./R,1./R)))
        nx=np.clip(y-rate*g,lo,hi)
        b=.5*(1.+math.sqrt(1.+4.*a*a))
        y=nx+(a-1.)/b*(nx-x)
        x=nx;a=b
    return x,k,front,side

class LocalTrust(Preference):
    def build(self,a,R):
        if len(a)<20:
            self.fault='insufficient_observations'
            return
        R=float(np.median(self.turn_samples)) if self.turn_samples else R
        s=a[:,0]-a[0,0];self.length=s[-1]
        n=max(40,round(self.length/2.))
        self.grid=np.arange(n)*self.length/n
        c=a[:,1:3]-s[:,None]/self.length*(a[-1,1:3]-a[0,1:3])
        # 轮速里程只连接拓扑。缺少横断面的地方不提供车道宽度或驾驶建议。
        x=np.column_stack([np.interp(self.grid,s,col)for col in np.column_stack([c,a[:,4:]]).T])
        step=self.length/n
        center=smooth(x[:,:2],2.8/step)
        widths=smooth(x[:,2:4],3./step)
        quality=np.clip(smooth(x[:,4],3./step),0.,1.)
        valid=np.ones(n,bool)
        lost=[]
        # 在两个相邻实测截面互相看不到近端的区间，令地图置信度为零。
        # 用同一批观测宽度做相对尺度，保留其余已经闭合的路段。
        for i in np.flatnonzero(np.diff(s)>np.median(a[:,4:6])):
            lost.append([s[i],s[i+1]])
            valid&=~((self.grid>=s[i]-.5*step)&(self.grid<=s[i+1]+.5*step))
        decay=np.clip(smooth(valid.astype(float),np.median(widths)/step),0.,1.)
        quality*=valid*decay
        ref,k,t,b=reference(center,widths,quality,R)
        self.map=dict(center=center,line=ref,curvature=k,front=t,normal=b,quality=quality,
                      widths=widths,paired=valid,gaps=lost,radius=R)
        self.phase=0.;self.s0=self.s_at=self.arc

    def guide(self,p,view,halfwidth):
        original=self.proposal
        if original is not None:
            s,w,b=original
            # 当前匹配点处和轮速积分位置必须同时有被观测支持的截面。
            if not self.supported(s):
                self.proposal=None
                self.audit['alpha']=0.
                self.audit['unobserved']=True
        p=super().guide(p,view,halfwidth)
        if p is None or not hasattr(p,'preference') or self.map is None:return p
        fit,widths,target,audit=p.preference
        c,b,k=fit;z=np.arange(len(target))
        ahead=(self.phase+z*np.hypot(1.,b+.5*k*z))%self.length
        # 过缺口时回到此刻看得见的本车道，不让“原车道”引导车辆横穿马路回发车一侧。
        local=(1. if c<0 else -1.)*.5*widths[int(c<0)]
        if self.proposal:
            phase,w,_=self.proposal
            trust=np.interp(ahead,self.grid,self.map['quality'],period=self.length)
            for low,high in self.map['gaps']:
                trust[(ahead>low)&(ahead<high)]=0.
            weight=np.minimum(w,trust)
            dest=np.interp(ahead,self.grid,self.map['line'],period=self.length)
            target=local+weight*(dest-local)
            audit['alpha']=float(weight[0])
        else:target=np.full_like(z,local)
        audit.update(goal4_m=float(target[4]),shift_m=float(target[4]-local),local_m=float(local))
        p.preference=fit,widths,target,audit
        return p
    def supported(self,s):
        return all(not a<s<b for a,b in self.map['gaps'])
