"""两圈概念验证。输入只有相机局部截面、轮速、角速度和控制器自己的试车参数。"""
import math
import numpy as np

def wrap(a):
    return (a+math.pi)%(2*math.pi)-math.pi

def smooth(x,sigma,axis=0):
    # 等弧长周期信号。单位是采样格，用频域高斯卷积保留首尾的一阶连续性。
    f=np.fft.rfftfreq(len(x))
    q=np.exp(-.5*(2*np.pi*f*sigma)**2)
    return np.fft.irfft(np.fft.rfft(x,axis=axis)*q.reshape((-1,)+(1,)*(x.ndim-1)),n=len(x),axis=axis)

def magnitude(p):
    return np.linalg.norm(p,axis=-1)

def difference(p):
    return .5*(np.roll(p,-1,axis=0)-np.roll(p,1,axis=0))

def unit(v):
    return v/np.maximum(magnitude(v),1.e-8)[:,None]

def normal(v):
    return np.stack([-v[:,1],v[:,0]],axis=1)

def direction(h):
    return np.array([math.cos(h),math.sin(h)])

def rotate(z,h):
    c=math.cos(h);s=math.sin(h)
    return z@np.array([[c,s],[-s,c]])

def line(center,right,left,quality,turn_radius):
    """弧长与弯曲的二阶近似，只生成参考曲线。其外缘与占用须在当前画面重查。"""
    count=len(center)
    front=unit(difference(center))
    side=normal(front)
    ds=magnitude(difference(center))
    step=ds.mean()
    k=(difference(front)*side).sum(1)/np.maximum(.5*step,ds)
    k=smooth(k,2./step)
    # 近似距离项 -κe + (e')²/2，曲率 κ+e''+κ²e。控制储备按名义转弯半径折算成等效路程。
    eye=np.eye(count);D=(np.roll(eye,-1,axis=0)-eye)/step
    G=-(D.T@D)+np.diag(k*k)
    gain=(turn_radius*.5)**2
    H=D.T@D+gain*(G.T@G)+np.diag((1.-quality)*.1+.0025)
    target=k-gain*G.T@k
    # 把车身与投影的不确定度都留在地图里。地图从不用于放宽即时识别边界。
    lo=-np.maximum(0.,right)*quality
    hi= np.maximum(0.,left)*quality
    d=np.zeros(count);y=d.copy();a=1.
    rate=1./np.max(np.sum(np.abs(H),axis=1))
    for _ in range(130):
        candidate=np.clip(y-rate*(H@y-target),lo,hi)
        b=.5*(1.+math.sqrt(1.+4.*a*a))
        y=candidate+(a-1.)/b*(candidate-d)
        d=candidate;a=b
    return d,k,front,side

class Orbit:
    """按车身观测建立一条可丢弃的路线先验。驶回自建起始截面后才开放查询。"""
    def __init__(self,enabled=True):
        self.enabled=enabled
        self.xy=np.zeros(2)
        self.yaw=0.
        self.history=[]
        self.origin=None
        self.previous=None
        self.distance=0.
        self.arc=0.
        self.map=None
        self.proposal=None
        self.audit={}
        self.last_t=None
        self.first_side=None
        self.close_t=None
        self.fault=None
        self.weight=0.

    def push(self,t,v,r,view,footprint,turn_radius):
        if self.last_t is None:self.last_t=t
        dt=t-self.last_t
        self.last_t=t;self.proposal=None
        if dt<0. or dt>.30:
            self.fault='gap'
        if self.fault:
            self.audit=dict(stage='off',reason=self.fault)
            return
        ds=dt*v;da=dt*r
        self.distance+=ds
        self.xy+=ds*direction(self.yaw+.5*da)
        self.yaw+=da
        side=direction(self.yaw+math.pi/2)
        adj=view.get('adjacent')
        usable=adj and adj['age']<=.35 and 'fit'in view and adj['observed_m']>2.
        if usable:
            c,b,k=map(float,view['fit'])
            heading=self.yaw+math.atan(b)
            w=np.asarray(adj['width'])
            err=max(.0,float(adj['radius']))
            e=c/math.hypot(1.,b)
            uncertainty=err+np.asarray(adj['edge_age'])*.12
            width=w-uncertainty-footprint
            q=max(0.,1.-(err+.5*max(adj['edge_age']))/w.mean())
        else:
            e=self.previous if self.previous is not None else 0.
        # 将车辆走过的弧长换算到分隔线。过弯时内道与外道的里程天然不同。
        change=ds-.5*(e+(self.previous if self.previous is not None else e))*da
        self.arc+=max(0.,change)
        self.previous=e
        self.audit=dict(stage='collect'if self.map is None else 'matched',distance=self.distance,arc=self.arc,
                        valid=bool(usable),xy=self.xy.tolist(),heading=self.yaw,alpha=0.,closed=self.close_t)
        if not usable:
            self.weight=0.
            return
        center=self.xy+c*side
        if self.map is None:
            if self.history and self.arc-self.history[-1][0]<.12:return
            self.history.append([self.arc,*center,heading,*width,q])
            if self.first_side is None:self.first_side=-np.sign(c)
            # 起点几米后的首个完整、可识别截面作路标。检测与当前车道无关。
            if self.origin is None and self.distance>=w.mean() and q>.5:
                self.origin=len(self.history)-1
                self.crossing=None
            if self.origin is None:return
            s0,x0,y0,h0,*_=self.history[self.origin]
            dif=center-[x0,y0]
            along=dif@direction(h0)
            across=dif@direction(h0+math.pi/2)
            previous=self.crossing
            self.crossing=along
            aligned=abs(wrap(heading-h0))<math.atan2(w.mean(),2.*w.mean())
            if (previous is not None and previous<0.<=along and abs(heading-h0)>math.pi
                and aligned and abs(across)<w.mean() and self.arc-s0>4.*turn_radius):
                self.build(np.asarray(self.history[self.origin:]),turn_radius)
                if self.map is not None:
                    self.close_t=t
                    self.audit.update(stage='close',closed=t,loop=self.length,misalignment=float(np.linalg.norm(dif)),
                                      heading_error=float(wrap(heading-h0)))
            return
        last=self.map
        # 只在轮速积分和上一次匹配允许的局部弧段中找相同截面。局部几何不符时自动回退。
        prior=(self.phase+self.arc-self.s_at)%self.length
        rel=(self.grid-prior+self.length/2)%self.length-self.length/2
        here=last['center']-center
        tang=last['front']
        yaw_err=wrap(np.arctan2(tang[:,1],tang[:,0])-heading)
        noise=max(.25,err)+.01*max(0.,self.arc-self.s0)
        step=w.mean()
        cost=(np.sum(here*here,axis=1)+np.square(yaw_err*2.*step))/noise**2+(rel/step)**2
        ix=int(np.argmin(cost))
        self.phase=(prior+np.clip(rel[ix],-abs(change),abs(change))*(1.-math.exp(-ds/step)))%self.length
        self.s_at=self.arc
        spatial=math.sqrt(float(np.sum(here[ix]**2)))
        match=math.exp(-.5*(spatial/step)**2-.5*(yaw_err[ix]*2.)**2)
        wgt=match*q*last['quality'][ix]
        self.weight=wgt+(self.weight-wgt)*math.exp(-max(ds,0.)/step)
        self.audit.update(matched_m=self.phase,residual=spatial,tangent_error=float(yaw_err[ix]),match=match,
                          target=float(last['line'][ix]),alpha=float(min(wgt,self.weight))if self.enabled else 0.)
        self.proposal=(self.phase,min(wgt,self.weight),b) if self.enabled else None

    def build(self,a,R):
        if len(a)<20 or np.max(np.diff(a[:,0]))>np.median(a[:,4:6])*2:
            self.fault='disconnected'
            return
        s=a[:,0]-a[0,0];self.length=s[-1]
        n=max(40,round(self.length/2.))
        self.grid=np.arange(n)*self.length/n
        c=a[:,1:3]-s[:,None]/self.length*(a[-1,1:3]-a[0,1:3])
        x=np.column_stack([np.interp(self.grid,s,col)for col in np.column_stack([c,a[:,4:]]).T])
        step=self.length/n
        center=smooth(x[:,:2],2.8/step)
        widths=smooth(x[:,2:4],3./step)
        quality=np.clip(smooth(x[:,4],3./step),0.,1.)
        ref,k,t,b=line(center,widths[:,0],widths[:,1],quality,R)
        self.map=dict(center=center,line=ref,curvature=k,front=t,normal=b,quality=quality,widths=widths)
        self.phase=0.;self.s0=self.s_at=self.arc

    def guide(self,p,view,halfwidth):
        # 本地截面是真正的边界。这里只能提供一条供神经网络比较的采样参考。
        if p is None or not getattr(p,'adjacent',False) or not self.proposal:return p
        s,w,b=self.proposal
        c,b,k=view['fit']
        z=p.x
        offset=np.interp(s+z*math.hypot(1.,b),self.grid,self.map['line'],period=self.length)
        target=c+b*z+.5*k*z*z+offset*np.sqrt(1.+(b+k*z)**2)
        valid=p.left-p.right>2.*halfwidth
        target=np.clip(target,p.right+halfwidth,p.left-halfwidth)
        self.audit['shift_m']=float(w*np.interp(4.,z,target-p.axis))
        p.axis=np.where(valid,(1.-w)*p.axis+w*target,p.axis)
        return p

class Road:
    """只挂到模拟器的 C 控制器。两臂都会建图，只在第二圈改变采样参考线。"""
    def __init__(self,local,profile,cap,enabled):
        self.local=local;self.profile=profile;self.cap=cap
        self.memory=Orbit(enabled);self.stats={}
    def get(self,t,road,lane,bgr,speed,yaw):
        p,why=self.local.get(t,road,lane,bgr,speed,yaw)
        self.stats=self.local.stats
        m=self.profile
        # 由试车得到的整车速度和同油门下转向响应换算。车令上限与单圈对照一致。
        speed_max=self.cap*float(m.gain[0])
        turn_max=min(.332,.105*self.cap)*float(m.gain[1])
        radius=speed_max/max(.01,turn_max)
        from .perception import BODY_W
        self.memory.push(t,speed,yaw,self.stats,BODY_W,radius)
        if why=='ok':
            p=self.memory.guide(p,self.stats,BODY_W)
        return p,why
