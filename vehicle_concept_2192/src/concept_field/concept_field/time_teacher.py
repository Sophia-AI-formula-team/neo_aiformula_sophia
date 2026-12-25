"""首圈闭合以后才调用。横移向左为正。仅依赖车上观测、当圈响应和上限。"""
import numpy as np, time
from scipy.optimize import minimize
from .track_budget import Survey
from .line_value import RouteValue
from .perception import BODY_W
from .road_memory import smooth
from pathlib import Path
import json
def solve(m,profile,cap=1.60):
    tick=time.perf_counter()
    c,n,q=map(lambda k:np.asarray(m[k],float),('center','normal','quality'))
    w=np.asarray(m['common'])
    # 已减过车身和视觉误差，再按当圈跟线误差留出空间。缺口只用于连接，不能引导驾驶。
    limit=np.maximum(0.,w-m['reserve'])*q
    N=len(q);ds=float(np.mean(np.linalg.norm(np.roll(c,-1,axis=0)-c,axis=1)))
    vmax=min(cap*profile["ref_gain"][0],3.40*profile["gain"][0]);tau=profile['tau'][0]
    _,ty,rm,_,_,_,rp=profile['steering_fit']
    rp=max(.01,rp);rm=max(.01,-rm)
    # 用局部弧长上的曲率一阶变化估计稳态需求和转向滞后所需提前量。
    # 再由精确折线弧长、偏航变化和纵向可达性复评每个解。
    k=np.asarray(m['curvature'])
    b=ty*vmax/(2*ds)
    def yaw(x):
        v=k+(np.roll(x,1)-2*x+np.roll(x,-1))/ds**2+k*k*x
        return vmax*(v+b*(np.roll(v,-1)-np.roll(v,1)))
    def cost(x):
        pts=c+n*x[:,None];diff=np.roll(pts,-1,axis=0)-pts
        norm=np.maximum(.01,np.linalg.norm(diff,axis=1))
        unit=diff/norm[:,None];gl=((np.roll(unit,1,axis=0)-unit)*n).sum(1)
        req=yaw(x);ratio=np.where(req>=0,1/rp,-1/rm)
        # 近似行驶时间，平滑 max(1, |r|/r_lim) 使阈值附近的导数连续。
        excess=req*ratio-1.
        smoothmax=np.sqrt(excess**2+.022**2)
        loss=.5*ds*np.sum(excess+smoothmax)
        deriv=.5*ds*ratio*(1+excess/smoothmax)*vmax
        a=deriv+b*(np.roll(deriv,1)-np.roll(deriv,-1))
        g=gl+(np.roll(a,1)-2*a+np.roll(a,-1))/ds**2+k*k*a
        return (norm.sum()+loss)/vmax,g/vmax
    def evaluate(x):
        pts=c+n*x[:,None]
        seg=np.roll(pts,-1,axis=0)-pts;L=np.linalg.norm(seg,axis=1)
        angle=np.arctan2(seg[:,1],seg[:,0]);delta=angle-np.roll(angle,1)
        curv=np.arctan2(np.sin(delta),np.cos(delta))/(.5*(L+np.roll(L,1)))
        turn=curv+ty*vmax*(np.roll(curv,-1)-np.roll(curv,1))/(L+np.roll(L,1))
        speed=np.minimum(vmax,np.where(turn>=0,rp,rm)/np.maximum(.0001,abs(turn)))
        # 整圈首尾相连。前向按一阶驱动最短节段时间，后向按实测保守归零减速度。
        for _ in range(N):
            out=vmax-(vmax-speed)*np.exp(-L/(tau*vmax))
            slow=np.sqrt(np.roll(speed,-1)**2+2*profile['brake']*L)
            new=np.minimum(speed,np.minimum(np.roll(out,1),slow))
            change=np.max(speed-new)
            speed=new
            if change<1.e-7:break
        sec=np.sum(2*L/(speed+np.roll(speed,-1)))
        return dict(line=x,pace=speed,k=curv,length=float(L.sum()),time=float(sec))
    original=evaluate(np.array(m['line']))
    start=np.clip(smooth(original['line'],ty*vmax/ds),-limit,limit)
    res=minimize(cost,start,jac=True,bounds=list(zip(-limit,limit)),method='L-BFGS-B',options={'maxiter':125,'maxcor':6,'ftol':1.e-8})
    opt=evaluate(res.x)
    best=min([opt,original],key=lambda a:a['time'])
    return dict(**best,seed_time=original['time'],seed_length=original['length'],iterations=res.nit,converged=bool(res.success),
                used_new=best is opt,vmax=vmax,turn_limits=[-rm,rp],yaw_tau=ty,drive_tau=tau,brake=profile['brake'],solve_ms=1000*(time.perf_counter()-tick))

def sample(grid,L,plan,phase,fit,width,alpha,quality,gaps,dist):
    c,b,k=fit
    s=(phase+dist*np.sqrt(1.+(b+.5*k*dist)**2))%L
    trust=np.minimum(np.interp(s,grid,quality,period=L),alpha)
    for a,z in gaps:trust[(s>a)&(s<z)]=0.
    # 只把地图当成参考。无支持的位置退回当下这条车道。
    # 低置信度时保持所处的横向位置，在分界线两侧连续。只有目标改变，路缘不动。
    local=np.clip(-c/np.hypot(1.,b),-.5*width[0],.5*width[1])
    line=np.interp(s,grid,plan['line'],period=L)
    goal=local+trust*(line-local)
    pace=np.interp(s,grid,plan['pace'],period=L)
    return goal,pace

def features(d,fit,width,depth,goal,pace,tau,gv):
    # 统一时间采样，末端截断到可见路段。不喂位置、圈次、路线编号或弯道标签。
    x,y,t=d['x'],d['y'],d['t']
    last=np.maximum(0,np.sum(x<=depth,1)-1)
    ix=np.minimum(last[:,None],np.arange(0,29,4))
    a,z,h=[np.take_along_axis(e,ix,axis=1) for e in (x,y,t)]
    c,b,k=fit
    lat=(z-c-a*(b+.5*k*a))/np.hypot(1,b+k*a)
    u=np.arange(len(goal))
    diff=lat-np.interp(a,u,goal)
    vmax=max(pace)
    desired=np.interp(a,u,pace)
    ds=np.diff(a);dr=np.diff(diff)
    # 路线与教师线相比多走的距离、终点朝向差和速度偏差。
    ang=np.arctan2(dr,np.maximum(.02,ds))
    mid=(abs(diff[:,1:])+abs(diff[:,:-1]))*.5
    norm=np.maximum(.1,a[:,-1])
    rms=np.sqrt((mid**2*ds).sum(1).clip(0)/norm)
    dev=diff[:,-1]
    j=np.arange(len(a));i=np.maximum(0,(ds>.02).sum(1)-1)
    end=ang[j,i]
    arc=np.sum(np.hypot(ds,dr)-ds,axis=1)
    vt=d['target']
    e=vt[:,None]-desired
    # 后续上限降低前按驱动滞后预留响应距离。
    diffv=np.minimum.accumulate(pace[::-1])[::-1]
    at=np.interp(a[:,-1]+tau*vmax,u,diffv)
    X=np.column_stack([abs(diff[:,[2,4,6,7]]),abs(end),dev*end,rms,arc,
                       np.abs(ang[:,0]),np.abs(ang[:,3]),np.mean(abs(e),axis=1),
                       e[:,-1]**2,(vt-at)**2,vt/vmax,abs(dev),np.maximum(0.,.38-d['edge'])**2,
                       norm,h[:,-1],abs(e[:,0]),abs(vt-at)])
    # 车辆响应有滞后，用整圈规划给出的连续速度分布估计提前量。无弯道编号或动作标签。
    look=np.linspace(0.,min(u[-1],max(.1,vmax*tau*2.)),11)
    weighted=np.average(np.interp(look,u,pace),weights=np.exp(-look/max(.1,tau*vmax)))
    ahead=np.interp(tau*vmax,u,pace)
    return np.column_stack((X,(vt-weighted)**2,(vt-ahead)**2))
class TimedSurvey(Survey):
    def push(self,t,v,r,view,footprint,turn_radius):
        self.body_v=v
        return super().push(t,v,r,view,footprint,turn_radius)
    def build(self,a,R):
        super().build(a,R)
        if self.map is None:return
        profile=self.response.info()
        support=[]
        data=self.response.excitation
        for side,j in [(-1,2),(1,-1)]:
            measured=[r for s,r,t,m in data if s==side]
            support.append(len(measured))
            if len(measured)>=10:
                profile['steering_fit'][j]=float(np.median(measured))
        tau=[t for s,r,t,m in data if m>.85]
        if len(tau)>=10:profile['steering_fit'][1]=float(np.median(tau))
        profile['steering_fit'][1]=self.response.table.tau
        curve=self.response.table.evaluate(0,0)[1]
        for j in (2,-1):
            if support[0 if j==2 else 1]<10:profile['steering_fit'][j]=curve[0 if j==2 else -1]
        from .whole import measure
        usable=measure(self.response);profile['usable']=usable
        profile['steering_fit'][2],profile['steering_fit'][-1]=usable['limits']
        from .solver import on_board
        from .swept import zones
        seen=zones(getattr(self,'initial_observed',[]),self.length,a[0,0])
        self.map.update(history_zones=seen,last_seen=seen,arc_length=self.length)
        self.plan=on_board(self.map,profile,6.0/self.response.base[0])
        self.plan.update(support=support,used_profile=usable)
        self.map['teacher']=self.plan
        self.map['line']=self.plan['line']
    def guide(self,p,view,halfwidth):
        out=super().guide(p,view,halfwidth)
        # 仅用于无图试车。朝车道中心靠拢时，要给回正留下横移空间。
        if self.map is None and out is not None and hasattr(out,'preference'):
            fit,width,target,audit=out.preference
            c,b,k=fit
            heading=-np.arctan(b)
            s=-1 if heading>0 else 1
            seen=[abs(x[1]) for x in self.response.excitation if x[0]==s]
            if len(seen)>=5:
                v=max(0.,self.body_v)
                omega=float(np.median(seen))
                # 朝同一方向弯曲的道路可以帮助减小相对偏角。
                closing=omega+max(0.,-s*k*v)
                drift=v*(1.-np.cos(heading))/max(.01,closing)
                available=.5*min(width)-BODY_W
                correction=s*np.clip(drift,0.,max(0.,available))
                audit['survey_correction']=float(correction)
                out.preference=(fit,width,target+correction,audit)
        if out is not None and self.map is not None and self.proposal and self.audit.get('alpha',0)>0 and hasattr(out,'preference'):
            fit,width,_,audit=out.preference
            out.time_target=sample(self.grid,self.length,self.plan,self.phase,fit,width,audit['alpha'],self.map['quality'],self.map['gaps'],np.arange(16.))
            # 一圈之前下发的路线可能被截在低可信的横移边界。保留其余部分，
            # 在接近已见横扫区前，按本车转向所需距离，逐渐朝更宽的通路引导。
            from .preview import advise
            advise(self,out,width,halfwidth,audit)
        return out
class Student(RouteValue):
    def __init__(self,base):
        super().__init__(base)
        doc=json.loads(Path(__file__).with_name('student.json').read_bytes())
        self.student={k:np.array(v)for k,v in doc['params'].items()}
    def rank(self,prior,d,p,seen,model,age):
        old,detail=super().rank(prior,d,p,seen,model,age)
        if d['short'] or not hasattr(p,'time_target'):return old,detail
        fit,width,_,audit=p.preference
        goal,pace=p.time_target
        from .lesson import input_features
        prev=float(d['feature'][0,9]-d['feature'][0,10])
        X=input_features(d,fit,width,p.x[-1],goal,pace,model.tau[0],model.gain[0],d['feature'][0,5],d['feature'][0,6],prev)
        self.capture=(np.array([*fit,*width,audit.get('matched_m',0.),audit['alpha'],p.x[-1],*model.gain,*model.tau]),np.column_stack([d['x'],d['y'],d['t'],d['pace'],d['target'],d['cmd'],d['edge']]).astype('f'))
        w=self.student
        z=np.clip((X-w['mean'])/w['std'],-6.,6.)
        for idx in [0,2,4]:
            z=z@w[str(idx)+'.weight'].T+w[str(idx)+'.bias']
            if idx!=4:z=np.maximum(0.,z)
        val=z[:,0]
        audit.update(goal_winner=int(d['idx'][np.argmax(val)]),changed_vs_line=bool(val.argmax()!=old.argmax()),
                     goal4_m=float(goal[4]),speed4=float(pace[4]),teacher_source='lap-time')
        if d['avoid']:
            # 交互优先采用经过动态预测的避障网络。空隙等价时以学习到的时间收益排序。
            cost=old.max()-old
            val=old+.15*max(np.std(old),1e-5)*(val-val.mean())/max(np.std(val),1e-5)
        detail.update(network='2.10.0-avoid' if d['avoid'] else '2.10.0-time')
        return val,detail
