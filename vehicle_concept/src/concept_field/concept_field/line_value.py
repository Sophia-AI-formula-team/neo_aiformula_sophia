"""用于本地两圈实验。只读取已经筛过的路线，绝不改写道路、障碍、候选集合与速度上限。"""
import numpy as np
from pathlib import Path
import json,math
from .road_memory import Orbit
from .perception import BODY_W

def geometry(xx,yy,fit,widths,goal):
    """输入只包含可见截面内的车身预测以及相对分隔线的目标，左右镜像等价。"""
    c,b,k=fit
    n,m=xx.shape
    # 过早截断时也按本条候选的真实有效长度做比较。
    z=xx[:,[0,4,8,12,16,20,24,28]]
    y=yy[:,[0,4,8,12,16,20,24,28]]
    tangent=b+k*z
    side=(y-(c+(b+.5*k*z)*z))/np.sqrt(1+tangent*tangent)
    target=np.interp(z,np.arange(len(goal)),goal)
    error=side-target
    # 最后一个区间用最近的有效路段，避免截断的重复终点指示零航向。
    ray=(xx<xx[:,-1:]-1.e-4).sum(1)
    j=np.arange(n)
    j1=np.maximum(0,ray-4)
    x0=xx[j,j1];o=(yy[j,j1]-c-(b+.5*k*x0)*x0)/np.hypot(1,b+k*x0)
    h=np.arctan2(error[:,-1]-o+np.interp(x0,np.arange(len(goal)),goal),np.maximum(.01,z[:,-1]-x0))
    margin=np.minimum(widths[0]+side,widths[1]-side).min(1)-BODY_W
    progress=z[:,-1].clip(.01)
    seg=np.maximum(.01,np.diff(z,axis=1))
    angle=np.arctan2(np.diff(error,axis=1),seg)
    den=np.maximum(1.,progress)
    rms=np.sqrt((.5*(error[:,1:]**2+error[:,:-1]**2)*seg).sum(1)/den)
    align=(np.abs(angle)*seg).sum(1)/den
    hard=(np.maximum(0.,.55-margin))**2
    return np.column_stack([abs(error[:,[2,4,6,7]]),abs(h),h*error[:,-1],rms,align,
                            abs(angle[:,0]),abs(angle[:,3]),margin.clip(0.,1.2),hard,progress])

def high_support(view):
    a=view.get('adjacent')
    return bool(a and a['age']<=.35 and 'fit'in view and a['observed_m']>2.)

class Preference(Orbit):
    def __init__(self,enabled=True):
        super().__init__(enabled)
        self.turn_samples=[]
    def push(self,t,v,r,view,footprint,turn_radius):
        if self.map is None:
            self.turn_samples.append(turn_radius)
        super().push(t,v,r,view,footprint,turn_radius)
    def build(self,a,R):
        # 参考线整圈只计算一次，避免在回到起点的单帧上决定整圈的转弯能力。
        super().build(a,float(np.median(self.turn_samples))if self.turn_samples else R)
    def guide(self,p,view,halfwidth):
        if p is None or not getattr(p,'adjacent',False) or not high_support(view) or not self.first_side:
            self.audit['alpha']=0.
            return p
        z=np.arange(16.)
        a=view['adjacent'];c,b,k=view['fit']
        width=a['width'][int(self.first_side>0)]
        orig=np.full_like(z,self.first_side*.5*width)
        target=orig
        if self.proposal:
            s,w,_=self.proposal
            ds=np.sqrt(1.+(b+k*z*.5)**2)
            offset=np.interp(s+z*ds,self.grid,self.map['line'],period=self.length)
            target=orig+w*(offset-orig)
        # 该属性由可行集排序层单独读取。绝对不覆盖 axis、左右外缘、刹停范围。
        self.audit.update(original_m=float(orig[0]),goal4_m=float(target[4]),shift_m=float(target[4]-orig[4]))
        p.preference=(view['fit'],a['width'],target,self.audit)
        return p

class RouteValue:
    def __init__(self,base):
        self.base=base
        doc=json.loads(Path(__file__).with_name('line_model.json').read_bytes())
        self.name=doc['version']
        self.par={k:np.asarray(v,float)for k,v in doc['weights'].items()}
    def utility(self,X):
        p=self.par
        x=np.clip((X-p['center'])/p['scale'],-5.,5.)
        for j in (0,2,4):
            x=x@p[f'{j}.weight'].T+p[f'{j}.bias']
            if j!=4:x=np.maximum(x,0.)
        return x[:,0]
    def rank(self,prior,d,p,seen,model,age):
        old,extra=self.base.rank(prior,d,p,seen,model,age)
        pref=getattr(p,'preference',None)
        if pref is None:return old,extra
        fit,widths,target,audit=pref
        audit.update(influence=False,old_best=int(d['idx'][np.argmax(old)]))
        # 训练输入覆盖空路且存在全长安全解。障碍交互或短程刹停继续用对应的原网络。
        if d.get('avoid',bool(seen)) or d['short']:
            audit['alpha']=0.
            return old,extra
        x,y=d["x"],d["y"]
        last=np.maximum(0,(x<=p.x[-1]).sum(1)-1)
        tap=np.minimum(np.arange(x.shape[1])[None,:],last[:,None])
        geo=geometry(np.take_along_axis(x,tap,1),np.take_along_axis(y,tap,1),fit,widths,target)
        # 和训练集一样用该组候选中可达到的最快速度作基准。
        X=np.column_stack([geo,d['pace']/np.max(d['pace'])])
        val=self.utility(X)
        a=extra.get('network','')
        audit.update(influence=True,teacher_source='observed+map' if audit.get('alpha',0.)>0 else 'observed',
            original_net=a,goal_winner=int(d['idx'][np.argmax(val)]),change=bool(np.argmax(val)!=np.argmax(old)))
        extra.update(network=self.name)
        return val,extra
