"""在白盒保留的行内学习后果。只看车体坐标下的轨迹、观测和当前车况。
不接收目标类别、像素、世界位置、种子、场次编号、场地频率或裁判未来。
"""
import numpy as np
import json
from pathlib import Path
from .perception import BODY_F,BODY_R,BODY_W

def features(prior,paths,p,seen,model,age,size=102):
    from .race27 import forecast,motion_hint
    x,y,h,t=(paths[q]for q in ('x','y','h','t'))
    n=len(x);row=np.arange(n)
    # 所有量都从本帧或此前的观测得到。速度比例、响应时间、有效制动和图像年龄分别输入。
    tv,tr=model.tau;gv,gr=model.gain
    rel=np.broadcast_arrays(paths['target'],paths['stop'],paths['target']*tr,
            tv,tr,model.brake,getattr(model,'decel',model.brake),age,gv/model.base[0],gr/model.base[1],
            x[:,-1],t[:,-1],y[:,-1],paths['short'],paths['pace']*age,prior)
    track=np.zeros((n,2,18),float)
    exit_data=np.zeros((n,2,9))
    # 路上每一个障碍都已经过扫掠检查。评分器按预计接近顺序读取前两处，不限定左右和目标类别。
    targets=sorted((o for o in seen if -BODY_R-o.radius<o.x<p.x[-1]+o.radius),
                   key=lambda o: (max(0.,o.x),abs(o.y)))
    for i,o in enumerate(targets[:2]):
        mov,vx,vy,acc=motion_hint(o)
        X,Y=forecast(o,t+age)
        dx=X-x;dy=Y-y
        c=np.cos(h);s=np.sin(h)
        fwd=c*dx+s*dy
        lat=c*dy-s*dx
        dist=np.hypot(np.maximum(0,np.maximum(-BODY_R-fwd,fwd-BODY_F)),np.maximum(0,abs(lat)-BODY_W))-o.radius
        j=dist.argmin(axis=1)
        k=np.argmin(abs(fwd),axis=1)
        track[:,i]=np.stack(np.broadcast_arrays(1.,o.x,o.y,o.radius,o.age,vx,vy,acc,mov,
               t[row,j],dist[row,j],lat[row,j],lat[row,k],vy*lat[row,k],o.y-p.at(max(0,o.x)),
               o.x-paths['stop'],t[row,k],np.abs(lat[row,k])-BODY_W-o.radius),axis=1)
        if size>102:
            # 头部绕过时后轮尚未离开。计算抵达时刻漂移后整车侧后部还会占据的空间。
            tail=np.argmin(abs(fwd+BODY_R),axis=1)
            def clearance(X_,Y_):
                dx=X_-x;dy=Y_-y
                u=dx*c+dy*s;v=dy*c-dx*s
                return np.hypot(np.maximum(0.,np.maximum(-BODY_R-u,u-BODY_F)),
                       np.maximum(0.,abs(v)-BODY_W)).min(axis=1)-o.radius
            delay=(t+age)*.12
            # 早晚到达、目标原地停住三种局部反事实为特征，不直接规定选择。
            exit_data[:,i]=np.stack(np.broadcast_arrays(
                t[row,tail],lat[row,tail],dist[row,tail],
                clearance(*forecast(o,t+age-delay)),clearance(*forecast(o,t+age+delay)),clearance(o.x,o.y),
                o.cross.freq if o.cross else 0.,o.cross.scatter if o.cross else .0,
                clearance(o.x+vx*(t+age),o.y+vy*(t+age))),axis=1)
    base=np.column_stack((paths['feature'],*rel,track.reshape(n,-1)))
    if size==102:return base
    fit=getattr(model,'steerfit',None)
    if fit is not None and model.inverse and not model.sim:
        at,curve=fit.evaluate(gr,tr)
        lo,hi=curve[0],curve[-1]
        rate=np.interp(paths['cmd'],fit.commands,curve)
    else:at=tr;lo=-.60*gr;hi=.60*gr;rate=paths['cmd']*gr
    bx=x[:,-1];slope=(np.interp(bx+.2,p.x,p.axis)-np.interp(bx-.2,p.x,p.axis))/.40
    extra=np.broadcast_arrays(at,lo,hi,rate,rate-paths['feature'][:,6],
           h[:,-1]-np.arctan(slope),paths['err'][:,-1],paths['gap'].clip(-1.,1.))
    return np.column_stack((base,*extra,exit_data.reshape(n,-1)))

class Value:
    def __init__(self,path=None):
        obj=json.loads(Path(path or Path(__file__).with_name('path_value.json')).read_bytes())
        self.net={k:np.asarray(v,float)for k,v in obj['weights'].items()}
        self.version=obj['version']
        self.digest=obj['fit']
        self.empty=None
        # 无目标状态下，障碍交互的残差恒为零。沿用闭环训练前的空路网络，没有“看见哪一类就做什么”。
        if 'empty' in obj:
            self.empty={k:np.asarray(v,float)for k,v in obj['empty'].items()}
        dim=len(self.net['mean'])
        if dim not in (102,128):raise ValueError('invalid decision inputs')
        self.dim=dim
        expected={'mean':(dim,),'std':(dim,),'0.weight':(64,dim),'0.bias':(64,),
                  '2.weight':(32,64),'2.bias':(32,),'4.weight':(3,32),'4.bias':(3,)}
        self.alternative=self.selector=None
        if 'alternative' in obj or 'selector' in obj:
            self.alternative={k:np.asarray(v,float)for k,v in obj['alternative'].items()}
            self.selector={k:np.asarray(v,float)for k,v in obj['selector'].items()}
            fields={'0.weight':(32,2*dim),'0.bias':(32,),'2.weight':(16,32),'2.bias':(16,),
                    '4.weight':(1,16),'4.bias':(1,)}
            if set(fields)!=set(self.selector) or any(
                 v.shape!=fields[k] or not np.isfinite(v).all() for k,v in self.selector.items()):
                raise ValueError('invalid policy context')
            if any(not np.array_equal(self.net[k],self.alternative[k])for k in ('mean','std')):
                raise ValueError('inconsistent feature normalization')
        for weights in (self.net,self.empty,self.alternative):
            if weights is None:continue
            if (set(weights)!=set(expected) or any(v.shape!=expected[k]or not np.isfinite(v).all()for k,v in weights.items())
                 or np.min(weights['std'])<=0):raise ValueError('invalid path value file')

    @staticmethod
    def evaluate(z,p):
        for key in ['0','2','4']:
            z=z@p[key+'.weight'].T+p[key+'.bias']
            if key!='4':z=np.maximum(z,0.)
        return z

    def outputs(self,f,details=None):
        p=self.empty if self.empty is not None and not f[0,66] else self.net
        z=np.clip((f-p['mean'])/p['std'],-6.,6.)
        q=self.evaluate(z,p)
        if self.selector is not None and p is self.net:
            # 对同一可行集做无序汇总，估计两套试驾经验的可信度。权重连续变化，任何被否决的路径都进不来。
            pooled=np.concatenate((z.mean(0),z.std(0)))
            a=float(self.evaluate(pooled,self.selector)[0])
            alpha=1./(1.+np.exp(-np.clip(a,-45.,45.)))
            q=q+alpha*(self.evaluate(z,self.alternative)-q)
            if details is not None:details['mixture']=float(alpha)
        return q

    def rank(self,prior,d,p,seen,model,age):
        f=features(prior,d,p,seen,model,age,self.dim)
        details={}
        z=self.outputs(f,details)
        return z[:,0],dict(**details,network=self.version,interaction=bool(f[0,66]),prior=prior.round(5).tolist(),
                         risk=(1./(1.+np.exp(np.clip(-z[:,1],-40,40)))).round(5).tolist(),
                         progress_rate=z[:,2].round(5).tolist())
