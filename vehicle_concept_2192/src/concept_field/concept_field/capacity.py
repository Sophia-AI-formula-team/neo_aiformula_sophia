"""只依赖本车试车结果。控制与整圈规划共用转向响应和制动估计。"""
import numpy as np
from concept_control_gate.limits import steering

def sample(model):
    table=model.table
    V=float(min(6.,model.command_cap*model.gain[0]))
    if getattr(model,'survey_depth',None):
        b=float(model.brake)
        depth=float(np.median(model.survey_depth))
        V=min(V,float(np.sqrt((.30*b)**2+2*b*max(0.,depth-.44))-.30*b))
    grid=np.linspace(min(1.,V),V,41)
    # 从预测地速还原电机请求，同一车速下左右允许输入不同。
    native=np.minimum(model.command_cap,grid/model.gain[0])
    limits=[]
    for speed,u in zip(grid,native):
        responses=table.physical(speed)
        ay=getattr(table,"ay",6.)
        responses=np.clip(responses,-ay/speed,ay/speed)
        limits.append([float(np.interp(steering(u,k,model.turn_limit),table.commands,responses)) for k in (table.commands[0],table.commands[-1])])
    # 未见过松油片段时用离线值，有证据时以连续的减速度拟合和保守下界为准。
    prior=float(model.brake)
    measured=float(model.decel)
    count=int(model.coast_events)
    eff=prior
    # 多次短暂收油时，首个间隔混合了电机滞后。采用已限幅的慢估计，先验权重为等效记忆样本数。
    # 此值只供整圈软目标。安全停止仍使用同一保守下界，不以样本数作为恢复条件。
    if model.brakes:
        weight=1.-.82**int(model.brakes)
        eff=min(measured,prior+weight*(measured-prior))
    if count and model.last_brake_fit is not None:
        lower=min(measured,float(model.last_brake_fit[1]))
        eff=lower if lower<prior else (prior+count*lower)/(count+1)
    if getattr(table,"lag",0.):eff=min(eff,prior)
    return dict(drift=getattr(model,'drift',0.),ceiling=V,limits=limits[-1],speed=grid.tolist(),rates=limits,tau=float(table.tau+getattr(table,"lag",0.)),
                drive_tau=float(model.tau[0]),drive_gain=float(model.gain[0]),brake=eff,
                decel=measured,brake_events=count,brake_samples=int(model.brakes),
                correction=[float(table.errors[i])for i in (0,-1)])

def envelope(s):
    speed=np.asarray(s['speed']);rates=np.asarray(s['rates'])
    def curve(side):
        y=np.maximum(.001,side*rates[:,int(side>0)])/speed
        # 保留每个转弯强度下能达到的最高地速。低速内轮不可倒转。
        use=np.r_[y[:-1]>np.maximum.accumulate(y[:0:-1])[::-1],True]
        k=y[use][::-1];v=speed[use][::-1]
        return np.r_[0.,k],np.r_[v[0],v]
    left,right=curve(1),curve(-1)
    def maximum(k):
        return np.where(k>=0,np.interp(k,*left),np.interp(-k,*right))
    return maximum
def evaluate(length,k,s,view):
    V=s['ceiling'];tau=s['drive_tau'];a=s['brake']
    rate=envelope(s)
    # 转向滞后按每段自身车速计算。制动从下一截面沿闭环向前回推。
    slope=(np.roll(k,-1)-np.roll(k,1))/(length+np.roll(length,1)).clip(.05)
    vel=rate(k)
    for _ in range(3):
        # beta ≈ -K*v²*k。过渡弯中，车身需多给 K*v³*dk/ds 的偏航。
        vel=np.minimum(view,rate(k+(s['tau']+s.get('drift',0.)*vel)*vel*slope))
    local=vel.copy()
    for _ in range(len(k)):
        free=V-(V-vel)*np.exp(-length/(tau*V))
        slow=np.sqrt(np.roll(vel,-1)**2+2*a*length)
        new=np.minimum(vel,np.minimum(np.roll(free,1),slow))
        change=max(vel-new);vel=new
        if change<1e-7:break
    return vel,local
