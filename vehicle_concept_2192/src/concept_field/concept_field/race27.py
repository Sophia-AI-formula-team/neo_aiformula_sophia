"""局部轨迹。正方向为左。筛选阶段不调用神经网络，排序阶段只接收已通过检查的行。"""
from dataclasses import dataclass
from pathlib import Path
import numpy as np
from . import hidden27
import math,json
from .perception import BODY_W, BODY_F, BODY_R
from .surface27 import LocalRoad
from . import fast27
from .objects27 import Objects
from concept_control_gate.limits import steering

# 轨迹横移的分辨率约 0.23m，和实测车道宽度相适应，不用绝对位置/地图。
OFF=np.linspace(-1.,1.,11)
FRACTIONS=np.array([1.,.84,.68,.50])
PAD=.065
RADIUS=math.hypot(BODY_W,(BODY_F+BODY_R)/6.)
CIRCLES=np.linspace(-BODY_R,BODY_F,4)
def norm(arr,axis):return np.interp(arr,axis.x,axis.axis)
def stopdist(v,age,brake):return BODY_F+.16+v*(.30+age)+v*v/(2*brake)
def yaw_lead(model):
    # 把角速度误差在约 0.44 s 内压到 37%，按 100 ms 的典型控制周期离散化。
    # 增益补偿只缩放稳态前馈。车辆响应强时，保留相同的误差反馈，避免回正迟钝。
    def coefficient(tau):
        return min(2.65,max(0.,math.expm1(-.10/.44)/math.expm1(-.10/tau)-1.))
    baseline=coefficient(getattr(model,'tau0',model.tau)[1])
    return max(baseline,baseline*model.gain[1]/model.base[1],coefficient(model.tau[1]))

def motion_command(pace,rate,prior,dt):
    u=steering(pace,rate)
    if dt<.18:u=steering(pace,max(prior-3.*dt,min(prior+3.*dt,u)))
    return u

class Score:
    def __init__(self,file=None):
        data=json.loads(Path(file or Path(__file__).with_name('teacher_rank.json')).read_bytes())
        self.data={k:np.asarray(v,float) for k,v in data.items()}
        shapes={'mean':(50,),'std':(50,),'0.weight':(48,50),'0.bias':(48,),
                '2.weight':(24,48),'2.bias':(24,),'4.weight':(1,24),'4.bias':(1,)}
        if set(shapes)!=set(self.data) or any(self.data[k].shape!=z for k,z in shapes.items()):
            raise ValueError('route model version mismatch')
        if not all(np.isfinite(x).all()for x in self.data.values()) or np.any(self.data['std']<=0):raise ValueError('invalid neural weights')
    def __call__(self,features):
        p=self.data
        z=np.clip((features-p['mean'])/p['std'],-6.,6.)
        for key in ['0','2','4']:
            z=z@p[key+'.weight'].T+p[key+'.bias']
            if key!='4':z=np.maximum(z,0.)
        return z[:,0]

def motion_hint(o):
    # 只有已经量到横向速度的目标才增加动态余量。近似静止后保留反向风险。
    mov=min(1.,max(0.,(o.transverse-.15)/.15))
    vy=o.vy if o.hits>=3 and (abs(o.vy)>.14 or mov>.2) else 0.
    vx=o.vx if o.hits>=3 and abs(o.vx)>.19 else 0.
    acc=0.
    if o.trend_time>.8 and o.hits>=8 and not o.partial:
        acc=mov*(o.acc if len(o.samples)>=5 else max(-.48,min(.48,(o.vy-o.trend)*2.15)))
    return mov,vx,vy,acc

def forecast(o,time):
    if o.cross and o.cross.age<3.5:
        disp=o.cross.offset(time)
        return o.x+o.cross.dx*disp,o.y+o.cross.dy*disp
    # 第 1.5 秒后衰减横向加速度，避免恒加速预测穿过整条车道。
    mov,vx,vy,acc=motion_hint(o)
    tm=np.minimum(time,3.05)
    u=np.minimum(tm,1.50)
    lateral=vy*tm+acc*(tm*u-.5*u*u)
    # 不借用前车/桶“正在远离”的推测增加停车空间。传感器冻结也会产生这种假象。
    return o.x+min(0.,vx)*tm,o.y+np.clip(lateral,-2.60,2.60)

def clearance(x,y,h,time,seen,anticipate=False,stationary=False):
    """候选每个小段扫过的车身矩形和障碍圆之间的距离，保留车头车尾真实长度。"""
    gap=np.full_like(x,4.)
    if not seen:return gap
    co,si=np.cos(h),np.sin(h)
    for o in seen:
        if o.x>np.max(x)+o.radius+1.5 or abs(o.y)>np.max(abs(y))+o.radius+2.8:continue
        mov,vx,vy,acc=motion_hint(o)
        ox,oy=(o.x,o.y) if stationary else forecast(o,time)
        dx=ox-x;dy=oy-y
        a=co*dx+si*dy
        b=co*dy-si*dx
        # 预见物体何时会从镜头下缘或左、右边缘消失。按各候选自己的速度
        # 将失联时间的同一份不确定度提前计入，避免刚擦身时突然否决整批路径。
        blind=min(.75,o.age)
        if anticipate and o.hits>=5:
            near=(a<1.06)|(np.abs(b)*.89>a)
            last_visible=np.maximum.accumulate(np.where(near,0.,time),axis=1)
            blind=np.minimum(.75,o.age+np.maximum(0.,time-last_visible))
        # 纵横向两轴的里程漂移始终存在。额外加速度项以实际静止拟合残差连续加权。
        scale=o.stability_error if o.parked and not o.blind_cross else 1.
        pad=o.radius+PAD+.10*blind+.22*blind**2*scale+mov*(.044+.16*np.minimum(time,1.6))
        if o.cross and o.cross.age<3.5:
            # 允许预测折返时，至少保留测量、半径和随时距增长的误差。
            pad=o.radius+PAD+np.maximum(.10*blind+.22*blind**2,o.cross.error(o.cross.age+time))
        elif o.blind_cross and o.age>.75:
            # 目标还在车旁，失联期间的可达集不随计时器清空。按最后横穿速率扩展。
            pad=pad+min(1.35,max(.25,o.transverse)*(o.age-.75))
        if anticipate:
            # 目标部分离开相机时，框底和视线带来的误差在轮旁影响最大。
            # 为切换类别和侧移余量提前留空间。没有替代路线时不删除原来合格的轨迹。
            if o.hits>=4:
                pad=pad+np.clip(1.0-a/3.,0.,1.)*(.095+.105*mov)
        if stationary:
            # 观测位置本身在下一控制周期可能仍被占用。只传播测量与盲区误差，不再叠加运动预测。
            pad=o.radius+PAD+.10*blind+.22*blind**2*scale
            pad=np.broadcast_to(pad,x.shape)
        if fast27.NATIVE and x.dtype==np.float64 and gap.flags.c_contiguous:
            fast27.sweep(a,b,h,pad,gap,BODY_R,BODY_F,BODY_W)
            continue
        dist=np.hypot(np.maximum(0.,np.maximum(-BODY_R-a,a-BODY_F)),np.maximum(0.,abs(b)-BODY_W))
        # 凸矩形到折线段的最短距离在端点、角点投影或穿越边的交点。
        u=a[:,:-1];w=b[:,:-1];du=np.diff(a,axis=1);dw=np.diff(b,axis=1)
        den=np.maximum(1.e-9,du*du+dw*dw)
        out=np.minimum(dist[:,:-1],dist[:,1:])
        for px in (-BODY_R,BODY_F):
            for py in (-BODY_W,BODY_W):
                t=np.clip(((px-u)*du+(py-w)*dw)/den,0.,1.)
                out=np.minimum(out,np.hypot(u+du*t-px,w+dw*t-py))
        rx=np.where(np.abs(du)>1.e-10,du,1.e-10);ry=np.where(np.abs(dw)>1.e-10,dw,1.e-10)
        x0=(-BODY_R-u)/rx;x1=(BODY_F-u)/rx;y0=(-BODY_W-w)/ry;y1=(BODY_W-w)/ry
        hit=np.maximum(0.,np.maximum(np.minimum(x0,x1),np.minimum(y0,y1)))<=np.minimum(1.,np.minimum(np.maximum(x0,x1),np.maximum(y0,y1)))
        out[hit]=0.
        # 转动引起的两采样点间弓高及插值误差，跟每条轨迹的转角和速度变化。
        yaw=abs(np.diff(h,axis=1))
        bend=yaw*(.25*np.sqrt(den)+.13*yaw)
        gap[:,1:]=np.minimum(gap[:,1:],out-bend-pad[:,1:])
        gap[:,0]=np.minimum(gap[:,0],dist[:,0]-pad[:,0])
    return gap

def aperture(p,seen):
    # 只从车上连续看见的两个近静止物体推算横截面。没有足够空间就不构造穿行提议。
    stable=[o for o in seen if o.hits>=3 and o.peak>=.44 and 1.<o.x<14. and
            o.age<.22 and o.transverse<.24 and abs(o.vy)<.21 and abs(o.vx)<.45]
    best=None
    for i,left in enumerate(stable):
        for right in stable:
            if left.y<=right.y:continue
            dx=left.x-right.x;dy=left.y-right.y;span=math.hypot(dx,dy)
            room=span-left.radius-right.radius-2*(BODY_W+PAD)
            if room<.06 or span>p.width+.35 or dy<.55*span:continue
            ratio=(right.radius+BODY_W+PAD+.5*room)/span
            x=right.x+ratio*dx;y=right.y+ratio*dy
            if not (1.3<x<=p.x[-1]+.6 and abs(y-p.at(x))<=p.width*.43):continue
            slope=(p.at(min(p.x[-1],x+.4))-p.at(max(p.x[0],x-.4)))/.8
            h=math.atan2(-dx,dy)
            if abs(math.atan(slope)-h)>.73:continue
            if best is None or x<best[0]:best=x,y,h,room
    return best

def contingency(p,seen,v,r,age,model,vel_target,rate_target,tau,origin,stationary_only=False):
    """保留一个操作窗口，随后归零。逐段检查车头、车侧和车尾到完全停住后的下一观察窗口。"""
    response=.30
    speed0=max(0.,v)
    accel_time=float(model.tau[0])
    delta=(vel_target-speed0)*(-np.expm1(-response/accel_time))
    after=speed0+delta
    total=response+after/model.brake+response
    # 车身扫掠用连续线段。停止以后不再假定往前走，仍检查移动物是否进入停车位置。
    t=total[:,None]*np.linspace(0.,1.,25)
    on=np.minimum(t,response);release=t-on
    b=(vel_target[:,None]-speed0)*(-np.expm1(-on/accel_time))
    rise=(rate_target[:,None]-r)*(-np.expm1(-on/tau))
    spin=origin[2]+rate_target[:,None]*on-tau*rise+.26*(r+rise)*(-np.expm1(-release/.26))
    brake=np.minimum(release,after[:,None]/model.brake)
    distance=vel_target[:,None]*on-accel_time*b+after[:,None]*brake-.5*model.brake*brake**2
    advance=np.diff(distance,axis=1);angle=.5*(spin[:,1:]+spin[:,:-1])
    zeros=np.zeros(len(t))
    x=origin[0]+np.c_[zeros,np.cumsum(np.cos(angle)*advance,axis=1)]
    y=origin[1]+np.c_[zeros,np.cumsum(np.sin(angle)*advance,axis=1)]
    slope=(norm(x+.32,p)-norm(x-.32,p))/.64
    half=BODY_W+.04+np.abs(np.sin(spin-np.arctan(slope)))*BODY_F
    lat=np.minimum(np.interp(x,p.x,p.left)-y,y-np.interp(x,p.x,p.right))-half
    edge=np.min(np.where(x>=p.x[0],lat,p.near_margin),axis=1)
    gap=clearance(x,y,spin,t+age,seen,stationary=True).min(axis=1)
    for o in seen:
        if getattr(o,'interval',()):
            gap=np.minimum(gap,hidden27.sweep(o.interval,x,y,spin,t+age,o.radius+PAD))
    if not stationary_only:
        gap=np.minimum(gap,clearance(x,y,spin,t+age,seen).min(axis=1))
    return edge,gap
class Planner:
    def __init__(self,score,sim=False):
        self.score=score
        from .reserve_network import Routes
        self.value=Routes() if isinstance(score,Score)else None
        self.sim=sim
        self.previous=0.
        self.last_rate=0.
        self.settled=False
        self.last_speed=0.

    def propose(self,p,seen,v,r,age,cap,dt,model):
        # 每条候选对应一个通道内参考偏移和实际目标速度。在仿真器用其单独标定的转向可达范围。
        gv,gr=model.gain;tv,tr=model.tau
        # 横移尺度由观测净宽、车身和同一套外缘扫掠余量决定。实际可行性以逐点检查为准。
        # 对横向坡度快速变化的截面，避免把透视展宽误作额外的车道。
        local_width=np.interp(3.0,p.x,p.left-p.right)
        room=np.clip(.5*min(p.width,float(local_width))-BODY_W-.07,.38,2.98)
        # 正常车道保持原分辨率。三条标线支持的两侧空间不对称时，
        # 以观测到的余量拉开外侧采样。仍是同一批转向和速度选择，没有左右绕行指令。
        support=(p.x>=2.5)&(p.x<=6.5)
        span0=OFF*room
        if getattr(p,'adjacent',False) and support.any():
            avail=np.array([np.median((p.axis-p.right)[support]),np.median((p.left-p.axis)[support])])-BODY_W-.07
            reach=np.maximum(0.,np.minimum(avail-room,room))
            span0=span0+OFF**3*reach[(OFF>0).astype(np.int32)]
        offsets=np.unique(np.round(np.r_[span0,np.clip(self.previous,span0[0],span0[-1])],3))
        oa_center=getattr(p,'oa_center',False)
        if oa_center:offsets=np.zeros(1)
        active_objects=[o for o in seen if .2<o.x<p.x[-1]+.8 and abs(o.y-p.at(o.x))<room+1.25]
        crossing=any(o.transverse>.18 and o.hits>=5 for o in active_objects)
        # 目标行驶速度和原生请求上限分别处理。默认上限不变，执行偏弱时仅能用剩余余量。
        authority=None
        reference=min(cap,getattr(model,'reference',cap))
        reference=min(reference,getattr(model,'review_cap',cap))
        # 将局部曲率变成当前车辆可达到的弯速。时域平滑，减轻单帧曲率误差。
        if hasattr(p,'approach'):
            count=min(len(p.x),getattr(p,'paired_rows',len(p.x)))
            # 保持接下来一个响应距离内的有效双侧视距，降低驶入窄侧盲区的概率。
            b=model.brake;drag=(.30+age)*b
            reachable=np.sqrt(drag**2+2*b*max(0.,p.x[count-1]-BODY_F-.16))-drag
            reference=min(reference,reachable/max(.01,model.base[0]))
        if hasattr(model,'table') and hasattr(p,'preference'):
            fit0=p.preference[0]
            k=float(fit0[2])/(1+float(fit0[1])**2)**1.5
            old=getattr(self,'mean_k',0.)
            self.mean_k=old+(1.-math.exp(-dt/.35))*(k-old)
            if self.mean_k:
                # 两侧角速度均来自前一拍的实测更新，不接收赛道方向或真实曲率。
                vals=np.linspace(1.,reference*model.base[0],26)
                table=model.table
                j=0 if self.mean_k<0 else -1
                endpoint=table.commands[j]
                native=np.minimum(model.review_cap,vals/max(.01,gv))
                allowed=np.array([steering(u,endpoint,model.turn_limit) for u in native])
                rates=(np.interp(allowed,table.commands,table.curves[0]+table.errors)
                       +(vals.clip(2.15,4.1)-3.25)*np.interp(allowed,table.commands,table.curves[1]))
                # 考虑车辆在已见范围内的可用横移量，直线路径仍在走廊内时允许保持速度。
                # 速度软目标不改变车身、刹停、扫掠及物体硬性检查。
                horizon=min(12.,p.x[-1])
                ahead=np.linspace(max(2.,.42*horizon),horizon,8)
                edge=np.interp(ahead,p.x,p.right)+BODY_W if j else -np.interp(ahead,p.x,p.left)+BODY_W
                required=max(0.,float(np.max(2*edge/(ahead**2+edge**2))))
                need=min(abs(self.mean_k),required)
                # 路缘向车头收拢时，转向请求可能需要跨过整个可用范围。把转向变化率和已测迟滞换成预留距离。
                direction=np.sign(self.mean_k)
                rates=np.sign(rates)*np.minimum(abs(rates)*table.scales[int(j!=0)],table.ay/vals)
                delay=table.tau+table.lag+abs(self.last_rate-steering(model.review_cap,endpoint,model.turn_limit))/3.
                x=np.maximum(.4,ahead-v*delay)
                future=edge-direction*r*delay*(ahead-.5*v*delay)
                curvature=np.max(2.*future/(x*x+future*future))
                need=max(need,min(abs(self.mean_k),max(0.,float(curvature))))
                # 当车头朝向弯外，不能把全部横向余量用作切线。
                # 由领先角和剩余外侧宽度求重新与路面相切所需的相对曲率。
                if not seen or hasattr(p,"live"):
                    c0,b0,_=fit0
                    width=p.preference[1]
                    lean=direction*math.atan(b0)
                    outside=width[0 if j else 1] - BODY_W - direction*c0/math.hypot(1.,b0)
                    spare=max(.05, min(outside,p.near_margin) if direction*c0>0 else outside)
                    drift=max(0.,lean+(abs(self.mean_k)*v-direction*r)*delay)
                    if drift>0. and direction*c0>0.:
                        reclaim=(1.-math.cos(min(drift,math.pi/2)))/spare
                        need=max(need,abs(self.mean_k)+reclaim)
                if seen or not hasattr(p,"time_target"):
                    ok=vals*need<=rates*np.sign(self.mean_k)
                    reference=min(reference,float(max(vals[ok],default=1.))/model.base[0])
                else:
                    # 反算可实现的差速。仅替换速度提议，不覆盖白盒否决，保留去零和低速备援。
                    from .capacity import sample
                    observed=sample(model)
                    vs=np.asarray(observed['speed'])
                    ability=direction*np.asarray(observed['rates'])[:,j]/vs
                    best=int(ability.argmax())
                    # 按轴线曲率扣掉从当前站位可花费的半条走廊，余下一半用于回正。
                    consumption=max(0.,abs(self.mean_k)-max(0.,outside)*.5/(horizon*horizon))
                    need=max(need,consumption)
                    supported=vs[ability>=need]
                    pace_cap=reference*model.base[0]
                    goal=min(pace_cap,float(supported[-1])) if len(supported) else float(vs[best])
                    if need>ability[0]:
                        # 计划低于可转区间时，只建议刚够用的速度。最终仍受低速复核上限限制。
                        floor=float(supported[0]) if len(supported) else float(vs[best])
                        goal=max(goal,floor)
                    reference=min(goal/model.base[0],cap,getattr(model,'review_cap',cap))
                    authority=(vs[best],need,direction,vs,ability)
        if hasattr(p,'live'):
            # 计算当前所需侧移量对应的转弯能力。没有迫近的横向冲突就保留原速度。
            distance,loc,end,dest,confidence,_=p.live
            c0,b0,k0=p.preference[0]
            z=max(2.,min(distance,p.x[-1]))
            offset=(c0+(b0+.5*k0*z)*z)
            stretch=math.hypot(1.,b0+k0*z)
            sign=math.copysign(1.,dest-loc)
            margin=sign*(-offset/stretch-(max(loc,end)if sign>0 else min(loc,end)))
            # 留给人车的横向距离不足时，提前降低入弯速度。按实测转向表选可达到的地速。
            safe_side=1.5
            if margin<safe_side:
                deviation=min(safe_side-margin,abs(dest-loc))
                demand=2.*deviation*stretch/(z*z+deviation**2)
                from .capacity import sample
                profile=sample(model)
                vs=np.array(profile['speed']);rates=sign*np.array(profile['rates'])[:,int(sign>0)]
                ability=rates/vs
                # 跨道以前保留刹停与中心线曲率需求中较大的一个。
                valid=vs[ability>=demand]
                limit=max(valid) if len(valid) else vs[ability.argmax()]
                reference=min(reference,(limit+(1.-confidence)*max(0.,reference*gv-limit))/gv)
        reference=min(reference,model.max_ground/model.base[0])
        floor=model.min_command
        cap=min(cap,model.review_cap)
        intent=np.maximum(floor,reference*FRACTIONS)
        ratio=float(model.base[0]/gv) if getattr(model,'inverse',True) else 1.
        # 先以本帧路面深度解停车不等式，再划分原有速度档。
        # 已经比可停车速度快时不更改后续 mx 和停车逻辑。
        b=float(model.brake)
        drag=b*(.30+age)
        reachable=np.sqrt(drag**2+2*b*max(0.,p.x[-1]-BODY_F-.16))-drag
        # 视距骤缩和轮速偏快会把贴着停车边界的计划挤出可行集。
        # 取最近两个驱动响应时间内实际发生的“所需速度余量”的九成分位值。
        # 一次约束只计实际到下一帧的偏差，避免把同一次超调重复积分。
        window=max(2,int(np.ceil(2*tv/max(dt,.01))))
        slack=getattr(self,'speed_slack',[])
        if dt>.2 or v<1.:
            slack=[]
        elif hasattr(self,'last_reachable'):
            peak=max(0.,float(v)-self.expected_v)
            slack.append(max(0.,self.last_reachable-reachable)+peak)
        self.speed_slack=slack[-window:]
        reserve=float(np.quantile(self.speed_slack,.9)) if self.speed_slack else 0.
        self.last_reachable=float(reachable)
        self.expected_v=float(v)
        self.speed_guard=(float(reachable),reserve)
        ceiling=max(0.,reachable-reserve)/max(gv,.01)
        levels=np.clip(np.minimum(intent*ratio,ceiling),floor,cap)
        # 最低原生请求始终是可优化的动作。掉压补偿不应同时抬高所有可选的低速动作。
        levels[-1]=floor
        desired=np.unique(levels)[::-1]
        if crossing and cap>=2.5:desired=np.r_[desired,max(floor,1.,.33*cap)]
        pace,off=(z.ravel()for z in np.meshgrid(desired,offsets,indexing='ij'))
        bank=None
        if self.sim:
            target=pace*gv
            high=np.minimum(.332,.105*pace)*gr
            low=-np.minimum(.170,.135*pace)*gr
            ang_tau=tr
        else:
            target=pace*gv
            high=np.asarray([steering(float(u),.6,model.turn_limit)for u in pace])*gr
            low=np.asarray([steering(float(u),-1.675,model.turn_limit)for u in pace])*gr
            ang_tau=tr
            fit=getattr(model,'steerfit',None)
            if hasattr(model,'table') and (v>0. or (hasattr(p,'time_target') and not seen)):
                fit=model.table
                fit.v=v
            if fit is not None and model.adapting and model.inverse:
                bank=fit.commands
                ang_tau,curve=fit.evaluate(gr,tr)
                high=np.interp(high/gr,bank,curve)
                low=np.interp(low/gr,bank,curve)
        # 由观测深度约束速度，不能在当前可见范围之外虚构道路。
        mx=np.maximum(v,target)
        if getattr(model.table,'ay',None):
            bound=model.table.ay/np.maximum(mx,.5)
            low=np.maximum(low,-bound);high=np.minimum(high,bound)
        stop=stopdist(mx,age,model.brake)
        # 每个控制周期都重算。以候选自己的速度和角速度传播位置。
        t_end=np.clip((min(p.x[-1],12.3)-v*age)/np.maximum(.75,.78*target+.22*v),1.2,6.)
        steps=28
        step=t_end/steps
        t=t_end[:,None]*np.arange(steps+1)[None,:]/steps
        x=np.zeros_like(t);y=x.copy();h=x.copy()
        x[:,0]=v*age;y[:,0]=.5*v*r*age**2;h[:,0]=r*age
        rates=np.full(len(pace),r,float);vel=np.full(len(pace),max(v,0.),float)
        active=np.ones(len(pace),bool)
        ar=-np.expm1(-step/ang_tau)
        av=1-np.exp(-step/tv)
        recording=getattr(self,'record_dynamics',False)
        applied=np.zeros_like(t) if recording else None
        strength=0.
        for o in seen:
            if .5<o.x<12 and abs(o.y-p.at(min(o.x,p.x[-1])))<room+1.1:strength=1.
        look=np.minimum(np.minimum(2.38+.54*mx,5.4),p.x[-1]-.04)
        # 末端只在有观测的区间追踪。最终一小段维持已算出的曲率。
        aim=None if oa_center else aperture(p,seen)
        if aim is not None:
            # 中间一条改成同时对准穿行位置和穿行方向的曲线。候选总数不增加。
            ax,ay,az,_=aim
            ca=math.cos(az);sa=math.sin(az)
            align=(off==0.)
        # 把最靠近车道轴的提议换成对准连续时间参考的提议，不额外增加数量。
        # 它不能改路边、不能跳过制动检查，也不指定偏移方向。
        guide=None
        if not oa_center and hasattr(p,'time_target') and aim is None and not seen and hasattr(p,'preference'):
            local_fit,width,_,record=p.preference
            c0,b0,k0=local_fit
            xs=np.arange(16.)
            guide=c0+(b0+.5*k0*xs)*xs+np.hypot(1.,b0+xs*k0)*p.time_target[0]
        lead=min(.7,.65*ang_tau) if self.sim else yaw_lead(model)
        if bank is not None:
            lead=(1.-fit.mass)*lead+fit.mass*max(0.,math.expm1(-.10/.44)/math.expm1(-.10/ang_tau)-1.)
        # 轮地速度持续失配时增加转向预瞄。按当下地速及转向滞后选择距离。
        look=np.minimum(p.x[-1]-.04,look+model.slip*mx*(ang_tau+.45))
        for i in range(steps):
            X,Y,H=x[:,i],y[:,i],h[:,i]
            f=X+look*np.cos(H)
            q=np.minimum(f,p.x[-1])
            dx=q-X
            # 提议位置随左右实测路缘变化。避免窄截面用统一米数造成整组轨迹压线。
            anchor=norm(q,p)
            space=np.maximum(0.,np.where(off>0.,np.interp(q,p.x,p.left)-anchor,anchor-np.interp(q,p.x,p.right))-BODY_W-.05)
            dy=anchor+off*np.minimum(1.,space/np.maximum(abs(off),room))-Y
            if guide is not None:
                destination=np.clip(np.interp(q,xs,guide),np.interp(q,p.x,p.right)+BODY_W,np.interp(q,p.x,p.left)-BODY_W)
                dy=np.where(off==0,destination-Y,dy)
            lat=dy*np.cos(H)-dx*np.sin(H)
            k=2*lat/np.maximum(.7,dx*dx+dy*dy)
            if aim is not None:
                ux=ax-X;uy=ay-Y
                ahead=ux*ca+uy*sa
                ext=np.maximum(0.,2.25-ahead)
                ux=ux+ext*ca;uy=uy+ext*sa
                bearing=np.arctan2(uy,ux)-H
                remaining=np.maximum(2.25,np.hypot(ux,uy))
                # 终端位置与方向约束下，三次曲线在车头处的线性化曲率。
                arc=(6*bearing-2*(az-H))/remaining
                k=np.where(align&(ahead>-.65),arc,k)
            rate=np.clip(np.maximum(vel,.75*target)*k,low,high)
            # 根据当前可观测的偏航趋势约束过冲。适用于轮速增益变化后的同一条路线。
            rate=np.clip(rate+lead*(rate-rates),low,high)
            if i==0:
                first=rate.copy()
                if not self.sim:
                    # 从地面目标角速度逆解原生命令，再把实际可下发的限幅结果带回预测。
                    native=np.interp(rate,curve,bank) if bank is not None else rate/gr
                    cmd=np.array([motion_command(float(a),float(b),self.last_rate,dt)for a,b in zip(pace,native)])
                    cmd=np.array([steering(float(a),float(b),model.turn_limit)for a,b in zip(pace,cmd)])
                    first=rate=np.interp(cmd,bank,curve) if bank is not None else cmd*gr
                else:cmd=first.copy()/gr
            else:rate=np.where(dx>.56*look,rate,kept)
            kept=rate
            if recording:applied[:,i]=np.interp(rate,curve,bank) if bank is not None else rate/gr
            new_v=vel+av*(target-vel)
            new_r=rates+ar*(rate-rates)
            # 车身一阶响应在本步的精确积分。在响应很快时，梯形积分会把半步滞后凭空加入预测。
            turn=rate*step-ang_tau*(new_r-rates)
            advance=target*step-tv*(new_v-vel)
            h[:,i+1]=H+turn
            x[:,i+1]=X+np.cos(H+.5*turn)*advance
            y[:,i+1]=Y+np.sin(H+.5*turn)*advance
            vel,rates=new_v,new_r
            if i==0 and fast27.NATIVE and not recording and guide is None:
                fast27.advance(p,x,y,h,room,BODY_W,tv,ang_tau,lead,aim,
                               step,target,low,high,look,off,vel,rates,kept,av,ar)
                break
        # 车身沿路缘法向检查。用标线切向与车头方向之差，不能在弯道把转角重复加成横向车宽。
        centre=norm(x,p)
        slope=(norm(x+.32,p)-norm(x-.32,p))/.64
        side=BODY_W+.04+np.abs(np.sin(h-np.arctan(slope)))*BODY_F
        side=np.where(x<p.x[0],BODY_W+.015,side)
        margin=np.minimum(np.interp(x,p.x,p.left)-y,y-np.interp(x,p.x,p.right))-side
        err=y-centre
        known=(x<=p.x[-1]+.01)&(x>=p.x[0])
        # 在车头和首个可见截面之间，沿已辨识坡度回溯；近处边缘压线由 surface 单独检查。
        gap=clearance(x,y,h,t+age,seen)
        visible=stop<=p.x[-1]+.01
        short=(x<=np.maximum(1.4,stop[:,None])+.06)
        valid=np.any(known,axis=1)&np.all(np.diff(x,axis=1)>0.,axis=1)
        base=visible&valid
        edge=np.min(np.where(known,margin,5.),axis=1)
        obstacle=gap.min(axis=1)
        # 任何类别都有可能临时停下。制动距离内同时保留当前观测位置和运动预测分支。
        # 仅检查沿候选的实际车身占用，和指定转向、指定道路一侧无关。
        if seen:
            # 每条候选使用自己保持命令后再归零的停车轨迹；不拿继续加速的轨迹当成停车轨迹。
            _,hold=contingency(p,seen,v,r,age,model,target,first,ang_tau,(x[0,0],y[0,0],h[0,0]),True)
            obstacle=np.minimum(obstacle,hold)
        hard=base&(edge>=0)&(obstacle>=0)
        # 有把握一直保留侧后方净空时，提前排除下一拍会进入盲区的擦边动作。
        # 没有这种余裕时仍按当前实测的硬约束选取。对动态目标不套用静止推断。
        if hard.any() and any(1.15<o.x<11.25 and o.hits>=5 and o.strong for o in seen):
            future=clearance(x,y,h,t+age,seen,True)
            future_min=np.minimum(future.min(axis=1),hold)
            reserve=hard&(future_min>=0)
            if reserve.any():
                hard=reserve
                gap=future
                obstacle=future_min
        # 要求有余量的候选优先保留。仅在确有更可控选择时排除明显无法满足当前曲率的前进动作。
        before_authority=hard.copy()
        if authority is not None and hard.any():
            peak,need,sense,vel_grid,curve_k=authority
            reserve=np.interp(target,vel_grid,curve_k)-need
            adequate=hard&(reserve>=-1.e-7)
            if adequate.any():
                hard=adequate
            elif need>max(curve_k):
                hard &= reserve>=np.max(reserve[hard])-1.e-7
        pace_guard=np.zeros(len(off),bool)
        use_short=False
        if not hard.any():
            # 远处冲突时仍须验证刹停距离内的车身和障碍净空。
            edge=np.min(np.where(known&short,margin,5.),axis=1)
            obstacle=np.min(np.where(short,gap,5.),axis=1)
            if seen:obstacle=np.minimum(obstacle,hold)
            # 低速也可能正好撞上从侧面进入的物体。用实际制动轨迹判候选，不按速度档删除一整排。
            backup_edge,backup_gap=contingency(p,seen,v,r,age,model,target,first,ang_tau,(x[0,0],y[0,0],h[0,0]))
            edge=np.minimum(edge,backup_edge)
            obstacle=np.minimum(obstacle,backup_gap)
            hard=base&(edge>=0)&(obstacle>=0)&np.any(known&short,axis=1)
            use_short=bool(hard.any())
        reason=np.select([~valid,~visible,edge<0,obstacle<0,pace_guard],['no_route','short_stopping_view','path_hits_edge','route_occupied','crossing_time'],'ok')
        # 诊断只读最终入选标记，计数不改变控制判决。每条被排除的路线只统计一次。
        reason[before_authority&~hard]='turn_limit'
        unexplained=(~hard)&(reason=='ok')
        reason[unexplained]='no_route'
        idx=np.flatnonzero(hard)
        if not len(idx):
            # 说明停车原因时也使用刚刚判决的两个实际过程。不能因一条本来就撞路缘的路线
            # 经过人形框而写成“行人挡路”，也不能用匀速直走替代真实的收油停车轨迹。
            possible=base&(edge>=0)&np.any(known&short,axis=1)
            blocked=possible&(obstacle<0.)
            why='short_stopping_view' if not np.any(visible)else ('route_occupied' if blocked.any()else 'path_hits_edge')
            block=[];facts=[]
            if why=='route_occupied':
                origin=(x[0,0],y[0,0],h[0,0])
                for ix,o in enumerate(seen):
                    if len(seen)==1:
                        moving=gap
                        stopping=backup_gap
                    else:
                        if o.x>np.max(x)+o.radius+1.5 and not getattr(o,'interval',()):continue
                        moving=clearance(x,y,h,t+age,[o])
                        _,stopping=contingency(p,[o],v,r,age,model,target,first,ang_tau,origin)
                    advance=blocked&np.any((moving<0.)&short,axis=1)
                    brake=blocked&(stopping<0.)
                    if (advance|brake).any():
                        block.append(ix)
                        facts.append(dict(track=ix,advance=int(advance.sum()),brake=int(brake.sum()),either=int((advance|brake).sum()),
                                          hidden=bool(getattr(o,'interval',()))))
            return None,why,dict(total=len(off),feasible=0,reasons=reason.tolist(),state=model.info(),eligible=[],
                                 conflicts=block,conflict_details=facts)
        # 供老师和排序网络使用的局部特征。禁用已筛除的行，不包含地图和场次标识。
        ids=(np.arange(1,5)*steps//4)
        den=max(.6,room)
        old=self.previous
        corner=(norm(6.,p)-2*norm(3.6,p)+norm(1.2,p))/5.76
        arc=np.cumsum(np.hypot(np.diff(x),np.diff(y)),axis=1)
        ends=x[:,-1]/t_end
        # 额外信息均来自本地已看见的运动。横跨障碍上一个动作若选错侧，仍允许换侧。
        dynamic=[q for q in seen if .0<q.x<p.x[-1]+.8 and abs(q.y-p.at(q.x))<room+1.35]
        cue=np.zeros((len(idx),9))
        if dynamic:
            obj=min(dynamic,key=lambda q:q.x)
            weight,vx,vy,acc=motion_hint(obj)
            row=np.arange(len(pace))
            k0=np.argmin(abs(x-obj.x),axis=1);ti=t[row,k0]
            a0,b0=forecast(obj,ti)
            rel=y[row,k0]-b0
            y0=obj.y-p.at(obj.x)
            cue=np.stack(np.broadcast_arrays(obj.x/12.,y0,vy,acc,weight,ti,rel,rel*vy,
                           np.abs(rel)-obj.radius-BODY_W),axis=1)[idx]
        data=np.stack(np.broadcast_arrays(
            off/den,abs(off)/den,off*corner,pace/cap,cap,v,r,gr,gv,cmd,cmd-self.last_rate,abs(cmd-self.last_rate),
            (off-old)/den,abs(off-old)/den,corner,room,ends,edge.clip(0,1.7),obstacle.clip(0,2.2),strength,
            np.maximum(.4-obstacle,0.)**2,np.maximum(.35-edge,0.)**2,abs(err[:,-1]-off),
            norm(1.35,p),norm(3.5,p),norm(6.,p),norm(9.,p),norm(11.,p),p.x[-1],
            *[err[:,i]for i in ids],*[np.minimum(2.,gap[:,i])for i in ids],
            *[h[:,i]for i in ids]),axis=1)[idx]
        data=np.column_stack([data,cue])
        if aim is not None:data[:,0]=np.where(align[idx],(ay-p.at(ax))/den,data[:,0])
        # 所有物体参加碰撞和刹停检查。只在原本可走的轨迹受阻时切换排序。
        cut=int(np.sum(base & (edge>=0) & ~hard))
        vulnerable=any(o.kind!=91 or getattr(o,'interval',()) or
                       abs(o.vy)>.21 or o.transverse>.27 for o in active_objects)
        avoid=bool(seen and (use_short or cut>0 or vulnerable or np.min(obstacle[idx])<PAD))
        result=dict(avoid=avoid,cut=cut,idx=idx,feature=data,off=off[idx],pace=pace[idx],cmd=cmd[idx],x=x[idx],y=y[idx],
                    h=h[idx],t=t[idx],edge=edge[idx],gap=obstacle[idx],stop=stop[idx],target=target[idx],
                    short=use_short,full_width=room,corner=corner,err=err[idx])
        info=dict(avoid=avoid,cut=cut,total=len(off),aperture=aim,feasible=len(idx),state=model.info(),eligible=idx.tolist(),prefix=use_short,
                  reasons=reason.tolist(),commands=np.column_stack([pace,cmd]).round(6).tolist())
        if recording:result['inputs']=applied[idx,:-1]
        return result,'ok',info

    def choose(self,p,seen,v,r,age,cap,dt,model):
        # 只在两侧外缘都有证据的范围内比较跨道方案。余下的单道观测不是另一侧边界。
        # 双道视野不够按当前速度停下时沿用完整旧检查，包括较远的单道约束。
        from .live import steer
        steer(self,p,seen,v,model)
        count=getattr(p,'paired_rows',len(p.x))
        if count<len(p.x) and (hasattr(p,'time_target') or getattr(p,'adjacent',False)):
            # 当前车速可以停下时，按各自速度筛选。最高档不可用不应影响其余档。
            if p.x[count-1]>=stopdist(v,age,model.brake):
                from copy import copy
                p=copy(p)
                for key in ('x','left','right','axis','left_seen','right_seen'):
                    setattr(p,key,getattr(p,key)[:count])
        # 未闭图时若两侧外缘都可见，以整幅通路的中线为采样原点。
        # 原车道分隔线仍交给建图；道路边界和障碍不改。
        if not getattr(p,'oa_center',False) and getattr(p,'adjacent',False) and count==len(p.x):
            from copy import copy
            p=copy(p)
            p.axis=.5*(p.left+p.right)
            p.width=float(np.median(p.left-p.right))
        d,why,info=self.propose(p,seen,v,r,age,cap,dt,model)
        info['plan_depth']=float(p.x[-1])
        if d is None:self.last_path=None;return None,why,info
        scores=self.score(d['feature'])
        if self.value is not None and isinstance(self.score,Score):
            scores,extra=self.value.rank(scores,d,p,seen,model,age)
            info.update(extra)
        if not np.isfinite(scores).all():raise ValueError('invalid route scores')
        from .continuity import consistent
        self.keep_current=False
        scores,quality=consistent(self,d,seen,v,r,dt,model,scores)
        info['continuity']=quality
        if getattr(p,"adjacent",False) and (count==len(p.x) or hasattr(p,'approach')):
            # 首圈在已观测宽度内按弯曲方向分配余量。圆弧上，偏向曲率一侧可节约 k*dy 比例的距离。
            # 对过大的横移加二次代价。直道回到整幅路面的中部，左右镜像无特殊方向约定。
            half=max(.1,.5*p.width-BODY_W-PAD)
            bend=float(np.tanh(self.mean_k*half*(p.x[-1]/half)**2)) if hasattr(self,"mean_k") else 0.
            position=np.clip(d['off']/half,-1.,1.)
            local=.60*bend
            # 同一计量下融合本帧过弯参考与跨圈优化器给出的车身横移。
            # 取车辆在转向与驱动响应期间实际可达的位置，避免远端目标突然切入。
            fused=local
            if hasattr(p,'time_target'):
                line,pace=p.time_target
                fit,width,goal,match=p.preference
                z=np.arange(len(line))
                look=max(1.,min(p.x[-1],v*(model.table.tau+model.tau[0])))
                plan=np.interp(look,z,line)/half
                conf=np.clip(match.get('alpha',0.),0.,1.)
                fused=(local+conf*plan)/(1.+conf)
            if hasattr(p,'approach'):
                destination,influence=p.approach
                # 当前可见范围可能只有近端双车道。最远端仍须通过原边界检查。
                fit=p.preference[0]
                z=min(p.x[min(count,len(p.x))-1],v*(model.table.tau+model.tau[0]))
                c,b,k=fit
                axis=(np.interp(z,p.x,p.axis)-c-z*(b+.5*z*k))/np.hypot(1.,b+k*z)
                fused=(1.-influence)*fused+influence*np.clip((destination-axis)/half,-1.,1.)
            miss=(position-fused)**2
            # 选相同速度下更适合过弯的位置。硬约束始终先行。
            speed=d['target']/max(1.,np.max(d['target']))
            natural=.5*speed-miss
            scores=scores+np.std(scores)*natural*3.
            info["bend"]=[bend,position.tolist(),float(fused)]
        if hasattr(p,'live'):
            # 比较已经通过车身、停车与路缘检查的短期实际预测位置。
            x,at,future,goal,w,kind=p.live
            c,b,k=p.preference[0]
            xx=d['x'];yy=d['y']
            progress=np.minimum(x,np.maximum(2.0,v*1.7))
            j=np.abs(xx-progress).argmin(axis=1)
            rows=np.arange(len(j));z=xx[rows,j]
            aim=(yy[rows,j]-c-z*(b+.5*k*z))/np.hypot(1.,b+k*z)
            reward=np.minimum(1.,d['gap'])-np.minimum(3.,abs(aim-goal))+.5*d['target']/max(1.,np.max(d['target']))
            scores=scores+w*np.std(scores)*reward
        j=int(np.argmax(scores))
        # Prefer a gentler first turn only among already proven routes at
        # the same speed. Never smooth the selected command after rollout.
        if (.45<v<2.15 and not self.sim and not d['avoid'] and not d['short']
                and not hasattr(p,'live') and len(scores)>1 and dt<=.2
                and abs(d['cmd'][j])>abs(self.last_rate)+.055 and abs(d['cmd'][j])>.12 and d['edge'][j]>.12
                and all(o.x>max(6.,d['stop'][j]+2.) for o in seen)):
            cmd=d['cmd']
            eligible=((d['pace']==d['pace'][j]) & (cmd*cmd[j]>0.)
                      & (abs(cmd)<=abs(cmd[j])) & (abs(cmd)>=max(.35*abs(cmd[j]),abs(self.last_rate)-.025)) & (d['gap']>=min(1.,d['gap'][j]))
                      & (d['edge']>=min(.30,d['edge'][j])))
            # Penalise large steering only when the turn is discretionary.
            # The comparison retains the original winner as a fallback.
            scale=float(np.std(scores))
            cost=np.minimum(abs(cmd),1.7)+.35*np.minimum(abs(cmd-self.last_rate),.4)
            ranked=np.where(eligible,scores-1.9*scale*cost,-np.inf)
            best=int(np.argmax(ranked))
            if best!=j:
                info['smooth']=[float(cmd[j]),float(cmd[best])]
                j=best
        self.expected_v=float(v+(model.gain[0]*d['pace'][j]-v)*(-np.expm1(-dt/max(.01,model.tau[0]))))
        info['guard']=self.speed_guard
        if self.keep_current:self.last_path=(d['x'][j].copy(),d['y'][j].copy(),float(v),float(r))
        req=(float(d['pace'][j]),float(d['cmd'][j]))
        self.last_speed,self.last_rate=req
        self.previous=float(d['off'][j])
        self.settled=True
        xy=np.stack([d['x'],d['y']],axis=2).round(3)
        limits=np.minimum(p.x[-1],np.maximum(1.4,d['stop'])+.06) if d['short'] else p.x[-1]
        lengths=np.sum(d['x']<=np.asarray(limits).reshape(-1,1),axis=1)
        pts=[row[:n].tolist()for row,n in zip(xy,lengths)]
        info.update(top_allowed=float(np.max(d['pace'])),estimated_speed=float(d['target'][j]),ref_ratio=float(model.base[0]/model.gain[0]),scores=scores.tolist(),choice=j,selected=int(d['idx'][j]),paths=pts,offset=self.previous,
                    stop_m=float(d['stop'][j]),margin_m=float(d['edge'][j]),gap_m=float(d['gap'][j]))
        if len(scores)>1:
            info['choice_delta']=float(scores[j]-np.partition(scores,-2)[-2])
        return (*req,pts[j]),why,info

def exposure_motion(ctrl,stamp,age,speed,yaw,dt):
    # 可用的轮速和陀螺是本拍到达时的测量。用缓存内的已知两端插值计算上张图到本张图的车体位移。
    # 无法覆盖时只回退到最近测量，不向车端提供仿真姿态或物体真值。
    t=stamp*1.e-9
    end=t+age
    history=getattr(ctrl,'measured',[])
    if dt>.30 or (history and end<=history[-1][0]):history=[]
    ctrl.measured=history=(history+[(end,speed,yaw)])[-18:]
    if len(history)<2 or history[0][0]>t-dt+.0001:return speed,yaw
    ts=np.asarray(history)
    q=[t-dt,*[x[0]for x in history if t-dt<x[0]<t],t]
    delta=np.diff(q)
    vals=[]
    for j in (1,2):
        v=np.interp(q,ts[:,0],ts[:,j])
        vals.append(float(.5*(v[:-1]+v[1:])@delta/dt))
    return vals

def control_step(ctrl,stamp,age,road,lane,det,speed,yaw,bgr):
    from .control import Decision,MAX_CAPTURE_AGE
    from .opti_oa import FieldOa,constrain_road
    if stamp<=ctrl.last_stamp or not 0<=age<=MAX_CAPTURE_AGE:
        ctrl.clean=0;return Decision('camera_expired')
    dt=(stamp-ctrl.last_stamp)*1e-9 if ctrl.last_stamp else .1
    ctrl.last_stamp=stamp
    if not math.isfinite(speed) or not math.isfinite(yaw):ctrl.clean=0;return Decision('state_unavailable')
    if speed<-.15 or speed>ctrl.target+.5 or abs(yaw)>1.35:
        ctrl.clean=0
        return Decision('moving_backwards' if speed<-.15 else 'over_speed' if speed>ctrl.target+.50 else 'high_yaw_rate')
    if dt>.30:
        ctrl.clean=0;ctrl.local=LocalRoad();ctrl.objects=Objects(ctrl.objects.admission);ctrl.planner.last_rate=0.;ctrl.planner.previous=0.
    avg_v,avg_r=exposure_motion(ctrl,stamp,age,speed,yaw,dt)
    seen=ctrl.objects.update(det,road,lane,bgr,dt,avg_v,avg_r)
    p,why=ctrl.local.get(stamp*1e-9,road,lane,bgr,avg_v,avg_r)
    d=Decision(why,path=p,seen=seen)
    if not hasattr(ctrl,'oa_planner'):ctrl.oa_planner=FieldOa()
    route,d.oa_view=ctrl.oa_planner.step(stamp,bgr,road,lane,det,ctrl.local.memory)
    oa_status=d.oa_view[0]['status']
    if why=='ok':
        route_road=constrain_road(p,route)
        if route_road is None:
            ctrl.clean=0
            ctrl.planner.last_speed=ctrl.planner.last_rate=0.
            d.reason='oa_no_checked_band' if not len(route) else 'oa_road_support_missing'
            d.report=dict(oa_status=oa_status)
            return d
        d.path=route_road
        selected,why,info=ctrl.planner.choose(route_road,seen,speed,yaw,age,ctrl.target,dt if ctrl.clean else 1.,ctrl.response)
        info.update(oa_status=oa_status,paths=[route.tolist()],choice=0)
        info.update(admission=ctrl.objects.audit,ground_review=ctrl.objects.review,occupancy=[dict(raw=int(o.raw_kind),label=int(o.kind),box=o.box,age=float(o.age),
                         via=o.origin,score=float(o.score),peak=float(o.peak),confirmed_ago=float(o.confirm_age),
                         prior=float(o.prior_radius),bound=float(o.radius),plane=float(o.support),x=float(o.x),y=float(o.y))for o in seen])
        counts={}
        for cause in info['reasons']:
            counts[cause]=counts.get(cause,0)+1
        info['reason_counts']=counts
        d.report=info;d.reason=why
        if selected:
            v,w,_=selected
            d.stop=info['stop_m'];d.points=tuple(tuple(q)for q in route[-3:])
            ctrl.clean+=1
            if ctrl.clean<2:d.reason='confirming_view'
            else:d.speed,d.yaw=v,w
            return d
        if why=='route_occupied':
            d.blockers=tuple(seen[i] for i in info['conflicts'])
            if d.blockers:d.reason={1:'person_ahead',3:'vehicle_ahead',91:'cone_ahead'}.get(min(o.kind for o in d.blockers),'route_occupied')
    ctrl.clean=0
    ctrl.planner.last_rate=0.
    return d
