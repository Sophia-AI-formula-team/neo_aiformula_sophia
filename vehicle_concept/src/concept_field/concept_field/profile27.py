"""仅用已经发出的自动指令、轮速和陀螺更新短期车况。无传感器则保持先验。"""
from pathlib import Path
import math, json, struct
from collections import deque
from .response import Response, RPM, decode
from .steerfit import SteeringCurve
import numpy as np

def clip(x,a,b):return min(b,max(a,x))

class Profile(Response):
    def __init__(self,prior=None,sim=False):
        p=prior or json.loads(Path(__file__).with_name('profile27.json').read_bytes())
        super().__init__(p)
        self.tau0=self.tau.copy()
        self.steerfit=SteeringCurve(self.base[1],self.tau[1])
        self.decel0=float(p.get('brake_fit',p['brake']))
        if not .25<=self.decel0<=3.8:raise ValueError('invalid coast response')
        self.decel=self.decel0
        self.brake_limit=self.brake
        self.sim=sim
        self.adapting=True
        self.inverse=True
        self.brakes=0
        self.excitation=[]
        from .bank import Bank
        self.table=Bank()
        self.held=0.
        self.min_command=.8
        self.turn_limit=.40
        self.side=0
        self.coast=deque(maxlen=12)
        self.last_brake_fit=None
        self.coast_events=0
        self.coast_bound=self.brake_limit
        self.last_ref=[None,None]
        self.recent=[0.,0.]
        self.tau_count=[0,0]
        self.suspect=[0.,0.]
        self.var=[.026,.033]
        self.errors=[0.,0.]
        self.ready=[False,False]
        self.buf=deque(maxlen=90)
        self.measurements=deque(maxlen=12)
        self.transient=deque(maxlen=28)
        self.last_window=False
        self.last_update=0
        self.last_fault=''
        self.last_mode='prior'

    def configure(self,cap,mode,reference):
        if mode not in ('fixed','estimate','adaptive') or not (.8<=reference<=cap):
            raise ValueError('invalid trial mode or reference')
        self.command_cap=float(cap)
        self.reference=float(reference)
        self.adapting=mode!='fixed'
        self.inverse=mode=='adaptive'

    def predict(self,x,u,dt):
        if u[0]==0 and u[1]==0:
            return np.array([max(0.,x[0]-self.decel*dt),x[1]*math.exp(-dt/.26)])
        z=super().predict(x,u,dt)
        if self.steerfit.mass>0 and self.adapting and not self.sim:
            tau,curve=self.steerfit.evaluate(self.gain[1],self.tau[1])
            w=np.interp(u[1],self.steerfit.commands,curve)
            z[1]=x[1]+(w-x[1])*(-math.expm1(-dt/tau))
        return z

    def interrupt(self,keep_zero=False):
        if not keep_zero:self.coast.clear()
        self.transient.clear()
        self.last_window=False
        self.last_ref=[None,None]
        self.recent=[0.,0.]
        self.suspect=[0.,0.]

    def pause(self):
        super().pause()
        self.measurements.clear()
        self.coast.clear()
        self.interrupt()
        self.last_mode='paused'

    def _turn_window(self,x,u,dt,y):
        # 多次小转向也可以辨识滞后。对每一小段的一阶响应积分，经中点公式：
        # (x+y)*dt/2 = gain*u*dt - tau*(y-x)。先消去比例系数再估时间常数。
        # 仅在转弯指令发生变化，且存在互不共线的观测时更新。
        if self.sim and self.tau0[1]<.28:return
        self.transient.append((u*dt,(x-y),.5*(x+y)*dt))
        self.last_window=not self.last_window
        if len(self.transient)<12 or self.last_window:return
        m=np.asarray(self.transient)
        block=len(m)//4
        a,b,c=m[-4*block:].reshape(-1,4,3).sum(axis=1).T
        den=float(a@a)
        if den<.00045 or float(np.ptp(a))<.022:return
        # 消掉和输入共线的分量。有效瞬态过小、命令缺乏变化或高噪声时维持先验。
        direction=b-a*(a@b/den);w=direction@direction
        if w<.000092:return
        tau=float(direction@c/w)
        if not .46*self.tau0[1]<tau<1.8*self.tau0[1]:return
        gain=float(a@(c-tau*b)/den)
        if not .55*self.base[1]<gain<1.5*self.base[1]:return
        if np.linalg.norm(c-gain*a-tau*b)>.19*max(.025,np.linalg.norm(c)):return
        k=.18*w/(w+.00024)
        self.tau[1]=clip(self.tau[1]+k*(tau-self.tau[1]),.54*self.tau0[1],min(1.96,1.60*self.tau0[1]))
        self.tau_count[1]+=1

    def _release(self,start,stop,dt):
        # 在连续零速命令的同一段内，用多点斜率辨识减速。绝不把完全停下后的平段参与拟合。
        # 单个轮速跳点只能影响原有的限幅慢更新。跨段、轮滑式跳变或缺测都不能做快速校准。
        z=self.coast
        if not z or abs(z[-1][1]-start)>.0001:
            z.clear();z.append((0.,start))
        z.append((z[-1][0]+dt,stop))
        if len(z)<4 or z[-1][0]-z[0][0]<.235:return
        t,v=np.asarray(z).T
        x=t-np.mean(t)
        a=float(-x@v/(x@x))
        resid=v-np.mean(v)+a*x
        scatter=float(np.sqrt(resid@resid/max(1,len(t)-2)))
        if not (.28<a<3.6 and np.max(abs(resid))<.032 and scatter<.021 and v[0]-v[-1]>.125):return
        if len(z)==4:self.coast_events+=1
        lo=max(.25,a-1.64*max(scatter,.006)/math.sqrt(float(x@x)))
        self.last_brake_fit=(a,lo)
        # 快估只用于延长刹停检查，保留慢估计用于预测。
        # 不会因为一次量到很强的制动就把原停车距离缩短。弱制动证据本场保持。
        self.coast_bound=min(self.coast_bound,lo)

    def learn(self,x,u,dt,y):
        if not self.adapting:return
        # 前后两次已到达的测量，只在完整、同源的动作窗口更新。对转向和制动分开积累证据。
        if not (.078<=dt<=.225 and all(math.isfinite(a)for z in (x,y,u)for a in z)):self.interrupt();return
        if min(x[0],y[0])<-.03 or max(x[0],y[0])>8. or max(abs(x[1]),abs(y[1]))>1.5:self.interrupt();return
        # 只积累已经观察到的接近满舵的持续动作。给整圈教师用，局部控制仍逐拍更新。
        side=int(np.sign(u[1])) if abs(u[1])>=.9*.6 else 0
        self.held=(self.held if self.side==side else 0.)+dt
        self.side=side
        if side and self.held>=.29 and y[0]>=.8*self.reference*self.base[0] and side*y[1]>0.:
            self.excitation.append((side,y[1],self.steerfit.tau,self.steerfit.mass))
        if u[0]>0:self.table.observe(x[0],u[1],x[1],y[1])
        self.last_mode='observe'
        if u[0]==0 and u[1]==0:
            self.interrupt(keep_zero=True)
            if x[0]<.4 or y[0]<.10:self.coast.clear();return
            a=(x[0]-y[0])/dt
            if not .08<a<4.5:self.coast.clear();return
            self.decel=clip(self.decel+.18*clip(a-self.decel,-.95,.95),.25,3.6)
            # 观测到更强的零指令减速不能缩短原有停车检查，只允许出现弱制动证据时延长。
            self._release(x[0],y[0],dt)
            self.brake=min(self.coast_bound,self.brake_limit,self.decel)
            self.brakes+=1
            self.last_mode='brake'
            return
        self.coast.clear()
        if not .55<=u[0]<=6. or min(y[0],x[0])<.28:
            self.interrupt();return
        if not self.sim:self.steerfit.update(x[1],u[1],dt,y[1],self.gain[1],self.tau[1])
        self._turn_window(x[1],u[1],dt,y[1])
        for i in (0,1):
            g=float(self.gain[i]);a=float(self.tau[i])
            s=float(x[i]);to=float(y[i]);request=float(u[i])
            first=self.last_ref[i]is None
            jump=not first and abs(self.last_ref[i]-request)>(.15,.085)[i]
            self.last_ref[i]=request
            self.recent[i]=(.0 if first else .50 if jump else max(0.,self.recent[i]-dt))
            h=-math.expm1(-dt/a)
            delta=request*g-s;err=(to-s)-h*delta
            self.errors[i]=err
            if abs(err)>(.46,.35)[i]:continue
            # 主要在命令切换、回正时识别快慢。恒定命令下先识别稳态比例，避免两个参数互相抵消。
            if self.recent[i]>0 and abs(delta)>(.31,.14)[i] and abs((to-s)/max(dt,.01))>(.16,.06)[i] and (to-s)*delta>0.:
                der=-dt/a*(1.-h)*delta
                change=.135*der*err/(der*der+(.073,.041)[i]**2)
                self.tau[i]=clip(a*math.exp(clip(change,-.052,.052)),max(.07,.54*self.tau0[i]),min(1.96,1.60*self.tau0[i]))
                self.tau_count[i]+=1
                self.last_mode='transient'
                continue
            if abs(request)<(.55,.095)[i] or self.recent[i]>.24:continue
            # 限制极短、过期或孤立异常的影响。连续同向创新才增加跟踪增益，离线先验仍限定范围。
            grad=h*request
            noise=(.048,.024)[i]
            self.suspect[i]=clip(.74*self.suspect[i]+clip(err/noise,-2.,2.)*math.copysign(1.,grad),-6.,6.)
            p=min(.14,self.var[i]/.985+.0003)
            if abs(self.suspect[i])>=2.3:p=max(p,.054)
            k=p*grad/(noise**2+p*grad**2)
            self.var[i]=max(.0003,(1.-k*grad)*p)
            step=clip(k*err,-.055,.055)
            self.gain[i]=clip(g+step,.62*self.base[i],1.38*self.base[i])
            self.updates[i]+=1
            self.ready[i]=self.updates[i]>=3
            self.last_mode='driving'

    def feed(self,seq,t,u):
        # 仿真和车端共用这条时间线。传入下发层已经接受的原生请求的等效值。
        if seq<=self.last:return
        if seq!=self.last+1 or t<=self.latest or (self.latest and t-self.latest>110_000_000):
            self.pause()
        self.latest=t;self.last=seq;self.enabled=True
        self.buf.append((t,*u))

    def gate(self,d):
        if not self.adapting:return
        if not(d['field']=='C'and d['output_enabled']and not d['manual_held']and not d['paused']and
               not d['estop'] and d['state_fresh'] and d['joy_fresh'] and d['auto_fresh']):
            self.pause()
            # 不能在恢复后把停机之前的旧命令重新纳入窗口。
            if d.get('drive_history'):self.last=max(self.last,int(d['drive_history'][-1][0]))
            return
        for seq,t,s,auto in d['drive_history']:
            if seq<=self.last:continue
            r,l=struct.unpack('<ii',bytes.fromhex(s))
            if not auto or min(r,l)<0 or max(r,l)>600:
                self.pause()
                self.last=seq
                continue
            self.feed(seq,t,decode(r,l))

    def observe(self,record,now):
        if not self.enabled or not record or not 0<=now-self.latest<=160_000_000:
            self.prev=None;self.measurements.clear();self.interrupt();return
        w,r=record['wheel_source_ns'],record['gyro_source_ns']
        if not record['valid'] or abs(w-r)>55_000_000 or not 0<=now-max(w,r)<=150_000_000 or now-min(w,r)>200_000_000:
            self.prev=None;self.measurements.clear();self.interrupt();return
        y=((record['rightRpm']+record['leftRpm'])*.5*RPM,record['gyro'])
        if not all(map(math.isfinite,y)):return
        self.record(min(w,r),y)

    def record(self,t,y):
        if not self.enabled or (self.measurements and self.measurements[-1][0]>=t) or (self.prev and t<=self.prev[0]):return
        self.measurements.append((t,y))
        while self.measurements:
            t,y=self.measurements[0]
            # 门控状态上报和测量异步。只在指令覆盖这段观测时学习，绝不用后一拍的目标解释上一拍。
            if self.latest<t-40_000_000:break
            self.measurements.popleft()
            if self.prev is None:self.prev=(t,y);continue
            t0,x=self.prev
            if t-t0<80_000_000:continue
            self.prev=(t,y)
            if t-t0>225_000_000:self.interrupt();continue
            # 零阶保持。边界处 t 的下一个动作不属于 [t0,t)。
            prior=next((r for r in reversed(self.buf) if r[0]<=t0),None)
            if prior is None or t0-prior[0]>65_000_000:self.interrupt();continue
            samples=[prior]+[r for r in self.buf if t0<r[0]<t]
            if t-samples[-1][0]>(110_000_000 if self.sim else 65_000_000):self.interrupt();continue
            if any(abs(v-prior[1])>.09 or abs(w-prior[2])>.10 for _,v,w in samples):
                self.interrupt();continue
            self.learn(x,prior[1:],(t-t0)*1e-9,y)
            self.last_update=t

    def info(self):
        ts,curve=self.steerfit.evaluate(self.gain[1],self.tau[1])
        return dict(super().info(),steering_fit=[self.steerfit.mass,float(ts),*curve[::20].tolist()],adapting=self.adapting,inverse=self.inverse,reference=getattr(self,'reference',None),brake_fit=float(self.decel),brake_updates=self.brakes,coast_events=self.coast_events,coast_floor=self.coast_bound,last_brake_fit=self.last_brake_fit,
              tau_updates=list(self.tau_count),last_mode=self.last_mode,innovation=list(self.errors),
              last_update_ns=self.last_update,ref_gain=self.base.tolist(),ready=list(self.ready))
