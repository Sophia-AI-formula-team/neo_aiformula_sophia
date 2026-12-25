"""C 的运动预测。只用带时间戳的自动输出及随后到达的轮速、陀螺。"""
import json,math,struct
from pathlib import Path
from collections import deque
import numpy as np

RPM=math.tau*.127/60

def decode(right,left):
    # 反解随包 motor_controller 对目标转速的增益、齿比、死区和左右非对称转向变换。
    def velocity(r,a,b):
        return math.copysign(max(0.,abs(r)*RPM/1.1-.127*b)*a,r)
    r=velocity(right,.834,2.76)
    l=velocity(left,.844,2.81)
    d=(r-l)/.6
    w=0. if abs(d)<.065 else (1.53908994/(1.+math.exp(-3.15496243*(d-3.36664054)))+.0621119
                         if d>0 else 1.68283261/(1.+math.exp(-2.91627673*(d+3.22124235)))-1.6954783)
    return .5*(r+l),w

class Response:
    def __init__(self,prior=None):
        p=prior or json.loads(Path(__file__).with_name('vehicle.json').read_text())
        self.base=np.array(p['gain'],float)
        self.tau=np.array(p['tau'],float)
        self.brake=min(1.1,float(p['brake']))
        if self.base.shape!=(2,) or self.tau.shape!=(2,) or not np.all((self.base>.1)&(self.base<3)&(self.tau>0)&(self.tau<2)) or not .15<=self.brake<=1.1:
            raise ValueError('invalid vehicle model')
        self.gain=self.base.copy()
        self.updates=[0,0]
        self.buf=deque(maxlen=100)
        self.enabled=False
        self.prev=None
        self.last=0
        self.latest=0

    def predict(self,x,u,dt):
        a=-np.expm1(-dt/self.tau)
        return (1.-a)*np.asarray(x)+a*self.gain*np.asarray(u)

    def learn(self,x,u,dt,y):
        # 局部有界的归一化创新。低速死区、无差速激励与归零不允许改变增益。
        if min(x[0],y[0])<.28 or not .55<=u[0]<=1.75 or not .095<=dt<=.25:return
        a=-np.expm1(-dt/self.tau)
        delta=(np.asarray(y)-self.predict(x,u,dt))
        for j,threshold in enumerate((.55,.10)):
            if abs(u[j])<threshold or abs(delta[j])>(.48,.36)[j]:continue
            grad=a[j]*u[j]
            change=.20*grad*delta[j]/(grad**2+(.06,.04)[j]**2)
            self.gain[j]=max(.65*self.base[j],min(1.35*self.base[j],self.gain[j]+max(-.055,min(.055,change))))
            self.updates[j]+=1

    def pause(self):
        self.prev=None
        self.buf.clear()
        self.enabled=False
        self.latest=0

    def gate(self,d):
        if not (d['field']=='C' and d['output_enabled'] and not d['manual_held'] and not d['paused'] and
                not d['estop'] and d['state_fresh'] and d['joy_fresh'] and d['auto_fresh']):
            self.pause()
            return
        for seq,t,hexstr,auto in d['drive_history']:
            if seq<=self.last:continue
            if seq!=self.last+1 or t<=self.latest or t-self.latest>100_000_000:self.pause()
            self.last=seq
            r,l=struct.unpack('<ii',bytes.fromhex(hexstr))
            if not auto or min(r,l)<0 or max(r,l)>600 or r+l==0:
                self.pause()
                continue
            self.latest=t
            self.enabled=True
            self.buf.append((t,*decode(r,l)))

    def observe(self,record,now):
        if not self.enabled or not record or not 0<=now-self.latest<=160_000_000:
            self.prev=None
            return
        w,r=record['wheel_source_ns'],record['gyro_source_ns']
        if not record['valid'] or abs(w-r)>55_000_000 or not 0<=now-max(w,r)<=150_000_000:return
        t=min(w,r)
        y=((record['rightRpm']+record['leftRpm'])*.5*RPM,record['gyro'])
        if not all(map(math.isfinite,y)):return
        if self.prev is None:self.prev=(t,y);return
        t0,x=self.prev
        if t-t0<100_000_000:return
        self.prev=(t,y)
        rows=[row for row in self.buf if t0-65_000_000<=row[0]<=t]
        if not rows or rows[0][0]>t0 or t-rows[-1][0]>65_000_000:return
        commands=np.asarray(rows)[:,1:]
        if np.any(np.ptp(commands,axis=0)>[.10,.09]):return
        self.learn(x,commands.mean(axis=0),(t-t0)*1e-9,y)

    def info(self):
        return dict(gain=self.gain.tolist(),updates=list(self.updates),tau=self.tau.tolist(),
                    brake=self.brake,learning=self.enabled)
