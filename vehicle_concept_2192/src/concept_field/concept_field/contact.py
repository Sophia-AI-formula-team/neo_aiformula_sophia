"""10 Hz 因果估计。正偏航向左。表中只存干燥路面先验和原车慢修正。"""
import math
import numpy as np
from collections import deque
from .history import Predictor

class Contact:
    def __init__(self):
        self.yaw_gain=np.ones(2)
        self.latent=0.
        self.delay=0.
        self.coast=deque(maxlen=6)
        self.bhat=None
        self.fit_count=0
        self.last=None
        self.err=0.
        self.net=Predictor()
        self.fit=np.zeros(3)
        self.last_ref=0.
    def update(self,m,v,w,u,obs):
        tab=m.table
        features=self.net.features(tab,v,w,u,obs)
        delta=self.net.estimate(features)
        raw=tab.predict(v)+tab.errors
        nominal=float(m.brake)
        now=obs['visual']
        if self.last is not None and u is not None:
            old,prev,bank,z=self.last
            sign=int(w>=0.)
            bound=abs(float(bank[-1 if sign else 0]))
            ref=float(np.interp(u[1],tab.commands,bank))
            pred=tab.a*prev+(1.-tab.a)*ref
            self.err=w-pred
            # 只有正常响应表不能解释的偏航，才建立暂时的独立左右残差。
            excess=max(0.,abs(w)-bound-.025) if v>1.45 else 0.
            self.latent*=math.exp(-.1/4.)
            self.yaw_gain=1.+(self.yaw_gain-1.)*math.exp(-.1/5.)
            if excess and w*ref>0 and abs(ref)>.053:
                ratio=min(3.2,abs(w/ref))
                self.yaw_gain[sign]+= .58*(ratio-self.yaw_gain[sign])
                self.latent=max(self.latent,min(1.,excess/max(.04,.75*bound)))
            # 反打后残留角速度相对预期衰减的比例，估回正滞后。
            self.delay*=math.exp(-.1/2.5)
            if self.latent>0 and abs(prev)>.07 and abs(prev-ref)>.08 and (prev-ref)*prev>0:
                residual=(w-ref)/(prev-ref)
                self.delay=max(self.delay,min(.42,max(0.,-.1/math.log(min(.81,max(.05,residual)))-tab.tau)))
            # 在连续可见的零指令减速段用视觉地速估计真实减速度；开油即断窗。
            if u[0]==0 and u[1]==0 and now is not None and z is not None and now>.18:
                self.coast.append(now)
                if len(self.coast)>=4:
                    # 从可见的速度衰减分离线性阻力和零速外推项。低速段不再沿用高速减速度。
                    drag=.08
                    y=np.array(self.coast)
                    ts=.1*np.arange(len(y))
                    h=ts-ts.mean()
                    decel=float(-(h@y)/(h@h))
                    intercept=decel-drag*float(y.mean())
                    if .12<intercept<4.:
                        # 利用小窗内中间点与拟合直线的偏差，为停车检查保留估速余量。
                        sigma=float(np.linalg.norm(y-y.mean()+decel*h)/math.sqrt((len(y)-2)*(h@h)))
                        self.floor=max(.12,intercept-max(.015,sigma))
                        self.fit_count+=1
            else:self.coast.clear()
        if self.fit_count:
            # 积分 v/(b+d*v) 得制动距离，再换算成现有停车检查的等效减速度。
            drag=.08
            x=max(.01,v)*drag/self.floor
            self.bhat=self.floor*x*x/(2*(x-math.log1p(x)))
            obs.update(residual_brake=self.floor)
        self.last=v,w,raw.copy(),now
        risk=self.latent
        # 高偏航时给转向留出制动力余量。视觉制动证据只能延长原有停车检查。
        m.brake=min(nominal,1.0*self.bhat if self.bhat else nominal)*math.sqrt(1.-.28*risk**2)
        # 无偏差时保持物理表。只学习相对纠正，角速度和滞后保持有界。
        blend=min(1.,risk/.38)
        # 转向指令与陀螺运动共同提供方向激励。没有左转信息时不改写左增益，反之亦然。
        ref=float(np.interp(u[1],tab.commands,raw)) if u is not None else 0.
        side=np.array([-1.,1.])
        active=np.minimum(1.,np.maximum(0.,side*ref)/.12)*np.minimum(1.,np.maximum(0.,side*w)/.10)
        impulse=min(1.,abs(ref-self.last_ref)/.05+abs(self.err)/.09)
        self.last_ref=ref
        # 网络建议作为有限记忆内的残差证据，保留物理突变响应的原始速度。
        weight=np.r_[active,impulse]
        self.fit*=math.exp(-.1/1.7)
        self.fit+=(1.-np.exp(-.1*weight/.32))*(delta-self.fit)
        delta=self.fit.copy()
        gains=np.clip(self.yaw_gain*np.exp(.32*delta[:2]*blend),.75,3.2)
        lag=max(.17*risk,self.delay)
        tau=min(.485,max(tab.tau,tab.tau+lag+.10*delta[2]*blend))
        tab.scales=gains
        tab.lag=tau-tab.tau
        obs.update(prior_gain=self.yaw_gain.tolist(),prior_lag=lag,network_delta=delta.tolist(),blend=blend)
        # 限制横向加速度需求，按当下偏航对应的曲率反求车速。
        tab.ay=6.-5.18*risk
        limit=max(1.5,math.sqrt(tab.ay*max(.1,v)/max(.02,abs(w))))
        m.max_ground=min(m.max_ground,limit)
        m.slip=max(m.slip,risk)
        obs.update(gyro_error=self.err,over=risk,yaw_scales=tab.scales.tolist(),lag=tab.lag,ay=tab.ay,brake_eff=m.brake,brake_prev=nominal,brake_est=self.bhat,brake_windows=self.fit_count,limit=m.max_ground)
        return nominal
