"""从已执行指令、里程计辨识有滞后的非线性转向响应。无图像、地图或仿真类型输入。"""
import math
from collections import deque
import numpy as np

class SteeringCurve:
    # 同一车辆共享时间常数，两个转向分别拟合。包含线性特例、饱和项和小角度灵敏项。
    commands=np.r_[np.linspace(-.60,-.035,40),0.,np.linspace(.068,.60,40)]
    def __init__(self,prior_gain,prior_tau):
        self.g0=float(prior_gain)
        self.t0=float(prior_tau)
        self.history=deque(maxlen=96)
        self.taus=np.unique(np.r_[self.t0,np.geomspace(.04,2.8,24)])
        self.counter=0
        self.mass=0.
        self.tau=self.t0
        self.curve=self.g0*self.commands
        self.grid=self.basis(abs(self.commands))
        self.last_error=0.
        self.prev_error=0.
        self.evidence=-6.
        self.errors=deque(maxlen=55)
    @staticmethod
    def basis(z):
        return np.stack((z,np.log1p(12*z)/math.log(8.2),np.tanh(16*z)),axis=-1)
    def reset_history(self):
        self.history.clear()
        self.errors.clear()
    def update(self,x,u,dt,y,gain,tau):
        # 残差一律在看到标签前预测。证据低时使用原有线性模型，不以孤立脉冲判定变化。
        lo=math.exp(-dt/tau)
        self.prev_error=float(y-lo*x-(1-lo)*u*gain)
        z=math.exp(-dt/self.tau)
        self.last_error=float(y-z*x-(1-z)*np.interp(u,self.commands,self.curve))
        self.errors.append((min(.14,abs(self.prev_error)),min(.14,abs(self.last_error))))
        self.history.append((x,u,dt,y))
        self.counter+=1
        if self.counter%2 or len(self.history)<6:return
        a=np.asarray(self.history)
        X,U,T,Y=a.T
        w=np.exp((np.cumsum(T)-T.sum())/5.)
        # 对每个滞后假设分别回归稳态关系，不把转弯尚未完成错当作转向能力很小。
        r=np.exp(-T[None,:]/self.taus[:,None])
        e=Y[None,:]-r*X[None,:];f=1.-r
        sigma=.012
        design=self.basis(np.abs(U))
        prior=np.array([self.g0,0.,0.])
        precision=(sigma/np.array([.68,.30,.15]))**2
        loss=np.sum(w*e**2,axis=1)
        loss+=(sigma*1.05*np.log(self.taus/self.t0))**2
        coefs=[]
        for neg in (True,False):
            use=((U<0) if neg else (U>0))
            b=design[use]
            if not len(b):
                coefs.append(np.broadcast_to(prior,(len(self.taus),3)));continue
            d=(-1 if neg else 1)*f[:,use,None]*b
            obs=e[:,use]
            mat=d.swapaxes(1,2)*w[use][None,None,:]
            gram=mat@d+np.diag(precision)
            rhs=mat@obs[:,:,None]+(precision*prior)[None,:,None]
            sol=np.linalg.solve(gram,rhs)[:,:,0]
            # 非负单调约束在输出曲线上投影，避免外推反向或放大不曾见过的动力。
            resid=obs-(d@sol[:,:,None])[:,:,0]
            loss+=np.sum((resid**2-obs**2)*w[use],axis=1)+np.sum(precision*(sol-prior)**2,axis=1)
            coefs.append(sol)
        prob=np.exp(-.5*(loss-loss.min())/sigma**2);prob/=prob.sum()
        self.tau=float(prob@self.taus)
        left,right=[prob@v for v in coefs]
        curve=np.r_[-np.maximum.accumulate((self.grid[:40]@left)[::-1])[::-1],0.,np.maximum.accumulate(self.grid[41:]@right)]
        # 非负斜率，限制模型外推。实际指令仍经过独立的转向/轮速约束。
        self.curve=np.sign(self.commands)*np.clip(abs(curve),.03*abs(self.commands),1.50*abs(self.commands)+.055)
        errs=np.array(self.errors)
        scale=np.exp(np.arange(1-len(errs),1)/32.)
        self.evidence=-5.+float(scale@np.clip((errs[:,0]**2-errs[:,1]**2)/(2*sigma**2),-2.,2.))
        # 恒定输入不足以辨识整条曲线。按指令变化所提供的独立信息量连续混合。
        variation=float(np.sum(w*(U-np.average(U,weights=w))**2))
        self.mass=float(variation/(variation+.035**2)/(1.+math.exp(-max(-30.,min(30.,self.evidence)))))
    def evaluate(self,gain,tau):
        a=self.mass
        # 按事前预测证据进行模型平均，在加权前后都保持单调且过原点。
        return (1-a)*tau+a*self.tau,(1-a)*gain*self.commands+a*self.curve
