"""仅在连续看见同一个实体且运动可辨识时，预测横穿期间的占用。无场地时刻、频率或物体 ID 输入。"""
import math
import numpy as np
from dataclasses import dataclass,replace

@dataclass(frozen=True)
class Crossing:
    dx:float
    dy:float
    c:float
    s:float
    freq:float
    scatter:float
    age:float=0.
    path:tuple=()
    spread:tuple=()
    def advance(self,dt,cos,sin):
        return replace(self,dx=cos*self.dx+sin*self.dy,dy=cos*self.dy-sin*self.dx,age=self.age+dt)
    def offset(self,t):
        # 在预测中只使用已观测物体相对当前时刻的位移，当前时刻始终保留它的全部实测占地。
        if self.path:
            return np.interp(t+self.age,FUTURE,self.path)-float(np.interp(self.age,FUTURE,self.path))
        w=self.freq
        phi=w*self.age
        a=w*np.minimum(t+self.age,5.)
        return self.c*(np.cos(a)-math.cos(phi))+self.s*(np.sin(a)-math.sin(phi))
    def speed(self):
        if self.path:return float(self.offset(.05)/.05)
        a=self.age*self.freq
        return self.freq*(-self.c*math.sin(a)+self.s*math.cos(a))
    def error(self,t):
        if self.spread:
            # 对不同未来时刻分别估计离散程度，不能把两秒后的分歧直接算在脚下。
            return np.minimum(.42,np.interp(t,FUTURE,self.spread)+.022*t*t)
        return np.minimum(.42,self.scatter*(1.+.65*t)+.022*t*t)

FUTURE=np.arange(0.,5.01,.10)

def fit(history):
    """比较匀速运动和多个频率的平滑折返模型。距离方向与视线横向按不同测量方差加权。"""
    if len(history)<23 or history[0][0]<2.85 or history[-1][0]>.05:return None
    age,x,y,rx,ry,sig,perp=np.asarray(history).T
    if np.max(-np.diff(age))>.65 or np.ptp(y)<.59:return None
    # 框底一像素的误差在远处能改变一米纵深。先按视线分解，避免错误地判成纵向来回跑。
    a=np.hypot(sig,.028*age)
    b=np.sqrt(perp*perp+(.019*age)**2+.027**2)
    ux=rx/a;uy=ry/a;vx=-ry/b;vy=rx/b
    x=x-x[-1];y=y-y[-1]
    t=-age;n=len(t)
    target=np.r_[ux*x+uy*y,vx*x+vy*y]
    omega=np.linspace(.24,1.52,25)
    phase=omega[:,None]*t
    # 形式相同的设计矩阵，第一行是假设匀速。对比时消去相同的位置自由度。
    basis=np.empty((len(omega)+1,n,3))
    basis[:,:,0]=1.
    basis[0,:,1]=t;basis[0,:,2]=0.
    basis[1:,:,1]=np.cos(phase)-1.;basis[1:,:,2]=np.sin(phase)
    A=np.empty((len(basis),n*2,6))
    A[:,:n,:3]=basis*ux[:,None]
    A[:,:n,3:]=basis*uy[:,None]
    A[:,n:,:3]=basis*vx[:,None]
    A[:,n:,3:]=basis*vy[:,None]
    At=A.transpose(0,2,1)
    ridge=np.diag([.01,1.,1.,.01,1.,1.])
    B=np.linalg.solve(At@A+ridge,At@target[:,None])[:,:,0]
    r=(A@B[:,:,None])[:,:,0]-target
    merit=np.sum(np.log1p(.5*r*r)*2,axis=1)
    # 每个模型的稳定性由这一段历史决定。频率和两个额外幅度要承担自由度代价。
    penal=3.*math.log(2.*n)
    costs=merit[1:]+penal
    i=int(np.argmin(costs))
    if costs[i]>=merit[0]:return None
    # 有效横穿方向与局部车道坐标无关。两轴的联合振幅给出主轴。
    U=B[i+1,[1,4]];V=B[i+1,[2,5]]
    S=np.outer(U,U)+np.outer(V,V)
    lam,D=np.linalg.eigh(S);axis=D[:,1]
    if lam[1]<3.5*max(.001,lam[0]) or abs(axis[1])<.55:return None
    amp=math.sqrt(lam[1]);w=omega[i]
    if not (.35<=amp<=2.85 and amp*w<=1.67 and amp*w*w<=1.40):return None
    # 拟合距离和角度的不确定性。预测以当前可见位置为起点，算出不同可解释频率的分散程度。
    # 消去未知残差尺度。相邻帧相关，用每三个标量一份独立证据作为保守近似。
    cost=np.maximum(merit[1:],1.e-6)
    weight=np.exp(-(n/3.)*np.log(cost/cost[i]))
    weight=weight/weight.sum()
    cs=np.column_stack([B[1:,1],B[1:,4]])@axis
    sn=np.column_stack([B[1:,2],B[1:,5]])@axis
    phases=omega[:,None]*FUTURE[None,:]
    displacement=cs[:,None]*(np.cos(phases)-1.)+sn[:,None]*np.sin(phases)
    path=weight@displacement
    variance=weight@((displacement-path[None,:])**2)
    scatter=np.sqrt(variance+np.mean((b*r[i+1,n:])**2))
    return Crossing(*axis,float(cs[i]),float(sn[i]),float(w),float(scatter[18]),
                    path=tuple(path),spread=tuple(scatter))
