"""在线仅使用已执行命令和当前观测。运动参数进入现有预测器。"""
import numpy as np, json,math
from pathlib import Path
class Context:
 def __init__(self):
    self.stats=np.zeros((2,7));self.old=None
 def features(self,m,v,r,u,obs):
    ref=0.;err=0.;excess=0.;dv=0.
    if self.old is not None and u is not None:
        speed,w,curve=self.old
        ref=float(np.interp(u[1],m.commands,curve))
        err=r-(m.a*w+(1-m.a)*ref)
        dv=v-speed
        excess=max(0.,abs(r)-abs(curve[-1 if r>0 else 0]))
    self.old=(v,r,m.predict(v)+m.errors)
    gap=abs(obs.get('gap') or 0.)
    f=np.array([min(2.,abs(err)/.07),min(2.,excess/.10),min(2.,gap/.16),ref*err/.01,r*err/.02,abs(r)/.22,abs(ref)/.15])
    self.stats+=np.array([[.33],[.075]])*(np.clip(f,-3.,3.)-self.stats)
    return np.r_[v/4,r/.3,ref/.17,err/.10,dv/.28,self.stats.ravel()]
class Predictor(Context):
 def __init__(self):
    super().__init__()
    data=json.loads(Path(__file__).with_name('response218.json').read_bytes())
    self.w=[np.array(w) for w in data['layers']]
    self.mean=np.array(data['mean']);self.sd=np.array(data['sd'])
 def estimate(self,features):
    x=np.clip((features-self.mean)/self.sd,-4,4)
    a,b,c,d,e,f=self.w
    y=e@np.tanh(c@np.tanh(a@x+b)+d)+f
    return np.tanh(y)
