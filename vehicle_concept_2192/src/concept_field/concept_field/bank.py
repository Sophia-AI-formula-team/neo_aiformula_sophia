"""高速时由训练圈的响应作先验，逐拍只更新实测过的方向。"""
import numpy as np,json,math
from pathlib import Path
class Bank:
 def __init__(self):
  d=json.loads(Path(__file__).with_name('fit.json').read_bytes())
  self.commands=np.asarray(d['nodes']);self.mass=1.;self.tau=d['tau']
  B=np.asarray(d['coeff']);self.a=B[-1]
  self.curves=B[:-1].reshape(2,-1)/(1.-self.a);self.errors=np.zeros(len(self.commands))
  self.v=3.
 def predict(self,v):return self.curves[0]+(np.clip(v,2.15,4.1)-3.25)*self.curves[1]
 def observe(self,v,cmd,r,y):
  if v<2.3:return
  x=np.exp(-.5*((self.commands-cmd)/.085)**2)
  e=(y-self.a*r)/(1-self.a)-np.interp(cmd,self.commands,self.predict(v)+self.errors)
  self.errors+=.12*x*np.clip(e,-.022,.022)
  self.errors=np.clip(self.errors,-.045,.045)
 def physical(self,v):
  base=self.predict(v)+self.errors
  gain=getattr(self,'scales',(1.,1.))
  return np.where(base>0,gain[1],gain[0])*base
 def evaluate(self,g,t):
  a=self.physical(self.v)
  # 单调投影保留负的小角速度。零转向指令在高速下有偏航偏置。
  return self.tau+getattr(self,"lag",0.),np.maximum.accumulate(a-.001*self.commands)+.001*self.commands
