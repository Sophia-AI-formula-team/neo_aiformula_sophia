"""依靠已走过的自建图分段，按本场实际耗时和剩余控制空间更新。"""
import numpy as np
class Progress:
 def __init__(self,m,ref):
  self.m=m;ref=m.response.command_cap*m.response.gain[0]/m.response.base[0];self.ref=ref;self.cap=ref;self.phase=0.;self.turns=0
  self.bins=max(10,round(m.length/14.));self.budget=np.full(self.bins,ref)
  self.history=[];self.data=[];self.audit={};self.best=np.full(self.bins,np.inf);self.good=self.budget.copy()
 def revise(self):
  a=np.array(self.data);self.data=[]
  times=[];why=[]
  for j in range(self.bins):
   rows=a[a[:,0]==j];dt=len(rows)*.1;times.append(dt)
   if len(rows)<10:why.append('missing');continue
   margin,depth,trust=np.percentile(rows[:,1:4],25,axis=0)
   unseen=rows[:,4].mean()
   # 进度快慢只在没有障碍或失去定位时比较。预测车辆在一个响应时间内能抹掉多大余量。
   if unseen>.1 or trust<.22:why.append('uncertain');continue
   if dt<=self.best[j]:self.good[j]=self.budget[j];self.best[j]=dt
   if dt>self.best[j]+.2:
    self.budget[j]=self.good[j];why.append('rollback');continue
   ref=self.budget[j];gain=self.m.response.base[0]
   reachable=np.sqrt(max(0,2*self.m.response.brake*(depth-.5)))
   # 不用圈号规定速度。每次最多消耗一拍可观测的余量。物理上限取高速辨识支持的请求域。
   inc=np.clip((margin-.22)/max(.4,self.m.response.tau[0]),-.09,.14)
   self.budget[j]=max(self.ref-.12,min(self.ref,ref+inc/gain,reachable/gain))
   why.append('reserve')
  self.history.append(dict(seconds=times,why=why,requests=self.budget.tolist()))
 def before(self):
  m=self.m
  if m.map is None:return
  # 只在自建图同一截面绕行一圈后更新，不用裁判进度。
  if m.phase<.2*m.length and self.phase>.8*m.length and len(self.data)>self.bins*8:
   self.turns+=1;self.revise()
  self.phase=m.phase
  ix=self.phase*self.bins/m.length
  self.cap=float(np.interp(ix,np.arange(self.bins)+.5,self.budget,period=self.bins))
  m.response.reference=self.cap
 def after(self,d):
  m=self.m
  if m.map is None:return
  a=d.report or {};p=d.path
  j=int(self.bins*m.phase/m.length)%self.bins
  self.data.append([j,a.get('margin_m',0.),p.x[-1] if p is not None else 0.,m.audit.get('alpha',0.),float(a.get('avoid',False)or d.reason!='ok')])
  self.audit=dict(bin=j,round=self.turns,ref=self.cap,last=self.history[-1]if self.history and len(self.data)==1 else None)
