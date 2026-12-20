"""依靠已走过的自建图分段，按本场实际耗时和剩余控制空间更新。"""
import math
import numpy as np


class SegmentClock:
    """同一帧只计一次。输入为相机采集秒数、车在自建图上的位置。"""
    def __init__(self, bins):
        self.seconds = np.zeros(bins)
        self.last = None

    def advance(self, tick, position):
        # position 以分段为单位，例如 2.25 表示刚走完第三段的四分之一。
        n = len(self.seconds)
        if not (math.isfinite(tick) and 0 <= position < n):
            return False, None
        if self.last is None:
            self.last = tick, position
            return True, None
        start, previous = self.last
        if tick <= start:
            return False, None
        self.last = tick, position
        dt = tick - start
        crossed = previous > .8*n and position < .2*n
        end = position + n if crossed else position
        if end <= previous:
            # 停车或定位轻微回跳也消耗时间，不作一次过线。
            self.seconds[int(previous)] += dt
            return True, None

        # 跨段时按相邻画面间的行程分摊时间。越过起点后的部分属于下一圈。
        completed = None
        for i in range(int(previous), int(end)+1):
            if i == n:
                completed = self.seconds
                self.seconds = np.zeros(n)
            length = min(end, i+1) - max(previous, i)
            self.seconds[i % n] += dt * length / (end - previous)
        return True, completed


class Progress:
 def __init__(self,m,ref):
  self.m=m;ref=m.response.command_cap*m.response.gain[0]/m.response.base[0];self.ref=ref;self.cap=ref;self.turns=0
  self.bins=max(10,round(m.length/14.));self.budget=np.full(self.bins,ref)
  self.clock=SegmentClock(self.bins)
  # 首圈闭合时记录的采集时刻。后台求解期间已经走过的时间仍归入下一圈。
  if getattr(m,'submitted',None) is not None:self.clock.advance(m.submitted,0.)
  self.history=[];self.data=[];self.audit={};self.best=np.full(self.bins,np.inf);self.good=self.budget.copy()
 def revise(self,seconds):
  a=np.array(self.data);self.data=[]
  times=seconds.tolist();why=[]
  for j in range(self.bins):
   rows=a[a[:,0]==j];dt=times[j]
   if not len(rows) or dt<1.:why.append('missing');continue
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
  ix=m.phase*self.bins/m.length
  self.cap=float(np.interp(ix,np.arange(self.bins)+.5,self.budget,period=self.bins))
  m.response.reference=self.cap
 def after(self,d):
  m=self.m
  if m.map is None:return False
  a=d.report or {};p=d.path
  position=(self.bins*m.phase/m.length)%self.bins
  fresh,seconds=self.clock.advance(m.tick,position)
  if not fresh:return False
  if seconds is not None:
   # 原 10 Hz 下每段平均 8 帧的最短观察量，以秒计。丢弃不完整的短圈。
   if self.data and seconds.sum()>self.bins*.8:
    self.turns+=1;self.revise(seconds)
   else:
    self.data=[]
    self.discard()
  j=int(position)
  self.data.append([j,a.get('margin_m',0.),p.x[-1] if p is not None else 0.,m.audit.get('alpha',0.),float(a.get('avoid',False)or d.reason!='ok')])
  self.audit=dict(bin=j,round=self.turns,ref=self.cap,last=self.history[-1]if self.history and len(self.data)==1 else None)
  return True
 def discard(self):
  pass
