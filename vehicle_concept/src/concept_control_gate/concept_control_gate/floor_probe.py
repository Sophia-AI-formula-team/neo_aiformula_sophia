"""被动观测直行手柄台阶。没有发送器。只给出已观测到的可用设置，不外推。"""
from collections import deque
import math

class FloorProbe:
    def __init__(self):
        self.samples=deque(maxlen=180)
        self.start=self.sustain=None
        self.last=-1
        self.still=False
        self.underway=False
        self.stages=[]
    def push(self,t,request,yaw,right,left):
        if t<=self.last:return
        gap=t-self.last
        self.last=t
        if (gap>.20 or not all(map(math.isfinite,(t,request,yaw,right,left))) or
            abs(yaw)>.001 or request<0 or min(right,left)<-2):
            self.samples.clear()
            self.still=self.underway=False
            return
        rest=max(abs(right),abs(left))<=2
        rolling=min(right,left)>=6
        if rest and request==0:
            self.still=True;self.underway=False
        if request==0:
            self.samples.clear()
            return
        if self.samples and abs(self.samples[0][1]-request)>.025:
            self.samples.clear()
        self.samples.append((t,request,rolling,rest))
        if t-self.samples[0][0]<.65:return
        recent=[a for a in self.samples if t-a[0]<=.35]
        if len(recent)<3:return
        u=round(max(a[1] for a in self.samples)+.004999,2)
        if all(a[3] for a in recent):
            self.still=True;self.underway=False
            if not self.stages or self.stages[-1]!=u:self.stages.append(u)
        if not all(a[2] for a in recent):return
        if not self.underway and self.still and self.stages and self.stages[-1]<u:
            self.start=u;self.sustain=None
            self.underway=True;self.still=False
        elif self.underway and self.start is not None and u<self.start and t-self.samples[0][0]>=1.2:
            # 下降台阶保持双轮转动，排除仅短暂滑行。
            if all(a[2] for a in self.samples if t-a[0]<1.):
                self.sustain=min(self.sustain or u,u)
    def text(self):
        if self.start is None:return '手柄直行 · 从静止小幅递增，每档保持，等待双轮起转'
        if self.sustain is None:return '起步 %.2f · 缓慢收油，每档保持至少 1.2 秒'%self.start
        return '实测可用  起步 %.2f  /  维持 %.2f  ·  松开手柄，调参中读取实测值'% (self.start,self.sustain)
