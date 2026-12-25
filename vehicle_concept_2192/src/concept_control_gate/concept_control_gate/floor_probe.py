"""手柄被动测量及按住前进的 Vmin 测量状态。两种测量均由门控负责授权。"""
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


class VminTrial:
    """Single forward trial. Only fresh paired wheel samples advance the steps."""
    def __init__(self,now):
        self.begin=now
        self.command=.20
        self.last=None
        self.since=None
        self.moving=None
        self.start=None
        self.result=None
        self.error=''
        self.partial_since=None
        self.n=0

    def guard(self,now,field,gate,fresh):
        if self.error:return self.error
        if not field.held or now-field.panel_at>.12:return 'probe_released'
        if gate.estop or gate.manual_held or not gate.enabled or gate.paused:return 'probe_manual_abort'
        if not fresh or now-gate.joy_at>.25:return 'probe_interlocked'
        if now-self.begin>3.8:return 'probe_time'
        if field.distance>=.80:return 'probe_distance'
        if field.heading>=.10 or abs(field.rate)>.25:return 'probe_yaw'
        if field.speed<-.025 or field.speed>.60:return 'probe_speed'
        if self.result:return 'vmin_done'
        return ''

    def sample(self,t,applied,yaw,right,left):
        if self.error or self.result:return
        if self.last is not None:
            if t==self.last:return
            if not 0<t-self.last<=.20:
                self.error='vmin_feedback_gap';return
        self.last=t
        if not all(map(math.isfinite,(t,applied,yaw,right,left))) or yaw or min(right,left)<-2 or max(right,left)>48:
            self.error='probe_speed';return
        # Encoder updates need not arrive together. Never increase the step
        # while only one wheel is rolling, or count this as two-wheel evidence.
        if min(right,left)<6<=max(right,left):
            if self.partial_since is None:self.partial_since=t
            self.moving=self.since=None
            self.n=0
            if t-self.partial_since>=.20:self.error='vmin_asymmetric'
            return
        self.partial_since=None
        if applied!=self.command:
            self.since=self.moving=None
            self.n=0
            return
        if self.since is None:self.since=t
        rolling=min(right,left)>=6
        if self.start is None:
            if rolling:
                if self.moving is None:self.moving=t
                self.n+=1
                if t-self.moving>=.16 and self.n>=4:
                    self.start=self.command
                    self.command=round(self.start-.05,2)
                    self.since=self.moving=None
                    self.n=0
                return
            self.moving=None
            self.n=0
            if t-self.since>=.22:
                if max(abs(right),abs(left))>2:
                    if t-self.since>.40:self.error='vmin_stall'
                elif self.command<.50:
                    self.command=round(self.command+.10,2)
                    self.since=None
                else:self.error='no_wheel_response'
        elif not rolling:
            self.error='vmin_stall'
        else:
            self.n+=1
            if t-self.since>=1.2 and self.n>=12:
                self.result=(self.start,self.command)
