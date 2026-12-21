"""仅供独立闭环。只检查通路证据，与物体细分类、标签转移次序、模型和试验场地无关。"""
from collections import deque
import math
class Review:
    # 只接受规划器可复核的可行性中断。硬件、失联、未定义原因都不能自动重开。
    reviewable={'narrow_passage','short_stopping_view','path_hits_edge','confirming_view','edge_under_body',
                'no_near_road','route_occupied','person_ahead','vehicle_ahead','cone_ahead'}
    def __init__(self):
        self.start=None
        self.paused=self.hard=False
        self.events=[]
        self.samples=deque(maxlen=6)
    def clearance(self,d,v):
        a=d.report or {}
        if d.reason!='ok' or d.speed<=0 or d.blockers or a.get('feasible',0)<2:return None
        if a.get('prefix',True) and not (v<.2 and d.speed<=1.4 and d.stop>0 and d.stop==a.get('stop_m')):return None
        # 前方一米选线的波动，也消耗可用净空。紧急停车轨迹和车身外廓由原白盒核验。
        path=a['paths'][a['choice']]
        if not path or path[-1][0]<1:return None
        y0=0.;x0=0.
        for x,y in path:
            if x>=1:break
            x0,y0=x,y
        side=y0+(y-y0)*(1-x0)/max(.001,x-x0)
        spare=min(a['gap_m']-.12,a['margin_m']-.045)
        if not math.isfinite(side+spare) or spare<=0:return None
        return side,spare
    def update(self,i,hit,d,speed):
        if not d.speed:
            if self.start is None:self.start=i
            if d.reason not in self.reviewable or speed<=.2:self.hard=True
        if hit and not self.paused:
            self.paused=True
            self.samples.clear()
            self.events.append(['stop',i,self.start,d.reason,self.hard])
        if self.paused and not self.hard and speed>.20:
            value=self.clearance(d,speed)
            if value is None:self.samples.clear()
            else:
                if self.samples and self.samples[-1][0]!=i-1:self.samples.clear()
                self.samples.append((i,*value))
                # 必须在滚动中连续看到完整可行路线，近距离让行维持较长复核。
                n=3
                if len(self.samples)>=n:
                    window=list(self.samples)[-n:]
                    # 所有观察到的可用横向区间必须有交集，最新选择必须在交集内。
                    if all(abs(value[0]-y)<margin for _,y,margin in window):
                        self.paused=False
                        self.events.append(['resume',i,n])
        if not self.paused and d.speed:
            self.start=None;self.hard=False
        return self.paused
