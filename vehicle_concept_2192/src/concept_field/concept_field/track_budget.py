"""整圈的参考线误差预算只来自首圈自己测到的横向偏差、朝向、速度和响应。"""
import math,numpy as np
from .arc_reference import LocalTrust,reference
from .perception import BODY_W
from .line_value import high_support

class Survey(LocalTrust):
    def __init__(self,enabled,profile):
        super().__init__(enabled)
        self.response=profile
        self.measures=[]
    def push(self,t,v,r,view,footprint,turn_radius):
        if self.map is None and high_support(view) and self.first_side:
            a=view['adjacent']
            c,b,k=view['fit']
            width=a['width'][int(self.first_side>0)]
            origin=self.first_side*.5*width
            norm=math.hypot(1.,b)
            offset=-c/norm-origin
            lag=v*self.response.tau[1]*b/norm
            # 各保留一份当前跟线偏差和一阶转向响应时间内未纠偏的横移估计。
            # 一圈中会因绕障短暂离开参考线，不能把最大偏离直接当成跟踪误差。
            self.measures.append([abs(offset),abs(offset-lag),abs(lag),self.response.tau[1]])
        return super().push(t,v,r,view,footprint,turn_radius)
    def build(self,a,R):
        super().build(a,R)
        if not self.map:return
        m=self.map
        errors=np.percentile(self.measures,75,axis=0) if self.measures else [BODY_W,BODY_W,0.,0.]
        reserve=max(BODY_W,errors[2])
        # 计算参考线时只取两侧共同证实的空间，避免将路口、肩部的额外宽度当成整圈可用的路面。
        # 仅用于第二圈的软目标，实时外缘和可行集仍保留两侧全部可用空间。
        width=np.minimum(m['widths'][:,0],m['widths'][:,1])
        corrected=np.repeat((width+BODY_W-reserve)[:,None],2,axis=1)
        ref,_,_,_=reference(m['center'],corrected,m['quality'],m['radius'])
        m.update(line=ref,common=width,reserve=reserve,errors=list(errors),measure_count=len(self.measures))
