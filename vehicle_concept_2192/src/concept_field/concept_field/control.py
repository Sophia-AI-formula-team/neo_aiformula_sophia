"""低速单车道测试。所有模式只产生请求，最终授权由独立门控持有。"""
from dataclasses import dataclass, replace
import math
from typing import Optional

import numpy as np
from concept_control_gate.limits import steering

from .perception import Obstacle, Corridor, corridor, obstacles, risk, clear_view, REVIEW_MIN_X, STEP, BODY_W, transverse_paint

MAX_CAPTURE_AGE=.26
MIN_TARGET=.8
MAX_TARGET=5.0  # 与独立门控可配置区间一致，非本场指令
DEFAULT_SPEED=1.2
STRAIGHT_MAX=1.0
WHEEL_METRES_PER_RPM=2*math.pi*.127/60.


def three_point_reference(points):
    # 横向以 4 cm 采样。只在整条三点弦都落在中央半格内且横差也不超过
    # 半格时消掉拟合的小数噪声，避免原 LYA 的 1/sin(alpha) 放大近零偏角。
    # 明确有朝向变化的目标原样交给原车算法。
    y=[p[1] for p in points]
    if max(map(abs,y))<=STEP/2. and max(y)-min(y)<=STEP/2.:
        return tuple((x,0.) for x,_ in points)
    return points


def speed_limit(profile,speed):
    if profile not in ('A','B','C','S'):
        raise ValueError('profile must be A/B/C/S')
    upper=STRAIGHT_MAX if profile=='S' else MAX_TARGET
    if type(speed) not in (int,float) or not math.isfinite(speed) or not MIN_TARGET<=speed<=upper:
        raise ValueError('target out of field range %.1f to %.1f'%(MIN_TARGET,upper))
    return float(speed)


def motion(record, now_ns):
    if not record or record.get('valid') is not True:
        return None
    wt,gt=record['wheel_source_ns'],record['gyro_source_ns']
    if not (0<=now_ns-wt<=200_000_000 and 0<=now_ns-gt<=150_000_000 and abs(gt-wt)<=120_000_000):
        return None
    v=(record['leftRpm']+record['rightRpm'])*.5*WHEEL_METRES_PER_RPM
    r=record['gyro']
    if not (math.isfinite(v) and math.isfinite(r)):
        return None
    return float(v),float(r)


@dataclass
class Decision:
    reason: str
    speed: float=0.
    yaw: float=0.
    path: Optional[Corridor]=None
    points: tuple=()
    seen: tuple=()
    stop: float=0.
    report: Optional[dict]=None
    blockers: tuple=()
    paint_review: bool=False
    oa_view: Optional[tuple]=None

    def stop_evidence(self):
        if self.reason=='confirming_view':
            return 'confirming'
        if self.reason=='edge_under_body' and self.paint_review:
            return 'transverse_paint'
        if self.reason=='cone_ahead':
            # 前方实物、近物和有强证据的目标仍然使用普通锁停。只有侧方低分
            # 候选或已在视野内被重新观察为空路的侧方记忆可按弱证据等待复核。
            # 当前帧的制动通道被占用时仍然一律发零。
            near=self.blockers
            def reviewable(o):
                if o.kind!=91 or o.score>=.25 or o.peak>=.45:
                    return False
                outside=abs(o.y)>BODY_W+.11+o.radius+.10*o.age+.22*o.age**2
                if o.x>=REVIEW_MIN_X:
                    return o.peak<.25 or outside
                return outside and o.x>=1.25 and o.age>0. and o.clear_views>0 and o.peak<.25
            if near and all(reviewable(o) for o in near):
                return 'weak_cone'
        return 'strict'


class FieldController:
    def __init__(self, profile, target, lya=None):
        self.profile=profile
        self.target=speed_limit(profile,target)
        self.lya=lya
        if profile=='C':
            from .race27 import Planner, Score
            from .profile27 import Profile
            self.planner=Planner(Score())
            self.response=Profile()
        if profile=='B' and not callable(lya):
            raise ValueError('B requires the pinned neo controller')
        self.reset()

    def reset(self):
        if self.profile=='C':
            from .race27 import LocalRoad,Objects
            self.response.pause()
            self.measured=[]
            self.planner.previous=self.planner.last_rate=0.
            self.local=LocalRoad()
            self.objects=Objects()
        self.last_stamp=0
        self.width=3.5
        self.memory=[]
        self.last_yaw=0.
        self.clean=0
        self.last_clear_ns=None

    def _update_obs(self, current, dt, speed, yaw,road=None,bgr=None):
        # 仅对以前实际看到的近物作短时里程计外推。匹配成功以本帧为准，
        # 不得通过用旧估计反复生成新时间戳让同一只桶永久保留。
        carried=[]
        co,si=math.cos(yaw*dt),math.sin(yaw*dt)
        for o in self.memory:
            age=o.age+dt
            x=(o.x-speed*dt)*co+o.y*si
            y=o.y*co-(o.x-speed*dt)*si
            if x< -1.2 or age>.75 or x>4.5:
                continue
            match=next((i for i,n in enumerate(current) if n.kind==o.kind and abs(x-n.x)<.28+.06*x
                        and abs(y-n.y)<.25 and n.radius>=.7*o.radius),None)
            if match is not None:
                n=current[match]
                current[match]=replace(n,peak=max(n.score,n.peak,o.score,o.peak))
                continue
            visible=clear_view(road,bgr,o,x,y) and not any(
                abs(x-n.x)<.5 and abs(y-n.y)<.28 for n in current)
            free=o.clear_views+1 if visible else 0
            if free>=3 and age>=.09:
                continue
            carried.append(replace(o,x=x,y=y,age=age,clear_views=free))
        self.memory=list(current)+carried
        return tuple(self.memory)

    def decide(self,stamp_ns,age,road,lane,det,speed,yaw,bgr=None):
        if self.profile=='C':
            from .race27 import control_step
            return control_step(self,stamp_ns,age,road,lane,det,speed,yaw,bgr)
        if stamp_ns<=self.last_stamp or not 0<=age<=MAX_CAPTURE_AGE:
            self.clean=0
            return Decision('camera_expired')
        dt=(stamp_ns-self.last_stamp)*1e-9 if self.last_stamp else .1
        if dt>.30:
            self.width=3.5
            self.last_yaw=0.
            self.clean=0
        self.last_stamp=stamp_ns
        seen=self._update_obs(obstacles(det),dt,speed,yaw,road if self.profile!='S' else None,bgr)
        path,why=(None,'ok') if self.profile=='S' else corridor(road,lane,self.width,bgr,short=self.profile=='C')
        result=Decision(why,path=path,seen=seen)
        if not math.isfinite(speed) or not math.isfinite(yaw):
            result.reason='state_unavailable'
        elif speed < -.15:
            result.reason='moving_backwards'
        elif speed>self.target+.50:
            result.reason='over_speed'
        elif abs(yaw)>1.35:
            result.reason='high_yaw_rate'
        if result.reason!='ok':
            if (result.reason=='edge_under_body' and self.last_clear_ns
                    and 0<stamp_ns-self.last_clear_ns<=350_000_000
                    and transverse_paint(bgr,path)
                    and not any(o.x<3.2 and (o.kind!=91 or max(o.peak,o.score)>=.45) for o in seen)
                    and risk(None,self.target,yaw,seen,speed,age,straight=True)[0]=='ok'):
                result.paint_review=True
            self.clean=0
            self.last_yaw=0.
            return result
        goal=self.target
        if self.profile=='S':
            raw_v,raw_w=goal,0.
            result.report=dict()
        else:
            self.width=path.width
            look=min(1.65+.33*max(0.,speed),path.x[-1]-.60)
            points=path.points(look)
            # 将图像坐标系下的目标移到当前车身。只用截至本拍可用的轮速和
            # 角速度，不假定未来转向，也不打断当前帧的越界检查。
            c,s=math.cos(yaw*age),math.sin(yaw*age)
            points=tuple(((x-speed*age)*c+y*s,y*c-(x-speed*age)*s) for x,y in points)
            result.points=points
            if points[0][0]<.65:
                self.clean=0
                result.reason='target_behind'
                return result
            if self.profile=='A':
                x,y=points[0]
                k=2*y/(x*x+y*y)
                raw_v=goal
                raw_w=goal*k
                result.report=dict(curvature=k)
            else:
                source=points
                points=three_point_reference(source)
                result.points=points
                (raw_v,raw_w),result.report=self.lya(points,goal)
                if points!=source:
                    result.report['unquantized_points']=source
        if not (math.isfinite(raw_v) and math.isfinite(raw_w) and raw_v>0):
            self.clean=0
            result.reason='bad_reference'
            return result
        # 原车 LYA 的 v_t 是参考量，输出可能超过 v_t。限制最终 v 与 w。
        # 共同的低速测试包络。小转角带内直接请求零，避开原电机反函数反号段。
        v=min(goal,raw_v)
        if v<.5:
            self.clean=0
            result.reason='insufficient_command'
            return result
        w=steering(v,raw_w)
        if self.clean and dt<.18 and self.profile!='S':
            w=max(self.last_yaw-3.0*dt,min(self.last_yaw+3.0*dt,w))
        w=steering(v,w)
        result.report.update(raw_speed=raw_v,raw_yaw=raw_w)
        hits=[]
        result.reason,result.stop=risk(path,v,w,seen,speed,age,self.profile=='S',hits)
        result.blockers=tuple(hits)
        # 目标速度太高时，可用的刹停空间可能只能容纳较慢的前进。
        # 仅对预测空间不足降速重算，当前边缘、遮挡和物体占用不可放宽。
        if self.profile!='S' and result.reason in ('path_hits_edge','short_stopping_view'):
            trial=v
            while trial>max(.8,speed)+.02:
                trial=max(.8,speed,trial-.15)
                rate=steering(trial,w*trial/v)
                reason,distance=risk(path,trial,rate,seen,speed,age)
                if reason=='ok':
                    result.report['limited_by']=result.reason
                    v,w=trial,rate
                    result.reason,result.stop=reason,distance
                    break
                if reason not in ('path_hits_edge','short_stopping_view'):
                    break
        if result.reason!='ok':
            self.clean=0
            self.last_yaw=0.
            return result
        self.clean+=1
        if self.clean<2:
            result.reason='confirming_view'
            return result
        self.last_yaw=w
        self.last_clear_ns=stamp_ns
        result.speed,result.yaw=float(v),float(w)
        return result
