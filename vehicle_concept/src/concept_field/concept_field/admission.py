"""仅在车辆侧区分创立目标和延续可见观测。门槛不改变识别器的原始输出。"""
import json
import math
from pathlib import Path
from dataclasses import dataclass

@dataclass(frozen=True)
class Admission:
    new_track_min:float
    follow_min:float
    def __post_init__(self):
        if not (0. < self.follow_min <= self.new_track_min <= 1.):
            raise ValueError('invalid track admission scores')

DEFAULT=Admission(**json.loads(Path(__file__).with_name('admission.json').read_bytes()))

def observation_limits(mode,override):
    """只观察场次可以比较更高的新建门槛。行驶、回放均读取封包的实测配置。"""
    if mode!='shadow' or not override:return DEFAULT
    score=float(override)
    if not DEFAULT.new_track_min<=score<=1.:raise ValueError('invalid observation floor')
    return Admission(score,DEFAULT.follow_min)

def compatible(o,p,cut):
    # 弱观测仅续接仍有相同类别支持的强轨迹。新标签不能借道原有目标扩张占用。
    channel=(1,3,91).index(o.raw_kind)
    if p.peak<cut or p.confirm_age>.75 or not p.class_mass or p.class_mass[channel]<=0.:
        return False
    # 同一射线、可解释的景深与物体尺寸。低分碎片不能凭重叠取代完整物体。
    angle=abs(o.y*p.x-p.y*o.x)/max(.05,math.hypot(o.x,o.y))
    return angle<min(o.radius,p.radius) and abs(o.x-p.x)<=o.radius+p.radius+.010*o.x**2

def same_footprint(primary,other):
    """同帧重叠时只保留较大的外廓，不给低分框创建第二个目标或改写主类别的权力。"""
    if not (primary.box and other.box):return False
    l,t,r,b=primary.box
    x,y,u,v=other.box
    overlap=max(0,min(r,u)-max(l,x))*max(0,min(b,v)-max(t,y))
    union=(r-l)*(b-t)+(u-x)*(v-y)-overlap
    return overlap>=.7*union and math.hypot(primary.x-other.x,primary.y-other.y)<min(primary.radius,other.radius)

def inside(primary,other):
    # 被强框包住的局部弱框（如腿和鞋）没有第二份独立的空间证据。
    # 对同一视线后方的第二目标，只随自身运动记忆，等画面重新分开再更新。
    l,t,r,b=primary.box
    x,y,u,v=other.box
    area=max(0,min(r,u)-max(l,x))*max(0,min(b,v)-max(t,y))
    return area>=.80*(u-x)*(v-y)
