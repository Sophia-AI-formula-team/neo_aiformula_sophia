"""不可变的单次设置。切换时两端确认，保留相机和录包。"""
from dataclasses import dataclass,asdict
import json,os,math

@dataclass(frozen=True)
class Settings:
    controller:str
    first:float
    flying:float
    start:float
    sustain:float
    lock:float=3.
    recover:float=5.
    lya_max:float=.4
    direct_max:float=1.675
    lateral:bool=True
    measure_only:bool=False

    def __post_init__(self):
        if self.controller not in ('direct','lya') or type(self.lateral)!=bool or type(self.measure_only)!=bool:raise ValueError('controller')
        if not all(type(x) in (int,float) and math.isfinite(x) for x in
                   (self.first,self.flying,self.start,self.sustain,self.lock,self.recover,self.lya_max,self.direct_max)):
            raise ValueError('nonfinite')
        floor_ok=(self.sustain==self.start==0 if self.measure_only else 0<self.sustain<=self.start<=self.first)
        if not (floor_ok and .8<=self.first<=self.flying<=5.):
            raise ValueError('维持下限 ≤ 起步下限 ≤ 首圈 ≤ 飞驰圈，飞驰圈不得超过门控支持范围')
        if not (0<self.lock<=self.recover and 0<self.lya_max<=1.675 and 0<self.direct_max<=1.675):
            raise ValueError('检查锁停时间、恢复窗口和转向上限')

    @property
    def turn(self):return self.lya_max if self.controller=='lya' else self.direct_max

    def floor(self,speed):
        return self.start if speed<=.06 else self.sustain

    def encode(self):return json.dumps(asdict(self),allow_nan=False)

    @classmethod
    def read(cls,limit):
        data=os.environ.get('FIELD_SETTINGS')
        if not data:raise ValueError('缺少本场设置，先在启动面板填写起步和维持下限')
        s=cls(**json.loads(data))
        if abs(s.flying-limit)>1e-7:raise ValueError('speed_config_mismatch')
        return s
