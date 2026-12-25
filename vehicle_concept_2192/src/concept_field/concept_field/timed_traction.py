"""从 RGB 估计上一拍均速，结合轮速、角速度判断轮地速度不一致。"""
from concept_field.image_motion import rate
import cv2,math
class Traction:
 def __init__(self):
    self.last=None;self.prev=None;self.slow=0.;self.risk=0.;self.bias=0.;self.yaw=self.wheel=0.
 def step(self,img,wheel,yaw):
    grey=cv2.cvtColor(img,cv2.COLOR_BGR2GRAY)
    dt=getattr(self,'period',.10)
    z=rate(self.last,grey,(self.yaw+yaw)*dt*.5) if self.last is not None else None
    self.last=grey
    omega=.5*(self.yaw+yaw)
    self.yaw=yaw
    y=None
    if isinstance(z,tuple):
        z,dy=(x*.10/dt for x in z)
        if math.isfinite(dy):y=float(dy)
    mid=.5*(self.wheel+wheel);self.wheel=wheel
    good=z is not None and math.isfinite(z) and -.15<=z<=6.5
    if good and self.prev is not None and abs(z-self.prev)>.8:good=False
    if good:
        v=max(0.,float(z))
        a=min(.35,max(-.35,v-self.prev)) if self.prev is not None else 0.
        self.prev=v
        estimate=max(0.,v+.5*a)
        gap=mid-v
        # 高转差时轮速不能代表地速；小转差时保留原标定。先更新观测，再生成提议。
        blend=min(1.,max(0.,(abs(gap)-.09)/.17))
        measured=wheel+(estimate-wheel)*blend
        self.slow=max(self.slow*math.exp(-dt/.85),blend)
    else:
        self.prev=None;gap=None;measured=wheel
    # 恢复段缓慢释放油门。给估计器的输入始终是已产生的传感器记录。
    target=max(.9,measured+.31+(1.-self.slow)**3*6.)
    # 时间积分表示未能转化为车身位移的轮面行程。保持短时记忆，避免恢复期误当正常路面。
    if gap is not None:
        self.bias=self.bias*math.exp(-dt/3.) +dt*max(0.,abs(gap)-.10)
    self.risk=max(self.risk*math.exp(-dt/4.),min(1.,self.bias/.32))
    # 由可用加速能力调整动能上限，未观测到失配时保持原速度。
    target=min(target,6./math.sqrt(1.+9.*self.risk**2))
    self.audit=dict(risk=self.risk,wheel=wheel,visual=float(z) if good else None,gap=gap,used=measured,limited=self.slow,limit=target)
    # 正常转动造成的相机横移由干地历史的相机与陀螺拟合。只保留转弯外侧的净滑移。
    x=measured*measured*omega
    if good and y is not None:
        self.xy=getattr(self,'xy',0.)-x*(y+.0428*omega)
        self.xx=getattr(self,'xx',0.)+x*x
    self.audit.update(lateral_camera=y,slip_fit=max(0.,getattr(self,'xy',0.)/max(1.e-9,getattr(self,'xx',0.))))
    return measured,target
