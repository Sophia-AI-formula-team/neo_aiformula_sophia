"""Independent supervision of UI liveness and a single off-lane pulse."""
import math
from .stop_window import StopWindow

NS=1_000_000_000
MAX_PULSE=1.25
MAX_TRAVEL=.85
MAX_HEADING=math.radians(8)
MAX_SPIN=.35


def steering(v,requested,cap=1.675):
    """原电机控制器的逆函数在极小转向会反号。限制转角，避免自动模式内侧轮反转。"""
    if not math.isfinite(v) or not math.isfinite(requested) or v<=0.:
        return 0.
    # |差速项| <= v - 0.05，确保左右轮的线速度目标保持同向。
    # 常数、轮距来自本包内原车 motor_controller.toRefRPM 和 wheel.yaml。
    differential=max(0.,(v-.05)/.30)
    hi=1.53908994/(1.+math.exp(-3.15496243*(differential-3.36664054)))+.0621119
    lo=1.68283261/(1.+math.exp(-2.91627673*(-differential+3.22124235)))-1.6954783
    # 限制在试车查表实际覆盖的左右输入域，避免把不可外推的值当成可行。
    w=min(hi,cap,.60,max(lo,-cap,-1.675,requested))
    return 0. if -.035<w<.068 else w


class FieldLimits:
    def __init__(self,profile,limit):
        if profile not in ('A','B','C','S') or not .8<=limit<=(1.0 if profile=='S' else 5.):
            raise ValueError('invalid field mode or speed')
        self.profile=profile
        self.limit=limit
        self.panel_source=-1
        self.panel_at=-math.inf
        self.held=False
        self.neutral=False
        self.window=''
        from .session import Settings
        self.settings=Settings.read(limit) if profile=='C' else None
        self.review=StopWindow(self.settings.lock,self.settings.recover) if self.settings else StopWindow()
        self.last_accept=-1
        self.last_view_at=-math.inf
        self.last_positive=False
        self.moving_since=None
        self.zero_since=None
        self.start=None
        self.distance=0.
        self.heading=0.
        self.speed=0.
        self.rate=0.
        self.still_since=None
        self.last_gyro=None
        self.last_wheel=None

    def heartbeat(self,source_ns,pressed,profile,window,now_ns,at):
        if (profile!=self.profile or type(pressed) is not bool or type(source_ns) is not int
                or not isinstance(window,str) or not window or not 0<=now_ns-source_ns<=120_000_000
                or source_ns<=self.panel_source):
            return 'invalid_panel'
        changed=self.window and self.window!=window
        rising=pressed and not self.held and self.neutral
        self.window,self.held=window,pressed
        self.panel_at,self.panel_source=at,source_ns
        self.neutral=not pressed
        if changed:
            return 'changed_panel'
        if rising:
            return 'press'
        return 'held' if pressed else 'released'

    def live(self,ns,now):
        deadline=.12 if self.profile=='S' else .25
        return (0<=ns-self.panel_source<=int(deadline*NS)
                and 0<=now-self.panel_at<=deadline)

    def measure(self,data):
        v=(data['leftRpm']+data['rightRpm'])*.5*math.tau*.127/60.
        r=data['gyro']
        w_ns,g_ns=data['wheel_source_ns'],data['gyro_source_ns']
        if not all(math.isfinite(x) for x in (v,r)) or abs(r)>15:
            raise ValueError('invalid motion')
        if self.start is not None:
            if self.last_wheel is not None and w_ns>self.last_wheel:
                self.distance+=max(abs(v),abs(self.speed))*(w_ns-self.last_wheel)/NS
            if self.last_gyro is not None and g_ns>self.last_gyro:
                self.heading+=max(abs(r),abs(self.rate))*(g_ns-self.last_gyro)/NS
        self.speed,self.rate=v,r
        self.last_wheel,self.last_gyro=w_ns,g_ns

    def observe(self,source_ns,v,now_ns,now):
        if source_ns>now_ns or now_ns-source_ns>260_000_000:
            self.last_positive=False
            return
        if self.last_accept<source_ns:
            self.last_accept=source_ns
            self.last_view_at=now
            self.last_positive=v>0.

    def ready(self,ns,now,*,resume_request=False):
        if not self.live(ns,now):
            return 'panel_timeout'
        # C resume only arms a request. Gate.command requires a newly
        # captured post-click frame and enforces its original 260 ms limit.
        # Expire the preview by receipt cadence, not by inference time twice.
        recent=(self.profile=='C' and resume_request and
                self.settings and not self.settings.measure_only)
        if not (self.last_positive and 0<=ns-self.last_accept<=(480_000_000 if recent else 260_000_000)
                and 0<=now-self.last_view_at<=.22):
            return 'no_clear_view'
        if self.last_wheel is None or self.last_gyro is None:
            return 'missing_state'
        if self.profile=='S' and (not self.held or abs(self.speed)>.12 or abs(self.rate)>.12):
            return 'probe_not_resting'
        return 'ok'

    def begin(self,now):
        self.review.reset()
        self.start=now
        self.distance=self.heading=0.
        self.zero_since=None
        self.moving_since=None
        self.still_since=None

    def end(self):
        self.review.reset()
        self.start=None
        self.moving_since=self.zero_since=None
        self.still_since=None

    def check(self,ns,now,auto):
        if not self.live(ns,now):
            return 'panel_timeout'
        if not auto:
            return ''
        if self.start is None or now<self.start:
            return 'invalid_session'
        if self.profile=='S':
            if not self.held:
                return 'probe_released'
            if now-self.start>=MAX_PULSE:
                return 'probe_time'
            if self.distance>=MAX_TRAVEL:
                return 'probe_distance'
            if self.heading>=MAX_HEADING or abs(self.rate)>=MAX_SPIN:
                return 'probe_yaw'
            if self.speed<-.12 or self.speed>self.limit+.25:
                return 'probe_speed'
        elif self.speed>self.limit+.50:
            return 'over_speed'
        elif self.speed<-.15:
            return 'moving_backwards'
        elif self.moving_since is not None and self.zero_since is None and abs(self.speed)<.06:
            # 有连续前进请求，车轮仍没响应。拒绝无限重试或自动加油冲破死区。
            if self.still_since is None:
                self.still_since=now
            elif now-self.still_since>=1.25:
                return 'no_wheel_response'
        else:
            self.still_since=None
        if self.moving_since is None and self.zero_since is None and now-self.start>(.50 if self.profile=='C' else .30):
            return 'no_new_start'
        if self.zero_since is not None and self.review.locked(now,self.speed):
            return 'blocked_view'
        return ''

    def output(self,v,now,stamp=None):
        self.review.command(stamp,now,v,self.speed)
        if v>0:
            if self.moving_since is None:
                self.moving_since=now
            self.zero_since=None
        elif self.zero_since is None:
            self.zero_since=now
            self.still_since=None
