"""Offline tests: real bridge logic + installed throttle and gate code. No ROS init."""
import bridge
from verify import Fake
from concept_control_gate.core import Gate
from motor_controller.gate import joystick_command
from sensor_msgs.msg import Joy
from types import SimpleNamespace

settings=dict(enable_button=6,enable_turbo_button=4,axis_linear=1,axis_angular=3,
              scale_linear=3.5,scale_linear_turbo=3.6,scale_angular=.7,scale_angular_turbo=.7)
center=[0,0,-32767,0,0,-32767,0,0,0]
drive=[0,0,32767,32767,0,-32767,0,0,64]
reverse=[0,0,-32767,-32767,0,32767,0,0,128]
clock=[1.]
bridge.CLOCK=lambda:clock[0]
class Sim(bridge.Bridge):
    def __init__(self):
        self.active=False
        self.idle_until=0.
        self.live=False
        self.ready_at=self.last=self.sent=0
        self.concept=True
        self.topic='offline'
        self.previous=None
        self.samples=[]
        self.g=Gate()
        self.g.enable(True,0.)
        self.f=Fake()
    def publish(self,axes,buttons):
        self.f.joy_callback(Joy(axes=axes,buttons=buttons))
        m=self.f.msg
        held,cmd=joystick_command(m.axes,m.buttons,settings)
        t=clock[0]
        self.g.joy(held,cmd,t,t,t)
        self.samples.append((self.g.demand(t,t),held,axes,buttons))
        self.sent=t
        self.previous=(axes,buttons)
    def step(self,raw,dt=.01):
        clock[0]+=dt
        self.checked=clock[0]
        # Avoid node access in offline tests.
        self.tick(clock[0])
        if raw!='gap':return self.accept(clock[0],raw)
bridge.rclpy.ok=lambda:True
for cause in ['gap',None]:
    for moving in (drive,reverse):
        b=Sim()
        for _ in range(85):b.step(center)
        assert b.active
        b.step(moving)
        assert abs(b.samples[-1][0][0])==3.5
        n=len(b.samples)
        b.step(cause,.105 if cause else .01)
        assert len(b.samples)==n+1 and b.samples[-1][:2]==((0.,0.),False)
        assert b.g.enabled and b.g.paused and not b.g.manual_held
        for _ in range(40):b.step(cause)
        assert len(b.samples)==n+1
        for _ in range(100):b.step(moving)
        assert not b.active and len(b.samples)==n+1
        for _ in range(85):b.step(center)
        assert b.active and b.g.enabled
        b.step(moving)
        assert abs(b.samples[-1][0][0])==3.5
        b.step(center)
        assert b.samples[-1][0]==(0.,0.)
        for bit in range(13):
            b.step(center[:8]+[1<<bit])
            assert b.samples[-1][0]==(0.,0.)
        b.step(center)
        b.step(moving)
        for _ in range(6000):b.step(moving)
        assert b.active and abs(b.samples[-1][0][0])==3.5
        b.concept=False
        n=len(b.samples)
        b.step('gap',.11)
        assert len(b.samples)==n
print('PASS idle + 13 buttons, sustained input, both loss cases, single zero, no held restart, neutral recovery, MapAssist unchanged')
