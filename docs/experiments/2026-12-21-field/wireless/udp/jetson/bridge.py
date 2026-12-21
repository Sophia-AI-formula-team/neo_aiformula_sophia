"""Independent raw Joy publisher, no direct motor output."""
import sys
from pathlib import Path
import rclpy
from sensor_msgs.msg import Joy
from link import receiver, CLOCK

TOPIC='/aiformula_control/joy_node/joy'
TEST='/af_pad_test/raw'
NEUTRAL=[0.,0.,1.,0.,0.,1.,0.,0.]
def idle_axes(axes):
    # DS4 released triggers are +1.0. Zero would mean 50% travel.
    # Keep the mode switch and non-driving buttons intact.
    return (axes[2] >= .99 and axes[5] >= .99 and
            axes[1] == 0. and axes[3] == 0.)

def convert(raw):
    def axis(x):
        mag=max(0.,(min(32767,abs(x))/32767.-.30)/.70)
        return -mag if x>0 else mag
    return [axis(x) for x in raw[:8]],[(raw[8]>>i)&1 for i in range(13)]

class Bridge:
    def __init__(self,live):
        self.live=live
        self.concept=not live
        self.topic=TOPIC if live else TEST
        self.node=rclpy.create_node('udp_joy_node', namespace='/aiformula_control')
        self.last=self.ready_at=self.sent=0
        self.active=False
        self.idle_until=0.
        self.previous=None
        self.checked=0
        # A stock joy_node without a device advertises Joy but is silent.
        # Never stop the vehicle's launch or its joystick driver.
        from rclpy.qos import qos_profile_sensor_data
        seen=[]
        probe=self.node.create_subscription(Joy,self.topic,lambda _:seen.append(True),qos_profile_sensor_data)
        end=CLOCK()+1.3
        while CLOCK()<end:
            rclpy.spin_once(self.node,timeout_sec=.03)
            if seen: raise RuntimeError('Joy input already active')
        self.node.destroy_subscription(probe)
        self.check_sources(False)
        self.pub=self.node.create_publisher(Joy,self.topic,1)

    def check_sources(self,own):
        if self.live and any(Path('/dev/input').glob('js*')):
            raise RuntimeError('Local joystick connected')
        count=self.node.count_publishers(self.topic)
        if count>int(own):
            peers=self.node.get_publishers_info_by_topic(self.topic)
            names=[(p.node_namespace,p.node_name) for p in peers]
            expected=[('/aiformula_control','joy_node')]
            if own:expected.append(('/aiformula_control','udp_joy_node'))
            if not self.live or sorted(names)!=sorted(expected):
                raise RuntimeError('Conflicting Joy publisher')
        # Select only the existing disconnect semantics, never gate on a launch.
        if self.live:
            self.concept=self.node.count_publishers('/concept/gate/status')>0

    def publish(self,axes,buttons):
        msg=Joy()
        msg.header.stamp=self.node.get_clock().now().to_msg()
        msg.header.frame_id='joy'
        msg.axes=axes
        msg.buttons=buttons
        self.pub.publish(msg)
        self.previous=(axes,buttons)
        self.sent=CLOCK()

    def reset(self, reason='shutdown'):
        # Only a recently neutral Concept link can rejoin on a verified
        # neutral packet. No fabricated heartbeat during a radio gap.
        if reason!='udp_timeout':self.idle_until=0.
        active=self.active
        if active and self.concept and reason=='udp_timeout' and self.previous== (NEUTRAL,[0]*13):
            self.idle_until=self.last+.20
        self.active=False
        self.ready_at=0
        self.previous=None
        if not active:
            return
        if self.concept and self.idle_until and reason=='udp_timeout':
            print('neutral UDP gap, waiting for fresh input',flush=True)
            return
        if self.concept and reason in ('udp_timeout','pad_lost'):
            # One release makes Concept zero manual demand and pause. Do not
            # simulate continuing heartbeats. MapAssist has different handoff
            # semantics and must retain its original manual watchdog.
            self.publish(NEUTRAL.copy(),[0]*13)
            print(reason, 'sent one neutral Joy; awaiting real neutral',flush=True)
        else:
            print(reason,'publishing suspended',flush=True)

    def tick(self,now):
        if not rclpy.ok(): raise SystemExit()
        if now-self.checked>.05:
            self.checked=now
            rclpy.spin_once(self.node,timeout_sec=0)
            self.check_sources(True)
        if now-self.last>=.10: self.reset('udp_timeout')

    def accept(self,now,raw):
        if raw is None:
            self.reset('pad_lost')
            return b'W'
        self.last=now
        axes,buttons=convert(raw)
        if not self.active:
            if any(buttons) or any(abs(x-y)>.01 for x,y in zip(axes,NEUTRAL)):
                self.ready_at=0
                self.idle_until=0.
                return b'W'
            if self.concept and now<self.idle_until:
                self.ready_at=now
            self.idle_until=0.
            if not self.ready_at: self.ready_at=now+.75
            if now<self.ready_at: return b'W'
            self.active=True
            print('neutral confirmed:',self.topic,flush=True)
        if self.concept and idle_axes(axes):
            axes[1],axes[2],axes[3],axes[5]=0.,1.,0.,1.
        if (axes,buttons)!=self.previous or now-self.sent>=(.018 if self.concept else .045):
            self.publish(axes,buttons)
        return b'L' if self.live else b'T'

if __name__=='__main__':
    if sys.argv[1:] not in (['--live'],['--test']): raise SystemExit('select --test or --live')
    rclpy.init(args=[])
    bridge=Bridge(sys.argv[1]=='--live')
    try: receiver(bridge)
    finally:
        if rclpy.ok():
            bridge.reset()
            bridge.node.destroy_node()
            rclpy.shutdown()
