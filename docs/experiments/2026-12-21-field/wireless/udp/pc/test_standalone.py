"""Exercise the direct publisher only in an isolated local ROS graph."""
import os,time
assert os.environ.get('ROS_LOCALHOST_ONLY')=='1' and os.environ.get('ROS_DOMAIN_ID')=='87'
import rclpy
from sensor_msgs.msg import Joy
from bridge import Bridge,TOPIC
rclpy.init(args=[])
n=rclpy.create_node('af_check_direct')
assert n.count_publishers(TOPIC)==0
frames=[]
n.create_subscription(Joy,TOPIC,lambda m:frames.append(m),10)
b=Bridge(True)
def feed(seconds):
    start=len(frames)
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        now=time.monotonic()
        b.tick(now)
        b.accept(now,[0,0,-32767,0,0,-32767,0,0,0])
        rclpy.spin_once(n,timeout_sec=.01)
    assert len(frames)>start and all(list(m.axes)==[0,0,1,0,0,1,0,0] and not any(m.buttons) for m in frames)
    print('received',len(frames)-start)
feed(1.4)
for _ in range(2):
    driver=rclpy.create_node('joy_node',namespace='/aiformula_control')
    driver.create_publisher(Joy,TOPIC,10)
    feed(.5)
    driver.destroy_node()
    feed(.5)
print('PASS standalone + silent driver start/stop/restart',len(frames))
b.node.destroy_node()
n.destroy_node()
rclpy.shutdown()
