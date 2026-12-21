"""Start the independent receiver. Never terminate a vehicle process."""
import socket,sys,subprocess as sp
from pathlib import Path
from link import CAR,PORT
if sys.argv[1:]!=['--live']:sys.exit('Use reconnect.py --check for diagnostics')
with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
    try:s.bind((CAR,PORT))
    except OSError as e:
        if e.errno!=98:raise
        # An existing OA session may already publish this exact topic.
        check=sp.run(['/bin/bash','-c',"""source /opt/ros/foxy/setup.bash && exec python3 - <<'END'
import sys,rclpy,time
from sensor_msgs.msg import Joy
from rclpy.qos import qos_profile_sensor_data
rclpy.init(args=[])
n=rclpy.create_node('af_check_existing_joy')
t='/aiformula_control/joy_node/joy'
seen=[]
n.create_subscription(Joy,t,lambda m:seen.append(time.monotonic()),qos_profile_sensor_data)
end=time.monotonic()+5
while time.monotonic()<end:
    rclpy.spin_once(n,timeout_sec=.05)
    if len(seen)>=2 and time.monotonic()-seen[-1]<.2 and any(p.node_name=='udp_joy_node' for p in n.get_publishers_info_by_topic(t)):
        print('UDP 手柄已在发布 '+t+'，未重复启动。')
        sys.exit(0)
sys.exit(1)
END"""])
        if check.returncode:sys.exit('UDP 端口已占用，未确认原话题有手柄数据。')
        sys.exit(0)
if any(Path('/dev/input').glob('js*')):sys.exit('车端本地手柄仍已连接。')
sp.run(['systemd-run','--user','--quiet','--collect','--unit=af-pad-ros',
        '/bin/bash','-c','source /opt/ros/foxy/setup.bash && exec /usr/bin/python3 -u ~/.local/share/af-pad/bridge.py --live'],check=True)
import time
for _ in range(18):
    time.sleep(.35)
    r=sp.run(['systemctl','--user','status','af-pad-ros','--no-pager','-n','10'],capture_output=True,text=True)
    if r.returncode:sys.exit('发布器未启动，请检查是否已有手柄输入。')
    if 'neutral confirmed:' in r.stdout:
        print('已开始发布 /aiformula_control/joy_node/joy')
        break
else:print('接收程序已启动，等待手柄连接并回中。')
