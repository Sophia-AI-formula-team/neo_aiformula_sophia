"""Connect the authenticated UDP DS4 to the Joy input owned by allnodes."""

from collections import deque
import json
import os
from pathlib import Path
import signal
import subprocess
import sys

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy
from std_msgs.msg import String

PAD_DIR = Path.home() / ".local/share/af-pad"
os.environ.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
sys.path.insert(0, str(PAD_DIR))
from bridge import Bridge, NEUTRAL, TOPIC, convert
from link import CAR, CLOCK, PORT, receiver

CONTROL = "/aiformula_control"
GATE_STATUS = f"{CONTROL}/motor_controller/gate_status"
THROTTLE = TOPIC + "_l2_throttle"


def process_args(pid):
    try:
        return Path(f"/proc/{pid}/cmdline").read_text().strip("\0").split("\0")
    except (OSError, UnicodeError):
        return []


def allnodes_joy():
    lock = Path.home() / ".local/state/aiformula/allnodes.lock"
    try:
        owner = int(lock.read_text().strip())
    except (OSError, ValueError) as error:
        raise RuntimeError("Start ordinary allnodes before connecting UDP Joy") from error
    if not any(Path(arg).name == "allnodes.launch.py" for arg in process_args(owner)):
        raise RuntimeError("UDP Joy requires the ordinary allnodes session")
    children = subprocess.run(
        ["ps", "--ppid", str(owner), "-o", "pid="],
        check=True, capture_output=True, text=True,
    ).stdout.split()
    remappers, joysticks = [], []
    for pid in map(int, children):
        args = process_args(pid)
        if f"joy_in:={TOPIC}" in args and f"joy_out:={THROTTLE}" in args:
            if any(Path(arg).name == "l2_throttle_joy_remap.py" for arg in args):
                remappers.append(pid)
        elif args and args[0] == "/opt/ros/foxy/lib/joy/joy_node" and f"joy:={TOPIC}" in args:
            joysticks.append((pid, args))
    if len(remappers) != 1 or len(joysticks) > 1:
        raise RuntimeError("Expected one allnodes joystick remapper and at most one local Joy source")
    return remappers[0], (joysticks[0] if joysticks else (None, []))


class UdpJoyHandoff:
    def __init__(self):
        self.remap_pid, (self.joy_pid, self.joy_args) = allnodes_joy()
        self.remap_args = process_args(self.remap_pid)
        self.probe = rclpy.create_node("oa_udp_joy_preflight", enable_rosout=False,
                                      start_parameter_services=False)
        self.gate = deque()
        self.last_raw = float("-inf")
        self.last_pad = float("-inf")
        self.neutral_since = None
        self.next_check = 0.0
        self.last_wait_message = None
        self.stop_requested = False
        self.bridge = None
        self.probe.create_subscription(String, GATE_STATUS, self.on_gate, qos_profile_sensor_data)
        self.probe.create_subscription(Joy, TOPIC, self.on_raw, qos_profile_sensor_data)
        print(f"UDP Joy listening at {CAR}:{PORT}; waiting for the DS4 to return to neutral", flush=True)

    def on_gate(self, msg):
        try:
            data = json.loads(msg.data)
            idle = (data["manual_held"] is False and data["command"] == [0, 0]
                    and data["can_data"] == [0] * 8)
        except (ValueError, TypeError, KeyError):
            idle = False
        now = CLOCK()
        self.gate.append((now, idle))
        while self.gate and now - self.gate[0][0] > 0.8:
            self.gate.popleft()

    def on_raw(self, _msg):
        self.last_raw = CLOCK()

    def tick(self, now):
        if not rclpy.ok():
            raise SystemExit()
        if self.bridge is not None:
            self.bridge.tick(now)
            return
        if not self.remap_args or process_args(self.remap_pid) != self.remap_args:
            raise RuntimeError("The allnodes joystick remapper exited")
        rclpy.spin_once(self.probe, timeout_sec=0)
        if now - self.last_pad >= 0.10:
            self.neutral_since = None

    def wait_for(self, reason):
        if reason != self.last_wait_message:
            print("UDP Joy waiting:", reason, flush=True)
            self.last_wait_message = reason
        return b"W"

    def accept(self, now, raw):
        if self.bridge is not None:
            return self.bridge.accept(now, raw)
        if raw is None:
            self.neutral_since = None
            return self.wait_for("the PC has no fresh DS4 input")
        self.last_pad = now
        axes, buttons = convert(raw)
        if any(buttons) or any(abs(axis - rest) > 0.01 for axis, rest in zip(axes, NEUTRAL)):
            self.neutral_since = None
            return self.wait_for("release the triggers and center the DS4")
        if self.neutral_since is None:
            self.neutral_since = now
        if now - self.neutral_since < 0.75 or now < self.next_check:
            return b"W"
        self.next_check = now + 0.2
        if (len(self.gate) < 5 or now - self.gate[-1][0] > 0.3
                or self.gate[-1][0] - self.gate[0][0] < 0.4
                or not all(idle for _, idle in self.gate)):
            return self.wait_for("the allnodes motor gate to report sustained zero output")
        if self.probe.count_publishers(GATE_STATUS) != 1 or self.probe.count_publishers(THROTTLE) != 1:
            return self.wait_for("one allnodes motor gate and one joystick remapper")
        if list(Path("/dev/input").glob("js*")) or now - self.last_raw < 0.8:
            return self.wait_for("the local joystick to be unplugged and inactive")
        pubs = self.probe.get_publishers_info_by_topic(TOPIC)
        if self.joy_pid is not None and process_args(self.joy_pid) == self.joy_args:
            if (len(pubs) != 1 or pubs[0].node_name != "joy_node"
                    or pubs[0].node_namespace != CONTROL):
                return self.wait_for("sole ownership by the original allnodes joy_node")
            if not self.stop_requested:
                try:
                    os.kill(self.joy_pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
                self.stop_requested = True
            return self.wait_for("the original allnodes joy_node to exit")
        if pubs:
            return self.wait_for("the raw Joy topic to be released")
        os.environ["AF_REMAP_PID"] = str(self.remap_pid)
        self.bridge = Bridge(live=True)
        self.probe.destroy_node()
        self.probe = None
        print("UDP Joy has the raw topic; confirming neutral before publishing", flush=True)
        return b"W"

    def close(self):
        if self.probe is not None:
            self.probe.destroy_node()
        if self.bridge is not None:
            self.bridge.reset()
            self.bridge.node.destroy_node()


def main():
    rclpy.init(args=["--ros-args", "--disable-external-lib-logs"])
    handoff = None
    try:
        handoff = UdpJoyHandoff()
        receiver(handoff)
    except KeyboardInterrupt:
        pass
    finally:
        if handoff is not None:
            handoff.close()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
