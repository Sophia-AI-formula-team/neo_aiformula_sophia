"""使用原车手柄节点。正常退出时回收节点，避免 SIGINT 被显示为故障。"""
import rclpy
from .neo.l2_throttle_joy_remap import L2ThrottleJoyRemap

def main(args=None):
    rclpy.init(args=args)
    node=L2ThrottleJoyRemap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
