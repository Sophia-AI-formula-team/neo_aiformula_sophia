"""Consume simulated CAN frames in isolation. This node never opens a CAN device."""
from contextlib import nullcontext
import os
import time

import rclpy
from can_msgs.msg import Frame
from rclpy.node import Node


def main(args=None):
    rclpy.init(args=args)
    node = Node('virtual_receiver', namespace='/concept/replay')
    try:
        # Use the existing receiver so offline measurement preserves the gate's
        # one-sender/one-receiver invariant. The real vehicle never starts it.
        path = os.environ.get('CONCEPT_REPLAY_CAN_TRACE')
        with (open(path, 'x', encoding='utf-8') if path else nullcontext(None)) as receipt:
            def receive(msg):
                if receipt is not None:
                    stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                    receipt.write('%d,%d,%d,%s\n' % (
                        time.time_ns(), stamp, msg.id, bytes(msg.data[:msg.dlc]).hex()))

            node.create_subscription(Frame, '/concept/replay/reference_signal', receive, 1)
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
