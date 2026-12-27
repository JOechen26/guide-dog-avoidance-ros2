#!/usr/bin/env python3
"""Optional QoS experiment source: a reliable stream with a sequence number."""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt64MultiArray


class QosProbe(Node):
    def __init__(self):
        super().__init__('qos_probe')
        self.declare_parameter('rate_hz', 200.0)
        self.declare_parameter('payload_words', 2048)
        self.rate_hz = float(self.get_parameter('rate_hz').value)
        self.payload_words = int(self.get_parameter('payload_words').value)
        if self.rate_hz <= 0.0 or self.payload_words < 2:
            raise ValueError('rate_hz must be > 0 and payload_words must be >= 2')

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1000,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE)
        self.publisher = self.create_publisher(
            UInt64MultiArray, '/qos_probe', qos)
        self.message = UInt64MultiArray()
        self.message.data = [0] * self.payload_words
        self.sequence = 0
        self.timer = self.create_timer(1.0 / self.rate_hz, self.on_timer)
        self.get_logger().info(
            f'qos_probe ready: rate={self.rate_hz:.1f} Hz, '
            f'payload_words={self.payload_words}')

    def on_timer(self):
        self.message.data[0] = self.sequence
        self.message.data[1] = self.sequence + 1
        self.publisher.publish(self.message)
        self.sequence += 1


def main(args=None):
    rclpy.init(args=args)
    node = QosProbe()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
