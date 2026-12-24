"""Mode service: store 0/1 and publish the selected mode on /mode."""

import rclpy
from guide_dog_interfaces.srv import SetMode
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32


class ModeNode(Node):
    def __init__(self):
        super().__init__('mode_node')
        self.declare_parameter('initial_mode', 0)
        self.mode = int(self.get_parameter('initial_mode').value)
        if self.mode not in (0, 1):
            raise ValueError('initial_mode must be 0 or 1')

        # Historical C11 version: volatile durability is not visible to a
        # transient-local subscriber that joins later. Fixed in C14.
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE)
        self.mode_pub = self.create_publisher(Int32, '/mode', qos)
        self.create_service(SetMode, '/set_mode', self.on_set_mode)
        self.publish_mode()
        self.get_logger().info(f'mode_node ready: initial mode={self.mode}')

    def publish_mode(self):
        msg = Int32()
        msg.data = self.mode
        self.mode_pub.publish(msg)

    def on_set_mode(self, request, response):
        requested = int(request.mode)
        if requested not in (0, 1):
            response.success = False
            response.message = 'mode must be 0 or 1'
            self.get_logger().warning(f'rejected invalid mode {requested}')
            return response

        self.mode = requested
        self.publish_mode()
        response.success = True
        response.message = f'mode set to {self.mode}'
        self.get_logger().info(f'mode changed to {self.mode}')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = ModeNode()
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
