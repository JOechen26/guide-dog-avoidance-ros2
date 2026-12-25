"""Safety arbiter: combine /scan, /mode and guide request into /cmd_vel."""

import math

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32


class DecisionNode(Node):
    def __init__(self):
        super().__init__('decision_node')
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('safe_distance', 1.0)
        self.declare_parameter('right_turn_speed', 0.6)
        self.declare_parameter('command_timeout', 0.3)
        self.declare_parameter('front_half_angle_rad', 0.2617993878)

        self.control_rate = float(self.get_parameter('control_rate_hz').value)
        # Live values; changed by on_parameters without restarting the node.
        self.safe_distance = float(self.get_parameter('safe_distance').value)
        self.right_turn_speed = float(self.get_parameter('right_turn_speed').value)
        self.command_timeout = float(self.get_parameter('command_timeout').value)
        self.front_half_angle = float(
            self.get_parameter('front_half_angle_rad').value)
        if self.control_rate <= 0.0 or self.safe_distance <= 0.0:
            raise ValueError('invalid decision parameters')

        self.mode = 0
        self.front_distance = float('inf')
        self.last_scan = None
        self.guide_vx = 0.0
        self.guide_wz = 0.0
        self.last_guide_time = None

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        mode_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Int32, '/mode', self.on_mode, mode_qos)
        self.create_subscription(
            Twist, '/guide/cmd_vel', self.on_guide_cmd, 10)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.timer = self.create_timer(1.0 / self.control_rate, self.on_timer)
        self.get_logger().info(
            f'decision_node ready: mode=0, safe_distance={self.safe_distance:.2f} m')

    def on_scan(self, msg):
        front = float('inf')
        for index, value in enumerate(msg.ranges):
            angle = msg.angle_min + index * msg.angle_increment
            distance = float(value)
            if abs(angle) <= self.front_half_angle and math.isfinite(distance):
                front = min(front, distance)
        self.front_distance = front
        self.last_scan = msg

    def on_mode(self, msg):
        mode = int(msg.data)
        if mode in (0, 1):
            if mode != self.mode:
                self.get_logger().info(f'mode changed to {mode}')
            self.mode = mode
        else:
            self.get_logger().warning(f'ignored invalid mode {mode}')

    def on_guide_cmd(self, msg):
        self.guide_vx = float(msg.linear.x)
        self.guide_wz = float(msg.angular.z)
        self.last_guide_time = self.get_clock().now()

    def on_parameters(self, params):
        updates = {}
        for param in params:
            if param.name not in ('safe_distance', 'right_turn_speed', 'command_timeout'):
                continue
            try:
                value = float(param.value)
            except (TypeError, ValueError):
                return SetParametersResult(
                    successful=False, reason=f'{param.name} must be numeric')
            if not math.isfinite(value) or value <= 0.0:
                return SetParametersResult(
                    successful=False, reason=f'{param.name} must be greater than zero')
            updates[param.name] = value

        # Apply only after every requested value passed validation.
        for name, value in updates.items():
            setattr(self, name, value)
            self.get_logger().info(f'{name} updated to {value:.2f}')
        return SetParametersResult(successful=True)

    def on_timer(self):
        now = self.get_clock().now()
        fresh = False
        if self.last_guide_time is not None:
            age = (now - self.last_guide_time).nanoseconds * 1e-9
            fresh = age <= self.command_timeout

        cmd = Twist()
        if fresh:
            if self.front_distance < self.safe_distance:
                if self.mode == 1:
                    cmd.angular.z = -self.right_turn_speed
            else:
                cmd.linear.x = self.guide_vx
                cmd.angular.z = self.guide_wz
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = DecisionNode()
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
