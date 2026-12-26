"""Guide-to action server: turns a target point into a velocity request."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from guide_dog_interfaces.action import GuideTo
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


class GuideNode(Node):
    def __init__(self):
        super().__init__('guide_node')
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('max_linear_speed', 0.2)
        self.declare_parameter('max_angular_speed', 0.8)
        self.declare_parameter('goal_tolerance', 0.12)
        self.declare_parameter('distance_gain', 0.8)
        self.declare_parameter('heading_gain', 1.5)
        self.declare_parameter('heading_tolerance', 0.15)

        self.control_rate = float(self.get_parameter('control_rate_hz').value)
        self.max_linear = float(self.get_parameter('max_linear_speed').value)
        self.max_angular = float(self.get_parameter('max_angular_speed').value)
        self.goal_tolerance = float(self.get_parameter('goal_tolerance').value)
        self.distance_gain = float(self.get_parameter('distance_gain').value)
        self.heading_gain = float(self.get_parameter('heading_gain').value)
        self.heading_tolerance = float(self.get_parameter('heading_tolerance').value)
        if self.control_rate <= 0.0 or self.goal_tolerance <= 0.0:
            raise ValueError('invalid guide timing or goal tolerance')

        self.x = None
        self.y = None
        self.yaw = 0.0
        self.active_goal = False
        self.callback_group = ReentrantCallbackGroup()
        self.cmd_pub = self.create_publisher(Twist, '/guide/cmd_vel', 10)
        self.create_subscription(
            Odometry, '/odom', self.on_odom, 10,
            callback_group=self.callback_group)
        self.action_server = ActionServer(
            self, GuideTo, 'guide_to',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group)
        self.get_logger().info('guide_node ready: action /guide_to')

    def on_odom(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        self.x = float(pose.position.x)
        self.y = float(pose.position.y)
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def goal_callback(self, goal_request):
        if not (math.isfinite(goal_request.target_x)
                and math.isfinite(goal_request.target_y)):
            self.get_logger().warning('goal rejected: non-finite target')
            return GoalResponse.REJECT
        if self.active_goal:
            self.get_logger().warning('goal rejected: another goal is active')
            return GoalResponse.REJECT
        self.active_goal = True
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info('cancel request accepted')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        target_x = float(goal_handle.request.target_x)
        target_y = float(goal_handle.request.target_y)
        result = GuideTo.Result()
        feedback = GuideTo.Feedback()
        self.get_logger().info(f'guiding to ({target_x:.2f}, {target_y:.2f})')

        if self.x is None or self.y is None:
            self.stop_robot()
            result.success = False
            result.message = 'odometry not ready'
            goal_handle.abort()
            self.active_goal = False
            return result

        period = 1.0 / self.control_rate
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.stop_robot()
                goal_handle.canceled()
                result.success = False
                result.message = 'goal canceled'
                self.active_goal = False
                return result

            dx = target_x - self.x
            dy = target_y - self.y
            distance = math.hypot(dx, dy)

            if distance <= self.goal_tolerance:
                self.stop_robot()
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.success = False
                    result.message = 'goal canceled'
                else:
                    goal_handle.succeed()
                    result.success = True
                    result.message = 'goal reached'
                self.active_goal = False
                return result

            heading_error = math.atan2(
                math.sin(math.atan2(dy, dx) - self.yaw),
                math.cos(math.atan2(dy, dx) - self.yaw))
            cmd = Twist()
            cmd.angular.z = max(-self.max_angular, min(
                self.max_angular, self.heading_gain * heading_error))
            if abs(heading_error) <= self.heading_tolerance:
                cmd.linear.x = max(0.0, min(
                    self.max_linear, self.distance_gain * distance))
            self.cmd_pub.publish(cmd)

            feedback.remaining_distance = float(distance)
            goal_handle.publish_feedback(feedback)
            time.sleep(period)

        self.stop_robot()
        result.success = False
        result.message = 'node shutting down'
        goal_handle.abort()
        self.active_goal = False
        return result


def main(args=None):
    rclpy.init(args=args)
    node = GuideNode()
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        rclpy.spin(node, executor=executor)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
