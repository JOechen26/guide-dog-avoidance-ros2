"""Virtual 2-D laser scanner publishing sensor_msgs/LaserScan."""

import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


class RadarNode(Node):
    def __init__(self):
        super().__init__('radar_node')
        self.declare_parameter('scan_rate_hz', 10.0)
        self.declare_parameter('sample_count', 61)
        self.declare_parameter('angle_min_rad', -1.0471975512)
        self.declare_parameter('angle_max_rad', 1.0471975512)
        self.declare_parameter('range_min', 0.05)
        self.declare_parameter('range_max', 4.0)
        self.declare_parameter('obstacle_x', 2.8)
        self.declare_parameter('obstacle_y', 0.0)
        self.declare_parameter('obstacle_radius', 0.2)

        self.scan_rate = float(self.get_parameter('scan_rate_hz').value)
        self.sample_count = int(self.get_parameter('sample_count').value)
        self.angle_min = float(self.get_parameter('angle_min_rad').value)
        self.angle_max = float(self.get_parameter('angle_max_rad').value)
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.obstacle_x = float(self.get_parameter('obstacle_x').value)
        self.obstacle_y = float(self.get_parameter('obstacle_y').value)
        self.obstacle_radius = float(self.get_parameter('obstacle_radius').value)
        if self.scan_rate <= 0.0 or self.sample_count < 2 or self.angle_max <= self.angle_min:
            raise ValueError('invalid radar geometry or scan rate')

        self.angle_increment = (self.angle_max - self.angle_min) / (self.sample_count - 1)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.sensor_pose = None
        self.waiting_reported = False

        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.timer = self.create_timer(1.0 / self.scan_rate, self.publish_scan)
        self.get_logger().info('radar_node ready: publishing /scan in frame laser')

    def read_sensor_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform('map', 'laser', Time())
        except TransformException as exc:
            if not self.waiting_reported:
                self.get_logger().info(f'waiting for map -> laser: {exc}')
                self.waiting_reported = True
            return None

        q = transform.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (transform.transform.translation.x,
                transform.transform.translation.y, yaw)

    def ray_range(self, sx, sy, yaw, beam_angle):
        direction = yaw + beam_angle
        dx, dy = math.cos(direction), math.sin(direction)
        fx, fy = sx - self.obstacle_x, sy - self.obstacle_y
        b = 2.0 * (fx * dx + fy * dy)
        c = fx * fx + fy * fy - self.obstacle_radius ** 2
        discriminant = b * b - 4.0 * c
        if discriminant < 0.0:
            return float('inf')
        distance = (-b - math.sqrt(discriminant)) / 2.0
        if self.range_min <= distance <= self.range_max:
            return float(distance)
        return float('inf')

    def publish_scan(self):
        # Historical C06 version: read the sensor pose only once.
        if self.sensor_pose is None:
            self.sensor_pose = self.read_sensor_pose()
            if self.sensor_pose is None:
                return

        sx, sy, yaw = self.sensor_pose
        ranges = [self.ray_range(sx, sy, yaw, self.angle_min + i * self.angle_increment)
                  for i in range(self.sample_count)]
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'laser'
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment
        scan.scan_time = 1.0 / self.scan_rate
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = ranges
        self.scan_pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = RadarNode()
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
