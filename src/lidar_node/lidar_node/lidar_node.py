import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class LidarNode(Node):
    """Relays the bridged Gazebo LiDAR scan, and derives the same
    obstacle-detection status our synthetic version used to produce."""
    def __init__(self):
        super().__init__('lidar_node')
        self.scan_pub = self.create_publisher(LaserScan, '/lidar/scan', 10)
        self.obstacle_pub = self.create_publisher(String, '/lidar/obstacles', 10)
        self.sub = self.create_subscription(
            LaserScan, '/rescueswarm/lidar/scan', self.on_scan, 10)
        self.get_logger().info('LiDAR node started (relaying Gazebo scan)')

    def on_scan(self, msg):
        self.scan_pub.publish(msg)
        close = [r for r in msg.ranges if 0.1 < r < 3.0]
        status = String()
        status.data = f'OBSTACLES_DETECTED:{len(close)}' if close else 'CLEAR'
        self.obstacle_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = LidarNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
