import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class CameraNode(Node):
    """Relays the bridged Gazebo camera feed onto our own /camera/image_raw
    topic, so downstream nodes (ai_node) don't need to know it came from
    Gazebo specifically."""
    def __init__(self):
        super().__init__('camera_node')
        self.publisher = self.create_publisher(Image, '/camera/image_raw', 10)
        self.sub = self.create_subscription(
            Image, '/rescueswarm/camera/image', self.relay, 10)
        self.get_logger().info('Camera node started (relaying Gazebo feed)')

    def relay(self, msg):
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
