import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped


class NavigationNode(Node):
    def __init__(self):
        super().__init__('navigation_node')
        self.gps_sub = self.create_subscription(
            NavSatFix, '/mavros/global_position/global', self.gps_callback, qos_profile_sensor_data)
        self.imu_sub = self.create_subscription(
            Imu, '/mavros/imu/data', self.imu_callback, qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/navigation/status', 10)
        self.position_pub = self.create_publisher(PoseStamped, '/navigation/position', 10)
        self.waypoint_pub = self.create_publisher(String, '/navigation/waypoint_status', 10)
        self.latest_gps = None
        self.latest_imu = None
        self.timer = self.create_timer(1.0, self.publish_status)
        self.get_logger().info('Navigation node started')

    def gps_callback(self, msg):
        self.latest_gps = msg
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        pose.pose.position.x = msg.longitude
        pose.pose.position.y = msg.latitude
        pose.pose.position.z = msg.altitude
        self.position_pub.publish(pose)

    def imu_callback(self, msg):
        self.latest_imu = msg

    def publish_status(self):
        status = String()
        status.data = 'NAV_OK' if (self.latest_gps and self.latest_imu) else 'WAITING_FOR_DATA'
        self.status_pub.publish(status)
        wp = String()
        wp.data = 'NO_ACTIVE_WAYPOINT'
        self.waypoint_pub.publish(wp)


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
