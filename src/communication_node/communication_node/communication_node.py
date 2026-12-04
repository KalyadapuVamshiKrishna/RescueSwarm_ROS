import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32
from geometry_msgs.msg import PoseStamped, Point
import time


class CommunicationNode(Node):
    def __init__(self):
        super().__init__('communication_node')
        self.nav_status_sub = self.create_subscription(String, '/navigation/status', self.nav_status_cb, 10)
        self.position_sub = self.create_subscription(PoseStamped, '/navigation/position', self.position_cb, 10)
        self.detection_sub = self.create_subscription(String, '/ai/detection', self.detection_cb, 10)
        self.confidence_sub = self.create_subscription(Float32, '/ai/confidence', self.confidence_cb, 10)
        self.target_sub = self.create_subscription(Point, '/ai/target_coordinates', self.target_cb, 10)
        self.obstacle_sub = self.create_subscription(String, '/lidar/obstacles', self.obstacle_cb, 10)
        self.mission_state_sub = self.create_subscription(String, '/mission/state', self.mission_state_cb, 10)
        self.gcs_pub = self.create_publisher(String, '/comms/gcs_uplink', 10)
        self.status_pub = self.create_publisher(String, '/comms/status', 10)

        self.nav_status = 'UNKNOWN'
        self.position = None
        self.detection = 'UNKNOWN'
        self.confidence = 0.0
        self.obstacle_status = 'UNKNOWN'
        self.mission_state = 'UNKNOWN'
        self.last_seen = {}

        self.timer = self.create_timer(1.0, self.send_to_gcs)
        self.get_logger().info('Communication node started')

    def _touch(self, key):
        self.last_seen[key] = time.time()

    def nav_status_cb(self, msg):
        self.nav_status = msg.data
        self._touch('nav')

    def position_cb(self, msg):
        self.position = msg.pose.position
        self._touch('position')

    def detection_cb(self, msg):
        self.detection = msg.data
        self._touch('ai')

    def confidence_cb(self, msg):
        self.confidence = msg.data

    def target_cb(self, msg):
        pass

    def obstacle_cb(self, msg):
        self.obstacle_status = msg.data
        self._touch('lidar')

    def mission_state_cb(self, msg):
        self.mission_state = msg.data
        self._touch('mission')

    def send_to_gcs(self):
        pos_str = 'NO_POS'
        if self.position:
            pos_str = f'{self.position.x:.5f},{self.position.y:.5f},{self.position.z:.1f}'
        payload = (
            f'MISSION:{self.mission_state} | NAV:{self.nav_status} | POS:{pos_str} | '
            f'AI:{self.detection}({self.confidence:.2f}) | LIDAR:{self.obstacle_status}'
        )
        msg = String()
        msg.data = payload
        self.gcs_pub.publish(msg)

        now = time.time()
        stale = [k for k, t in self.last_seen.items() if now - t > 5.0]
        expected = {'nav', 'position', 'ai', 'lidar', 'mission'}
        missing = expected - self.last_seen.keys()
        status_msg = String()
        status_msg.data = 'ALL_LINKS_OK' if not (stale or missing) else \
            f'DEGRADED - stale:{stale} missing:{list(missing)}'
        self.status_pub.publish(status_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CommunicationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
