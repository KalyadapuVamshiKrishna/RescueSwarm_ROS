import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image
import time


class SystemMonitor(Node):
    WATCHED = {
        '/navigation/status': 'NAVIGATION_NODE',
        '/camera/image_raw': 'CAMERA_NODE',
        '/lidar/obstacles': 'LIDAR_NODE',
        '/ai/detection': 'AI_NODE',
        '/comms/gcs_uplink': 'COMMUNICATION_NODE',
        '/mission/state': 'MISSION_MANAGER',
    }
    STALE_THRESHOLD_SEC = 3.0

    def __init__(self):
        super().__init__('system_monitor')
        self.last_seen = {}
        self.was_alive = {}
        self.alert_pub = self.create_publisher(String, '/system/alerts', 10)
        self.health_pub = self.create_publisher(String, '/system/health', 10)
        for topic in self.WATCHED:
            msg_type = Image if topic == '/camera/image_raw' else String
            self.create_subscription(msg_type, topic, self.make_callback(topic), 10)
        self.timer = self.create_timer(1.0, self.check_health)
        self.get_logger().info('System monitor started')

    def make_callback(self, topic):
        name = self.WATCHED[topic]
        def cb(msg):
            self.last_seen[name] = time.time()
            self.was_alive[name] = True
        return cb

    def check_health(self):
        now = time.time()
        down = []
        for name in self.WATCHED.values():
            last = self.last_seen.get(name)
            if last is None:
                continue
            if now - last > self.STALE_THRESHOLD_SEC:
                if self.was_alive.get(name):
                    alert = String()
                    alert.data = f'ALERT: {name}_DOWN — no data for {now - last:.1f}s'
                    self.alert_pub.publish(alert)
                    self.get_logger().warning(alert.data)
                    self.was_alive[name] = False
                down.append(name)
        health = String()
        if 'MISSION_MANAGER' in down:
            health.data = f'SAFE_STATE — mission_manager down, halting autonomy. Also down: {down}'
            self.get_logger().error(health.data)
        elif down:
            health.data = f'DEGRADED — down: {down}'
        else:
            health.data = 'HEALTHY — all 6 nodes reporting'
        self.health_pub.publish(health)


def main(args=None):
    rclpy.init(args=args)
    node = SystemMonitor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
