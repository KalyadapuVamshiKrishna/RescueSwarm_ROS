import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.command_pub = self.create_publisher(String, '/mission/command', 10)
        self.alert_pub = self.create_publisher(String, '/mission/alerts', 10)
        self.nav_sub = self.create_subscription(String, '/navigation/status', self.nav_callback, 10)
        self.obstacle_sub = self.create_subscription(String, '/lidar/obstacles', self.obstacle_callback, 10)
        self.state = 'IDLE'
        self.nav_ready = False
        self.ticks_in_state = 0
        self.last_nav_update = None
        self.timer = self.create_timer(1.0, self.tick)
        self.get_logger().info('Mission manager started')

    def nav_callback(self, msg):
        self.nav_ready = (msg.data == 'NAV_OK')
        self.last_nav_update = self.get_clock().now()

    def obstacle_callback(self, msg):
        if msg.data.startswith('OBSTACLES_DETECTED') and self.state == 'SEARCH':
            self.get_logger().warning(f'Obstacle reported mid-search: {msg.data}')

    def transition(self, new_state):
        self.get_logger().info(f'State change: {self.state} -> {new_state}')
        self.state = new_state
        self.ticks_in_state = 0

    def tick(self):
        self.ticks_in_state += 1
        if self.last_nav_update:
            age = (self.get_clock().now() - self.last_nav_update).nanoseconds / 1e9
            if age > 3.0:
                alert = String()
                alert.data = f'NAV_FAILURE_DETECTED — no nav update for {age:.1f}s, mission {self.state}'
                self.alert_pub.publish(alert)
                self.get_logger().error(alert.data)

        if self.state == 'IDLE' and self.nav_ready:
            self.transition('TAKEOFF')
            self.publish_command('TAKEOFF')
        elif self.state == 'TAKEOFF' and self.ticks_in_state >= 3:
            self.transition('SEARCH')
            self.publish_command('BEGIN_SEARCH_PATTERN')
        elif self.state == 'SEARCH' and self.ticks_in_state >= 8:
            self.transition('VICTIM_DETECTED')
            self.publish_command('MARK_TARGET')
        elif self.state == 'VICTIM_DETECTED' and self.ticks_in_state >= 3:
            self.transition('RTL')
            self.publish_command('RETURN_TO_LAUNCH')

        state_msg = String()
        state_msg.data = self.state
        self.state_pub.publish(state_msg)

    def publish_command(self, cmd):
        msg = String()
        msg.data = cmd
        self.command_pub.publish(msg)
        self.get_logger().info(f'Command issued: {cmd}')


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
