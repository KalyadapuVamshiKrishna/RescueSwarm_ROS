#!/usr/bin/env python3
"""
Drone Keyboard Teleoperation
w/s = forward/back  a/d = left/right
r/f = up/down       q/e = yaw
x   = stop          +/- = speed
"""
import sys, tty, termios, threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

BANNER = """
╔══════════════════════════════╗
║    DRONE TELEOP              ║
║  w/s  forward / back         ║
║  a/d  left    / right        ║
║  r/f  up      / down         ║
║  q/e  yaw left/right         ║
║  x    STOP                   ║
║  +/-  speed up/down          ║
║  Ctrl+C quit                 ║
╚══════════════════════════════╝
"""

KEYS = {
    'w': ( 1, 0, 0, 0),
    's': (-1, 0, 0, 0),
    'a': ( 0, 1, 0, 0),
    'd': ( 0,-1, 0, 0),
    'r': ( 0, 0, 1, 0),
    'f': ( 0, 0,-1, 0),
    'q': ( 0, 0, 0, 1),
    'e': ( 0, 0, 0,-1),
}

def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

class TeleopNode(Node):
    def __init__(self):
        super().__init__('teleop_node')
        self.pub   = self.create_publisher(Twist, '/cmd_vel', 10)
        self.twist = Twist()
        self.speed = 0.5
        self.lock  = threading.Lock()
        self.running = True
        self.create_timer(0.05, self._publish)
        self.get_logger().info(BANNER)

    def _publish(self):
        with self.lock:
            self.pub.publish(self.twist)

    def apply_key(self, key):
        with self.lock:
            if key == 'x':
                self.twist = Twist()
            elif key == '+':
                self.speed = min(1.0, self.speed + 0.1)
                self.get_logger().info(f'Speed: {self.speed:.1f}')
            elif key == '-':
                self.speed = max(0.1, self.speed - 0.1)
                self.get_logger().info(f'Speed: {self.speed:.1f}')
            elif key in KEYS:
                vx,vy,vz,az = KEYS[key]
                self.twist.linear.x  = vx * 2.0 * self.speed
                self.twist.linear.y  = vy * 2.0 * self.speed
                self.twist.linear.z  = vz * 1.5 * self.speed
                self.twist.angular.z = az * 1.0 * self.speed
            else:
                self.twist = Twist()

    def run(self):
        settings = termios.tcgetattr(sys.stdin)
        try:
            while self.running and rclpy.ok():
                key = get_key(settings)
                if key == '\x03':
                    break
                self.apply_key(key)
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
            self.pub.publish(Twist())

def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
    t = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    t.start()
    try:
        node.run()
    finally:
        node.running = False
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
