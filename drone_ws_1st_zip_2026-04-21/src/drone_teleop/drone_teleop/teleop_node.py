#!/usr/bin/env python3
"""
Drone Teleoperation Node
========================
Reads keyboard input and publishes geometry_msgs/Twist on /cmd_vel.

Key bindings:
  W / S   → forward / backward  (linear.x)
  A / D   → left / right        (linear.y)
  Q / E   → up / down           (linear.z)
  Z / X   → yaw left / right    (angular.z)
  Tab     → toggle MANUAL / AUTO mode
  Space   → emergency stop (zero all velocities)
  Ctrl+C  → exit
"""

import sys
import tty
import termios
import threading
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String


# Velocity limits — realistic for a small quadcopter
MAX_LINEAR_XY  = 2.0   # m/s horizontal
MAX_LINEAR_Z   = 1.0   # m/s vertical
MAX_ANGULAR_Z  = 1.5   # rad/s yaw rate

# Step size per keypress
STEP_LINEAR_XY = 0.2
STEP_LINEAR_Z  = 0.1
STEP_ANGULAR_Z = 0.2

MANUAL_MODE = 'MANUAL'
AUTO_MODE   = 'AUTO'

INSTRUCTIONS = """
╔══════════════════════════════════════╗
║      DRONE TELEOPERATION NODE       ║
╠══════════════════════════════════════╣
║  W / S     → Forward  / Backward    ║
║  A / D     → Left     / Right       ║
║  Q / E     → Up       / Down        ║
║  Z / X     → Yaw Left / Yaw Right   ║
║  Space     → Emergency STOP         ║
║  Tab       → Toggle MANUAL / AUTO   ║
║  Ctrl+C    → Quit                   ║
╚══════════════════════════════════════╝
"""


def get_key(settings):
    """Read a single keypress without blocking the terminal."""
    tty.setraw(sys.stdin.fileno())
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


class TeleopNode(Node):

    def __init__(self):
        super().__init__('drone_teleop_node')

        # Publisher: velocity commands
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Publisher: current mode so navigation node knows when to take over
        self.mode_pub = self.create_publisher(String, '/drone_mode', 10)

        # Current velocity state
        self.twist = Twist()

        # Operating mode
        self.mode = MANUAL_MODE

        # Publish at 20 Hz even when no key is pressed (keeps drone stable)
        self.timer = self.create_timer(0.05, self.publish_cmd)

        self.get_logger().info(INSTRUCTIONS)
        self.get_logger().info(f'Mode: {self.mode}')

    def publish_cmd(self):
        """Called by timer at 20 Hz — publishes current twist."""
        if self.mode == MANUAL_MODE:
            self.cmd_pub.publish(self.twist)

        # Always broadcast current mode
        mode_msg = String()
        mode_msg.data = self.mode
        self.mode_pub.publish(mode_msg)

    def handle_key(self, key):
        """Map a keypress to a velocity change."""

        if key == '\x03':  # Ctrl+C
            return False   # Signal shutdown

        elif key == '\t':  # Tab — toggle mode
            if self.mode == MANUAL_MODE:
                self.mode = AUTO_MODE
                self.zero_twist()   # Stop drone when handing over to auto
                self.get_logger().info('Switched to AUTO mode')
            else:
                self.mode = MANUAL_MODE
                self.get_logger().info('Switched to MANUAL mode')

        elif key == ' ':   # Space — emergency stop
            self.zero_twist()
            self.get_logger().info('EMERGENCY STOP')

        elif self.mode == MANUAL_MODE:
            # ── Linear X (forward/back) ──
            if key == 'w':
                self.twist.linear.x = min(
                    self.twist.linear.x + STEP_LINEAR_XY, MAX_LINEAR_XY)
            elif key == 's':
                self.twist.linear.x = max(
                    self.twist.linear.x - STEP_LINEAR_XY, -MAX_LINEAR_XY)

            # ── Linear Y (left/right strafe) ──
            elif key == 'a':
                self.twist.linear.y = min(
                    self.twist.linear.y + STEP_LINEAR_XY, MAX_LINEAR_XY)
            elif key == 'd':
                self.twist.linear.y = max(
                    self.twist.linear.y - STEP_LINEAR_XY, -MAX_LINEAR_XY)

            # ── Linear Z (altitude) ──
            elif key == 'q':
                self.twist.linear.z = min(
                    self.twist.linear.z + STEP_LINEAR_Z, MAX_LINEAR_Z)
            elif key == 'e':
                self.twist.linear.z = max(
                    self.twist.linear.z - STEP_LINEAR_Z, -MAX_LINEAR_Z)

            # ── Angular Z (yaw) ──
            elif key == 'z':
                self.twist.angular.z = min(
                    self.twist.angular.z + STEP_ANGULAR_Z, MAX_ANGULAR_Z)
            elif key == 'x':
                self.twist.angular.z = max(
                    self.twist.angular.z - STEP_ANGULAR_Z, -MAX_ANGULAR_Z)

            # Log current velocity
            self.get_logger().info(
                f'vx={self.twist.linear.x:.1f} '
                f'vy={self.twist.linear.y:.1f} '
                f'vz={self.twist.linear.z:.1f} '
                f'wz={self.twist.angular.z:.1f}'
            )

        return True  # Continue running

    def zero_twist(self):
        """Zero all velocities."""
        self.twist = Twist()


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()

    # Save terminal settings so we can restore them on exit
    settings = termios.tcgetattr(sys.stdin)

    # Spin ROS2 in a background thread so the main thread can read keys
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        while True:
            key = get_key(settings)
            if not node.handle_key(key):
                break
    except Exception as e:
        node.get_logger().error(f'Teleop error: {e}')
    finally:
        # Restore terminal and send a stop command before exiting
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.zero_twist()
        node.cmd_pub.publish(node.twist)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
