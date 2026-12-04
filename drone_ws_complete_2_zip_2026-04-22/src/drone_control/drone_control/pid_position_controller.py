#!/usr/bin/env python3
"""
PID Position Controller  (drone_control package)
================================================
Listens to a target pose and drives the drone to it using cascaded PID.

Topics
------
  sub: /simple_drone/gt_pose      (geometry_msgs/Pose)    — live position
  sub: /simple_drone/odometry     (nav_msgs/Odometry)     — fallback
  sub: /drone/target_pose         (geometry_msgs/Point)   — desired XYZ
  pub: /simple_drone/cmd_vel      (geometry_msgs/Twist)   — velocity cmd

Services
--------
  /drone/control/enable   (std_srvs/SetBool)  — enable / disable controller
  /drone/control/hover    (std_srvs/Trigger)  — hold current position
"""

import threading
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_srvs.srv import Trigger, SetBool
from geometry_msgs.msg import Twist, Pose, Point
from nav_msgs.msg import Odometry


class PID:
    """Single-axis PID with anti-windup."""

    def __init__(self, kp, ki, kd, limit, dt):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.limit = limit
        self.dt    = dt
        self._i    = 0.0
        self._prev = 0.0

    def reset(self):
        self._i = self._prev = 0.0

    def step(self, error):
        self._i += error * self.dt
        # anti-windup clamp
        self._i = max(-self.limit, min(self.limit, self._i))
        d = (error - self._prev) / self.dt
        self._prev = error
        out = self.kp * error + self.ki * self._i + self.kd * d
        return max(-self.limit, min(self.limit, out))


class PIDPositionController(Node):

    DT = 0.05   # 20 Hz

    def __init__(self):
        super().__init__('pid_position_controller')

        # ── parameters ──────────────────────────────────────────────────────
        self.declare_parameter('drone_ns', '/simple_drone')
        ns = self.get_parameter('drone_ns').value

        # PID gains  (tuned for sjtu_drone in Gazebo)
        self.pid_x = PID(kp=0.8,  ki=0.0, kd=0.15, limit=1.5,  dt=self.DT)
        self.pid_y = PID(kp=0.8,  ki=0.0, kd=0.15, limit=1.5,  dt=self.DT)
        self.pid_z = PID(kp=1.0,  ki=0.05, kd=0.2, limit=1.0,  dt=self.DT)

        # ── state ────────────────────────────────────────────────────────────
        self.lock    = threading.Lock()
        self.enabled = False
        self.pos     = Point()
        self.target  = Point()

        # ── QoS ──────────────────────────────────────────────────────────────
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        # ── pub / sub ────────────────────────────────────────────────────────
        self.cmd_pub = self.create_publisher(Twist, f'{ns}/cmd_vel', 10)
        self.create_subscription(Pose,     f'{ns}/gt_pose',   self._pose_cb,   qos)
        self.create_subscription(Odometry, f'{ns}/odometry',  self._odom_cb,   qos)
        self.create_subscription(Point,    '/drone/target_pose', self._target_cb, 10)

        # ── services ─────────────────────────────────────────────────────────
        self.create_service(SetBool, '/drone/control/enable', self._svc_enable)
        self.create_service(Trigger, '/drone/control/hover',  self._svc_hover)

        # ── timer ────────────────────────────────────────────────────────────
        self.create_timer(self.DT, self._loop)

        self.get_logger().info(
            'PIDPositionController ready. '
            'Enable via /drone/control/enable and publish to /drone/target_pose')

    # ── callbacks ─────────────────────────────────────────────────────────────

    def _pose_cb(self, msg: Pose):
        with self.lock:
            self.pos.x = msg.position.x
            self.pos.y = msg.position.y
            self.pos.z = msg.position.z

    def _odom_cb(self, msg: Odometry):
        with self.lock:
            p = msg.pose.pose.position
            self.pos.x, self.pos.y, self.pos.z = p.x, p.y, p.z

    def _target_cb(self, msg: Point):
        with self.lock:
            self.target.x = msg.x
            self.target.y = msg.y
            self.target.z = msg.z
        self.get_logger().info(f'New target → ({msg.x:.2f},{msg.y:.2f},{msg.z:.2f})')

    # ── services ──────────────────────────────────────────────────────────────

    def _svc_enable(self, req, res):
        with self.lock:
            self.enabled = req.data
            if req.data:
                # zero target = hover at current position
                self.target.x = self.pos.x
                self.target.y = self.pos.y
                self.target.z = self.pos.z
                self.pid_x.reset(); self.pid_y.reset(); self.pid_z.reset()
        res.success = True
        res.message = 'Enabled' if req.data else 'Disabled'
        self.get_logger().info(f'PIDController {res.message}')
        return res

    def _svc_hover(self, _, res):
        with self.lock:
            self.target.x = self.pos.x
            self.target.y = self.pos.y
            self.target.z = self.pos.z
            self.pid_x.reset(); self.pid_y.reset(); self.pid_z.reset()
        res.success = True
        res.message = (f'Hovering at '
                       f'({self.target.x:.2f},{self.target.y:.2f},{self.target.z:.2f})')
        self.get_logger().info(res.message)
        return res

    # ── control loop ──────────────────────────────────────────────────────────

    def _loop(self):
        with self.lock:
            if not self.enabled:
                return
            ex = self.target.x - self.pos.x
            ey = self.target.y - self.pos.y
            ez = self.target.z - self.pos.z

        cmd = Twist()
        cmd.linear.x = float(self.pid_x.step(ex))
        cmd.linear.y = float(self.pid_y.step(ey))
        cmd.linear.z = float(self.pid_z.step(ez))
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PIDPositionController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
