#!/usr/bin/env python3
"""
Autonomous Home Node — Return-To-Home (RTH) for sjtu_drone.

Features
--------
* Records home position at startup (or can be set via service).
* /drone/home/set_here   — set current position as home
* /drone/home/rth        — initiate return-to-home and land
* /drone/home/cancel     — abort RTH, hover in place
* /drone/home/get_home   — report saved home position

Flow: RTH → climb to safe altitude → fly to home XY → descend → land

Topics
------
  sub: /simple_drone/gt_pose   (geometry_msgs/Pose)   — live position
  sub: /simple_drone/odometry  (nav_msgs/Odometry)    — fallback
  pub: /simple_drone/cmd_vel   (geometry_msgs/Twist)
  pub: /drone/home/status      (std_msgs/String)
"""

import math
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Twist, Pose, Point
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
from std_msgs.msg import String


# ─── State machine ────────────────────────────────────────────────────────────

class HomeState:
    IDLE    = 'IDLE'      # normal flight / another node is in control
    CLIMB   = 'CLIMB'     # climb to safe RTH altitude
    FLY     = 'FLY'       # flying back to home XY
    DESCEND = 'DESCEND'   # directly above home, descending
    LAND    = 'LAND'      # final touchdown
    HOVER   = 'HOVER'     # aborted RTH, hovering
    DONE    = 'DONE'      # landed at home


class AutoHome(Node):

    def __init__(self):
        super().__init__('auto_home')

        # ── parameters ──────────────────────────────────────────────────────
        self.declare_parameter('rth_altitude',  3.0)   # safe climb altitude (m)
        self.declare_parameter('cruise_speed',  1.0)   # horizontal speed (m/s)
        self.declare_parameter('land_speed',    0.25)  # descent speed (m/s)
        self.declare_parameter('xy_tolerance',  0.35)  # XY acceptance radius (m)
        self.declare_parameter('land_threshold',0.10)  # ground detection (m)
        self.declare_parameter('drone_ns',      '/simple_drone')

        ns                = self.get_parameter('drone_ns').value
        self.rth_alt      = float(self.get_parameter('rth_altitude').value)
        self.cruise_spd   = float(self.get_parameter('cruise_speed').value)
        self.land_spd     = float(self.get_parameter('land_speed').value)
        self.xy_tol       = float(self.get_parameter('xy_tolerance').value)
        self.land_thresh  = float(self.get_parameter('land_threshold').value)

        # ── state ────────────────────────────────────────────────────────────
        self.lock      = threading.Lock()
        self.state     = HomeState.IDLE
        self.pos       = Point()
        self.home      = Point()           # set at first pose message
        self._home_set = False             # becomes True once we have a fix

        # ── QoS ──────────────────────────────────────────────────────────────
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        # ── publishers ───────────────────────────────────────────────────────
        self.cmd_pub    = self.create_publisher(Twist,  f'{ns}/cmd_vel',   10)
        self.status_pub = self.create_publisher(String, '/drone/home/status', 10)

        # ── subscribers ──────────────────────────────────────────────────────
        self.create_subscription(Pose,     f'{ns}/gt_pose',  self._pose_cb, qos)
        self.create_subscription(Odometry, f'{ns}/odometry', self._odom_cb, qos)

        # ── services ─────────────────────────────────────────────────────────
        self.create_service(Trigger, '/drone/home/set_here', self._svc_set_here)
        self.create_service(Trigger, '/drone/home/rth',      self._svc_rth)
        self.create_service(Trigger, '/drone/home/cancel',   self._svc_cancel)
        self.create_service(Trigger, '/drone/home/get_home', self._svc_get_home)

        # ── timers ───────────────────────────────────────────────────────────
        self.create_timer(0.05, self._loop)
        self.create_timer(1.0,  self._pub_status)

        self.get_logger().info(
            f'AutoHome ready.  Call /drone/home/set_here to record home, '
            f'then /drone/home/rth to return.')

    # ── pose callbacks ────────────────────────────────────────────────────────

    def _pose_cb(self, msg: Pose):
        with self.lock:
            self.pos.x = msg.position.x
            self.pos.y = msg.position.y
            self.pos.z = msg.position.z
            if not self._home_set:
                self._record_home()

    def _odom_cb(self, msg: Odometry):
        with self.lock:
            p = msg.pose.pose.position
            self.pos.x, self.pos.y, self.pos.z = p.x, p.y, p.z
            if not self._home_set:
                self._record_home()

    def _record_home(self):
        """Called ONCE with lock already held."""
        self.home.x = self.pos.x
        self.home.y = self.pos.y
        self.home.z = self.pos.z
        self._home_set = True
        self.get_logger().info(
            f'Home position recorded: ({self.home.x:.2f}, '
            f'{self.home.y:.2f}, {self.home.z:.2f})')

    # ── service callbacks ─────────────────────────────────────────────────────

    def _svc_set_here(self, _, res):
        with self.lock:
            self.home.x = self.pos.x
            self.home.y = self.pos.y
            self.home.z = self.pos.z
            self._home_set = True
        res.success = True
        res.message = (f'Home set to '
                       f'({self.home.x:.2f},{self.home.y:.2f},{self.home.z:.2f})')
        self.get_logger().info(res.message)
        return res

    def _svc_rth(self, _, res):
        with self.lock:
            if not self._home_set:
                res.success = False
                res.message = 'Home position not set yet — fly first!'
                return res
            if self.state not in (HomeState.IDLE, HomeState.HOVER):
                res.success = False
                res.message = f'RTH already active (state={self.state})'
                return res
            self.state = HomeState.CLIMB
        res.success = True
        res.message = (f'RTH initiated. Climbing to {self.rth_alt}m, '
                       f'then flying to home ({self.home.x:.1f},{self.home.y:.1f})')
        self.get_logger().info(res.message)
        return res

    def _svc_cancel(self, _, res):
        with self.lock:
            if self.state == HomeState.IDLE:
                res.success = False
                res.message = 'RTH not active'
                return res
            self.state = HomeState.HOVER
        # publish one zero-vel to stop
        self.cmd_pub.publish(Twist())
        res.success = True
        res.message = 'RTH cancelled — hovering in place'
        self.get_logger().warn(res.message)
        return res

    def _svc_get_home(self, _, res):
        with self.lock:
            set_ = self._home_set
            hx, hy, hz = self.home.x, self.home.y, self.home.z
        if not set_:
            res.success = False
            res.message = 'Home not set yet'
        else:
            res.success = True
            res.message = f'Home: ({hx:.2f}, {hy:.2f}, {hz:.2f})'
        return res

    # ── control loop ──────────────────────────────────────────────────────────

    def _loop(self):
        with self.lock:
            state = self.state
            pos   = Point(x=self.pos.x, y=self.pos.y, z=self.pos.z)
            home  = Point(x=self.home.x, y=self.home.y, z=self.home.z)

        if state == HomeState.IDLE:
            return   # another node handles cmd_vel

        cmd = Twist()

        if state == HomeState.CLIMB:
            cmd, done = self._climb(pos)
            if done:
                with self.lock:
                    self.state = HomeState.FLY
                self.get_logger().info(f'Reached safe altitude {pos.z:.2f}m → FLY')

        elif state == HomeState.FLY:
            cmd, done = self._fly_home(pos, home)
            if done:
                with self.lock:
                    self.state = HomeState.DESCEND
                self.get_logger().info('Over home → DESCEND')

        elif state == HomeState.DESCEND:
            cmd, done = self._descend_to_alt(pos, home.z + 0.3)
            if done:
                with self.lock:
                    self.state = HomeState.LAND
                self.get_logger().info('Low enough → LAND')

        elif state == HomeState.LAND:
            cmd, done = self._land(pos)
            if done:
                with self.lock:
                    self.state = HomeState.DONE
                self.get_logger().info('Landed at home → DONE')

        elif state == HomeState.HOVER:
            cmd = Twist()    # zero = hover

        elif state == HomeState.DONE:
            cmd = Twist()    # stay still

        self.cmd_pub.publish(cmd)

    # ── motion primitives ─────────────────────────────────────────────────────

    def _climb(self, pos):
        cmd = Twist()
        err = self.rth_alt - pos.z
        if err > 0.12:
            cmd.linear.z = float(min(0.6, err * 0.8))
            return cmd, False
        return cmd, True

    def _fly_home(self, pos, home):
        dx = home.x - pos.x
        dy = home.y - pos.y
        dist = math.sqrt(dx*dx + dy*dy)
        cmd  = Twist()
        if dist > self.xy_tol:
            spd = min(self.cruise_spd, dist * 0.6)
            s   = spd / (dist + 1e-9)
            cmd.linear.x = float(dx * s)
            cmd.linear.y = float(dy * s)
            # hold RTH altitude
            dz = self.rth_alt - pos.z
            cmd.linear.z = float(max(-0.4, min(0.4, dz * 0.8)))
            return cmd, False
        return cmd, True

    def _descend_to_alt(self, pos, target_z):
        cmd = Twist()
        if pos.z > target_z + 0.05:
            cmd.linear.z = -self.land_spd
            return cmd, False
        return cmd, True

    def _land(self, pos):
        cmd = Twist()
        if pos.z > self.land_thresh:
            cmd.linear.z = -self.land_spd
            return cmd, False
        return cmd, True

    # ── status publisher ──────────────────────────────────────────────────────

    def _pub_status(self):
        with self.lock:
            s  = self.state
            px, py, pz = self.pos.x, self.pos.y, self.pos.z
            hx, hy, hz = self.home.x, self.home.y, self.home.z
        msg = String()
        msg.data = (f'[AutoHome] {s} | '
                    f'pos=({px:.1f},{py:.1f},{pz:.1f}) | '
                    f'home=({hx:.1f},{hy:.1f},{hz:.1f})')
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = AutoHome()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
