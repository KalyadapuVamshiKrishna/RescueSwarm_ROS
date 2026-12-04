#!/usr/bin/env python3
"""
Waypoint Navigation Node for sjtu_drone simulation.

Topics subscribed:
  /simple_drone/gt_pose  (geometry_msgs/Pose)  — ground truth pose from plugin
  /simple_drone/odometry (nav_msgs/Odometry)   — fallback odometry

Topics published:
  /simple_drone/cmd_vel  (geometry_msgs/Twist) — velocity commands

Services provided:
  /drone/waypoint/start  (std_srvs/Trigger)    — start mission
  /drone/waypoint/pause  (std_srvs/Trigger)    — pause / resume
  /drone/waypoint/cancel (std_srvs/Trigger)    — abort mission, hover in place
  /drone/waypoint/status (std_srvs/Trigger)    — report current state

Parameters (ROS):
  waypoints (string, JSON) — list of [x, y, z] points
  wp_radius (float)        — acceptance radius for each waypoint (default 0.4 m)
  cruise_speed (float)     — max XY speed (default 1.2 m/s)
  takeoff_alt (float)      — takeoff altitude (default 1.5 m)
  loop_waypoints (bool)    — if true, repeat mission after last WP (default false)
"""

import json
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

class WPState:
    IDLE       = 'IDLE'
    TAKEOFF    = 'TAKEOFF'
    NAVIGATE   = 'NAVIGATE'
    HOVER      = 'HOVER'       # pause
    LAND       = 'LAND'
    COMPLETE   = 'COMPLETE'


class WaypointNav(Node):

    def __init__(self):
        super().__init__('waypoint_nav')

        # ── parameters ──────────────────────────────────────────────────────
        self.declare_parameter('waypoints',    '[[5,0,2],[5,5,2],[0,5,2],[0,0,2]]')
        self.declare_parameter('wp_radius',    0.4)
        self.declare_parameter('cruise_speed', 1.2)
        self.declare_parameter('takeoff_alt',  1.5)
        self.declare_parameter('loop_waypoints', False)
        self.declare_parameter('drone_ns',     '/simple_drone')

        ns              = self.get_parameter('drone_ns').value
        self.wp_radius  = self.get_parameter('wp_radius').value
        self.cruise_spd = self.get_parameter('cruise_speed').value
        self.tkoff_alt  = self.get_parameter('takeoff_alt').value
        self.loop_wps   = self.get_parameter('loop_waypoints').value

        raw = self.get_parameter('waypoints').value
        try:
            self.waypoints = [Point(x=float(w[0]), y=float(w[1]), z=float(w[2]))
                              for w in json.loads(raw)]
        except Exception as e:
            self.get_logger().error(f'Bad waypoints param: {e}')
            self.waypoints = []

        # ── state ────────────────────────────────────────────────────────────
        self.lock       = threading.Lock()
        self.state      = WPState.IDLE
        self.wp_idx     = 0
        self.pos        = Point()
        self.paused     = False

        # ── PID accumulators (XY) ────────────────────────────────────────────
        self._ex = self._ey = self._ez = 0.0
        self._ix = self._iy = self._iz = 0.0
        self._px = self._py = self._pz = 0.0
        self._dt = 0.05   # 20 Hz

        # ── QoS ──────────────────────────────────────────────────────────────
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        # ── publishers ───────────────────────────────────────────────────────
        self.cmd_pub    = self.create_publisher(Twist,  f'{ns}/cmd_vel',  10)
        self.status_pub = self.create_publisher(String, '/drone/wp/status', 10)

        # ── subscribers ──────────────────────────────────────────────────────
        self.create_subscription(Pose,     f'{ns}/gt_pose',   self._pose_cb,  qos)
        self.create_subscription(Odometry, f'{ns}/odometry',  self._odom_cb,  qos)

        # ── services ─────────────────────────────────────────────────────────
        self.create_service(Trigger, '/drone/waypoint/start',  self._svc_start)
        self.create_service(Trigger, '/drone/waypoint/pause',  self._svc_pause)
        self.create_service(Trigger, '/drone/waypoint/cancel', self._svc_cancel)
        self.create_service(Trigger, '/drone/waypoint/status', self._svc_status)

        # ── timer ────────────────────────────────────────────────────────────
        self.create_timer(self._dt, self._loop)
        self.create_timer(1.0,      self._pub_status)

        self.get_logger().info(
            f'WaypointNav ready  ({len(self.waypoints)} waypoints). '
            f'Call /drone/waypoint/start to begin.')

    # ── pose callbacks ────────────────────────────────────────────────────────

    def _pose_cb(self, msg: Pose):
        with self.lock:
            self.pos.x = msg.position.x
            self.pos.y = msg.position.y
            self.pos.z = msg.position.z

    def _odom_cb(self, msg: Odometry):
        with self.lock:
            p = msg.pose.pose.position
            self.pos.x, self.pos.y, self.pos.z = p.x, p.y, p.z

    # ── service callbacks ─────────────────────────────────────────────────────

    def _svc_start(self, _, res):
        with self.lock:
            if not self.waypoints:
                res.success = False
                res.message = 'No waypoints defined.'
                return res
            if self.state not in (WPState.IDLE, WPState.COMPLETE):
                res.success = False
                res.message = f'Cannot start from state {self.state}'
                return res
            self.wp_idx  = 0
            self.paused  = False
            self._reset_pid()
            self.state   = WPState.TAKEOFF
        res.success = True
        res.message = f'Mission started — {len(self.waypoints)} waypoints'
        self.get_logger().info(res.message)
        return res

    def _svc_pause(self, _, res):
        with self.lock:
            if self.state == WPState.NAVIGATE:
                self.state  = WPState.HOVER
                self.paused = True
                res.message = 'Mission paused — hovering'
            elif self.state == WPState.HOVER:
                self.state  = WPState.NAVIGATE
                self.paused = False
                self._reset_pid()
                res.message = 'Mission resumed'
            else:
                res.success = False
                res.message = f'Pause/resume not valid in state {self.state}'
                return res
        res.success = True
        self.get_logger().info(res.message)
        return res

    def _svc_cancel(self, _, res):
        with self.lock:
            self.state = WPState.HOVER
        res.success = True
        res.message = 'Mission cancelled — hovering in place'
        self.get_logger().warn(res.message)
        return res

    def _svc_status(self, _, res):
        with self.lock:
            s  = self.state
            i  = self.wp_idx
            n  = len(self.waypoints)
            px, py, pz = self.pos.x, self.pos.y, self.pos.z
        res.success = True
        res.message = (f'State={s} | WP {i}/{n} | '
                       f'pos=({px:.2f},{py:.2f},{pz:.2f})')
        return res

    # ── control loop ──────────────────────────────────────────────────────────

    def _loop(self):
        with self.lock:
            state   = self.state
            pos     = Point(x=self.pos.x, y=self.pos.y, z=self.pos.z)
            wp_idx  = self.wp_idx
            wps     = self.waypoints

        cmd = Twist()

        if state == WPState.TAKEOFF:
            cmd, done = self._do_takeoff(pos)
            if done:
                with self.lock:
                    self.state = WPState.NAVIGATE
                    self._reset_pid()
                self.get_logger().info(f'Takeoff complete → WP[0]')

        elif state == WPState.NAVIGATE:
            if wp_idx >= len(wps):
                if self.loop_wps:
                    with self.lock:
                        self.wp_idx = 0
                        self._reset_pid()
                    self.get_logger().info('Loop: restarting waypoints')
                else:
                    with self.lock:
                        self.state = WPState.LAND
                    self.get_logger().info('All waypoints done → LAND')
            else:
                target = wps[wp_idx]
                cmd, reached = self._go_to(pos, target)
                if reached:
                    with self.lock:
                        self.wp_idx += 1
                        self._reset_pid()
                    self.get_logger().info(
                        f'Reached WP[{wp_idx}]  ({target.x:.1f},{target.y:.1f},{target.z:.1f})'
                        f'  → WP[{wp_idx+1}]' if wp_idx+1 < len(wps) else '  → landing')

        elif state == WPState.HOVER:
            cmd = self._hover()

        elif state == WPState.LAND:
            cmd, done = self._do_land(pos)
            if done:
                with self.lock:
                    self.state = WPState.COMPLETE
                self.get_logger().info('Landed → COMPLETE')

        self.cmd_pub.publish(cmd)

    # ── motion primitives ─────────────────────────────────────────────────────

    def _do_takeoff(self, pos):
        cmd  = Twist()
        err  = self.tkoff_alt - pos.z
        cmd.linear.z = float(max(0.1, min(0.5, err * 1.0)))
        done = err < 0.12
        return cmd, done

    def _do_land(self, pos):
        cmd = Twist()
        if pos.z > 0.10:
            cmd.linear.z = -0.25
            return cmd, False
        return cmd, True

    def _hover(self):
        return Twist()   # zero velocity = hovering (drone plugin maintains altitude)

    def _go_to(self, pos, target):
        """Simple proportional + integral controller to fly to target."""
        dx = target.x - pos.x
        dy = target.y - pos.y
        dz = target.z - pos.z

        dist_xy = math.sqrt(dx*dx + dy*dy)
        dist_3d = math.sqrt(dx*dx + dy*dy + dz*dz)
        reached = dist_3d < self.wp_radius

        cmd = Twist()
        if not reached:
            # ── XY proportional ──────────────────────────────────────────
            spd = min(self.cruise_spd, dist_xy * 0.8)
            if dist_xy > 0.05:
                cmd.linear.x = float(dx / dist_xy * spd)
                cmd.linear.y = float(dy / dist_xy * spd)
            # ── Z proportional ───────────────────────────────────────────
            cmd.linear.z = float(max(-0.6, min(0.6, dz * 1.0)))

        return cmd, reached

    def _reset_pid(self):
        self._ix = self._iy = self._iz = 0.0

    # ── status publisher ──────────────────────────────────────────────────────

    def _pub_status(self):
        with self.lock:
            s  = self.state
            i  = self.wp_idx
            n  = len(self.waypoints)
        msg = String()
        msg.data = f'[WaypointNav] {s}  WP={i}/{n}'
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointNav()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
