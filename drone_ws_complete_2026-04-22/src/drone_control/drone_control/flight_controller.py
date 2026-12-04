#!/usr/bin/env python3
"""
Flight Controller — IDLE→TAKEOFF→NAVIGATE→RETURN_HOME→LAND
Services: /drone/arm  /drone/land  /drone/rth
"""
import math, threading
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist, Point, Vector3
from nav_msgs.msg import Odometry
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from drone_msgs.msg import DroneState as DroneStateMsg

class State:
    IDLE='IDLE'; TAKEOFF='TAKEOFF'; NAVIGATE='NAVIGATE'
    RETURN_HOME='RETURN_HOME'; LAND='LAND'

class FlightController(Node):
    def __init__(self):
        super().__init__('flight_controller')
        # params
        self.takeoff_alt = 1.5
        self.takeoff_spd = 0.4
        self.land_spd    = 0.25
        self.land_thresh = 0.08
        self.max_spd     = 2.0

        self.state    = State.IDLE
        self.lock     = threading.Lock()
        self.pos      = Point()
        self.vel      = Vector3()
        self.home     = Point()
        self.armed    = False
        self.ext_twist= Twist()

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=10)

        self.cmd_pub   = self.create_publisher(Twist,         '/cmd_vel',     10)
        self.state_pub = self.create_publisher(DroneStateMsg, '/drone_state', 10)

        self.create_subscription(Odometry, '/odometry',    self._odom_cb, qos)
        self.create_subscription(Twist,   '/cmd_vel_input',self._cmd_cb,  10)

        self.create_service(Trigger, '/drone/arm',  self._arm_cb)
        self.create_service(Trigger, '/drone/land', self._land_cb)
        self.create_service(Trigger, '/drone/rth',  self._rth_cb)

        self.create_timer(0.02,  self._control_loop)
        self.create_timer(0.1,   self._pub_state)
        self.get_logger().info('FlightController ready → call /drone/arm')

    def _odom_cb(self, msg):
        with self.lock:
            p = msg.pose.pose.position
            self.pos.x, self.pos.y, self.pos.z = p.x, p.y, p.z
            v = msg.twist.twist.linear
            self.vel.x, self.vel.y, self.vel.z = v.x, v.y, v.z

    def _cmd_cb(self, msg):
        with self.lock:
            self.ext_twist = msg

    def _arm_cb(self, req, res):
        with self.lock:
            if self.state != State.IDLE:
                res.success=False; res.message=f'Not IDLE: {self.state}'; return res
            self.home.x=self.pos.x; self.home.y=self.pos.y; self.home.z=self.pos.z
            self.armed=True; self.state=State.TAKEOFF
        res.success=True; res.message=f'Arming → takeoff to {self.takeoff_alt}m'
        self.get_logger().info(res.message); return res

    def _land_cb(self, req, res):
        with self.lock:
            if self.state == State.IDLE:
                res.success=False; res.message='Already on ground'; return res
            self.state=State.LAND
        res.success=True; res.message='Landing'; self.get_logger().info(res.message); return res

    def _rth_cb(self, req, res):
        with self.lock:
            if self.state != State.NAVIGATE:
                res.success=False; res.message=f'Not NAVIGATE: {self.state}'; return res
            self.state=State.RETURN_HOME
        res.success=True; res.message='RTH initiated'; self.get_logger().info(res.message); return res

    def _control_loop(self):
        with self.lock:
            state=self.state
            pos=Point(x=self.pos.x,y=self.pos.y,z=self.pos.z)
            ext=self.ext_twist
            home=Point(x=self.home.x,y=self.home.y,z=self.home.z)

        t = Twist()
        if   state == State.TAKEOFF:      t = self._takeoff(pos)
        elif state == State.NAVIGATE:     t = self._clamp(ext)
        elif state == State.RETURN_HOME:  t = self._rth(pos, home)
        elif state == State.LAND:         t = self._land(pos)
        self.cmd_pub.publish(t)

    def _takeoff(self, pos):
        t = Twist()
        err = self.takeoff_alt - pos.z
        if err > self.land_thresh:
            t.linear.z = max(0.1, min(self.takeoff_spd, err * 0.8))
        else:
            with self.lock: self.state = State.NAVIGATE
            self.get_logger().info(f'Takeoff done z={pos.z:.2f} → NAVIGATE')
        return t

    def _rth(self, pos, home):
        t = Twist()
        dx=home.x-pos.x; dy=home.y-pos.y
        dist=math.sqrt(dx*dx+dy*dy)
        if dist > 0.3:
            spd=min(self.max_spd*0.5, dist*0.4)
            s=spd/(dist+1e-6)
            t.linear.x=dx*s; t.linear.y=dy*s
            dz=self.takeoff_alt-pos.z
            t.linear.z=max(-1.0,min(1.0,dz*0.5))
        else:
            with self.lock: self.state = State.LAND
            self.get_logger().info('Home reached → LAND')
        return t

    def _land(self, pos):
        t = Twist()
        if pos.z > self.land_thresh:
            t.linear.z = -self.land_spd
        else:
            with self.lock: self.armed=False; self.state=State.IDLE
            self.get_logger().info('Landed → IDLE')
        return t

    def _clamp(self, t):
        out=Twist()
        c=lambda v,m: max(-m,min(m,v))
        out.linear.x=c(t.linear.x,self.max_spd)
        out.linear.y=c(t.linear.y,self.max_spd)
        out.linear.z=c(t.linear.z,1.5)
        out.angular.z=c(t.angular.z,1.0)
        return out

    def _pub_state(self):
        with self.lock:
            s=self.state; p=self.pos; v=self.vel; a=self.armed
        msg=DroneStateMsg()
        msg.header=Header()
        msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id='odom'
        msg.state=s
        msg.position=Point(x=p.x,y=p.y,z=p.z)
        msg.velocity=Vector3(x=v.x,y=v.y,z=v.z)
        msg.battery=100.0; msg.armed=a
        self.state_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node=FlightController()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()

if __name__=='__main__': main()
