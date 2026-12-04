#!/usr/bin/env python3
import json, math, threading
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist, Pose, Point
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
from std_msgs.msg import String

class WPState:
    IDLE='IDLE'; TAKEOFF='TAKEOFF'; NAVIGATE='NAVIGATE'
    HOVER='HOVER'; LAND='LAND'; COMPLETE='COMPLETE'

class WaypointNav(Node):
    def __init__(self):
        super().__init__('waypoint_nav')
        self.declare_parameter('waypoints','[[8,0,3],[8,8,4],[0,8,3],[0,0,3]]')
        self.declare_parameter('wp_radius', 0.4)
        self.declare_parameter('cruise_speed', 1.2)
        self.declare_parameter('takeoff_alt', 2.0)
        self.declare_parameter('loop_waypoints', False)
        self.declare_parameter('drone_ns', '/simple_drone')
        ns = self.get_parameter('drone_ns').value
        self.wp_radius  = self.get_parameter('wp_radius').value
        self.cruise_spd = self.get_parameter('cruise_speed').value
        self.tkoff_alt  = self.get_parameter('takeoff_alt').value
        self.loop_wps   = self.get_parameter('loop_waypoints').value
        raw = self.get_parameter('waypoints').value
        try:
            self.waypoints = [Point(x=float(w[0]),y=float(w[1]),z=float(w[2])) for w in json.loads(raw)]
        except Exception as e:
            self.get_logger().error(f'Bad waypoints: {e}')
            self.waypoints = []
        self.lock=threading.Lock(); self.state=WPState.IDLE
        self.wp_idx=0; self.pos=Point(); self._dt=0.05
        qos=QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,history=HistoryPolicy.KEEP_LAST,depth=10)
        self.cmd_pub=self.create_publisher(Twist,f'{ns}/cmd_vel',10)
        self.status_pub=self.create_publisher(String,'/drone/wp/status',10)
        self.create_subscription(Pose,f'{ns}/gt_pose',self._pose_cb,qos)
        self.create_subscription(Odometry,f'{ns}/odometry',self._odom_cb,qos)
        self.create_service(Trigger,'/drone/waypoint/start',self._svc_start)
        self.create_service(Trigger,'/drone/waypoint/pause',self._svc_pause)
        self.create_service(Trigger,'/drone/waypoint/cancel',self._svc_cancel)
        self.create_service(Trigger,'/drone/waypoint/status',self._svc_status)
        self.create_timer(self._dt,self._loop)
        self.create_timer(1.0,self._pub_status)
        self.get_logger().info(f'WaypointNav ready ({len(self.waypoints)} waypoints). Call /drone/waypoint/start')

    def _pose_cb(self,msg):
        with self.lock: self.pos.x=msg.position.x; self.pos.y=msg.position.y; self.pos.z=msg.position.z
    def _odom_cb(self,msg):
        with self.lock: p=msg.pose.pose.position; self.pos.x=p.x; self.pos.y=p.y; self.pos.z=p.z

    def _svc_start(self,_,res):
        with self.lock:
            if not self.waypoints: res.success=False; res.message='No waypoints'; return res
            if self.state not in (WPState.IDLE,WPState.COMPLETE): res.success=False; res.message=f'Cannot start from {self.state}'; return res
            self.wp_idx=0; self.state=WPState.TAKEOFF
        res.success=True; res.message=f'Mission started — {len(self.waypoints)} waypoints'
        self.get_logger().info(res.message); return res

    def _svc_pause(self,_,res):
        with self.lock:
            if self.state==WPState.NAVIGATE: self.state=WPState.HOVER; res.message='Paused'
            elif self.state==WPState.HOVER: self.state=WPState.NAVIGATE; res.message='Resumed'
            else: res.success=False; res.message=f'Not valid in {self.state}'; return res
        res.success=True; self.get_logger().info(res.message); return res

    def _svc_cancel(self,_,res):
        with self.lock: self.state=WPState.HOVER
        res.success=True; res.message='Cancelled — hovering'; self.get_logger().warn(res.message); return res

    def _svc_status(self,_,res):
        with self.lock: s=self.state; i=self.wp_idx; n=len(self.waypoints); px,py,pz=self.pos.x,self.pos.y,self.pos.z
        res.success=True; res.message=f'State={s} WP={i}/{n} pos=({px:.2f},{py:.2f},{pz:.2f})'; return res

    def _loop(self):
        with self.lock: state=self.state; pos=Point(x=self.pos.x,y=self.pos.y,z=self.pos.z); wp_idx=self.wp_idx; wps=self.waypoints
        cmd=Twist()
        if state==WPState.TAKEOFF:
            err=self.tkoff_alt-pos.z
            if err>0.12: cmd.linear.z=float(min(0.5,err*1.0))
            else:
                with self.lock: self.state=WPState.NAVIGATE
                self.get_logger().info('Takeoff done → NAVIGATE')
        elif state==WPState.NAVIGATE:
            if wp_idx>=len(wps):
                if self.loop_wps:
                    with self.lock: self.wp_idx=0
                else:
                    with self.lock: self.state=WPState.LAND
                    self.get_logger().info('All WPs done → LAND')
            else:
                target=wps[wp_idx]; dx=target.x-pos.x; dy=target.y-pos.y; dz=target.z-pos.z
                dist_xy=math.sqrt(dx*dx+dy*dy); dist_3d=math.sqrt(dx*dx+dy*dy+dz*dz)
                if dist_3d<self.wp_radius:
                    with self.lock: self.wp_idx+=1
                    self.get_logger().info(f'Reached WP[{wp_idx}] → WP[{wp_idx+1}]')
                else:
                    spd=min(self.cruise_spd,dist_xy*0.8)
                    if dist_xy>0.05: cmd.linear.x=float(dx/dist_xy*spd); cmd.linear.y=float(dy/dist_xy*spd)
                    cmd.linear.z=float(max(-0.6,min(0.6,dz*1.0)))
        elif state==WPState.LAND:
            if pos.z>0.10: cmd.linear.z=-0.25
            else:
                with self.lock: self.state=WPState.COMPLETE
                self.get_logger().info('Landed → COMPLETE')
        self.cmd_pub.publish(cmd)

    def _pub_status(self):
        with self.lock: s=self.state; i=self.wp_idx; n=len(self.waypoints)
        msg=String(); msg.data=f'[WaypointNav] {s} WP={i}/{n}'; self.status_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node=WaypointNav()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()

if __name__=='__main__': main()
