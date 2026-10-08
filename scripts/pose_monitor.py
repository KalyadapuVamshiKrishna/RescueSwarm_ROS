#!/usr/bin/env python3
"""Logs /mavros/local_position/pose rate, gaps and stalls, plus MAVROS link stats."""
import time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from diagnostic_msgs.msg import DiagnosticArray

class Mon(Node):
    def __init__(s):
        super().__init__('pose_monitor')
        s.t, s.last, s.maxgap, s.gaps, s.diag = [], None, 0.0, 0, ''
        s.create_subscription(PoseStamped, '/mavros/local_position/pose', s.on_pose, qos_profile_sensor_data)
        s.create_subscription(DiagnosticArray, '/diagnostics', s.on_diag, 10)
        s.create_timer(10.0, s.report)
    def on_pose(s, m):
        now = time.time()
        if s.last is not None:
            g = now - s.last; s.maxgap = max(s.maxgap, g)
            if g > 0.5: s.gaps += 1; s.get_logger().warn(f'POSE GAP {g:.2f} s')
        s.last = now; s.t.append(now)
    def on_diag(s, m):
        for st in m.status:
            kv = {v.key: v.value for v in st.values}
            d = {k: v for k, v in kv.items() if any(w in k.lower() for w in ('received', 'dropped', 'overrun', 'parse'))}
            if d: s.diag = ' '.join(f'{k}={v}' for k, v in d.items())
    def report(s):
        now = time.time(); s.t = [x for x in s.t if now - x <= 10.0]
        if s.last is not None and now - s.last > 1.0:
            s.get_logger().warn(f'POSE STALLED for {now - s.last:.1f} s')
        s.get_logger().info(f'pose {len(s.t)/10:.1f} Hz | max gap {s.maxgap:.2f} s | '
                            f'gaps>0.5s so far {s.gaps} | {s.diag}')
        s.maxgap = 0.0

rclpy.init(); n = Mon()
from rclpy.executors import ExternalShutdownException
try: rclpy.spin(n)
except (KeyboardInterrupt, ExternalShutdownException): pass
