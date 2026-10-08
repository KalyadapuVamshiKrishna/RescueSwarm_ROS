#!/usr/bin/env python3
"""Delivery-only run: skip the survey, go straight to the confirmed targets
already sitting in detections.csv, and do the refine+drop+log for each."""
import csv, math, os, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode

SEARCH_ALT, REFINE_ALT, DROP_ALT = 20.0, 8.0, 5.0
ARRIVE_M, HOLD_S = 2.0, 5.0
DET_CSV = os.path.expanduser('~/rescueswarm_sim/detections.csv')
DROPS_CSV = os.path.expanduser('~/rescueswarm_sim/deliveries.csv')

class Deliver(Node):
    def __init__(s):
        super().__init__('deliver_only')
        s.pose = s.state = None; s.drops = []
        s.create_subscription(PoseStamped, '/mavros/local_position/pose',
                              lambda m: setattr(s, 'pose', m), qos_profile_sensor_data)
        s.create_subscription(State, '/mavros/state',
                              lambda m: setattr(s, 'state', m), qos_profile_sensor_data)
        s.sp = s.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        s.arm = s.create_client(CommandBool, '/mavros/cmd/arming')
        s.mode = s.create_client(SetMode, '/mavros/set_mode')

    def spin(s, sec):
        t0 = time.time()
        while time.time() - t0 < sec: rclpy.spin_once(s, timeout_sec=0.05)

    def call(s, cli, req):
        cli.wait_for_service(); f = cli.call_async(req)
        while not f.done(): rclpy.spin_once(s, timeout_sec=0.05)
        return f.result()

    def here(s): p = s.pose.pose.position; return p.x, p.y, p.z

    def goto(s, x, y, z, timeout=120.0):
        sp = PoseStamped(); sp.header.frame_id = 'map'
        sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = float(x), float(y), float(z)
        sp.pose.orientation.w = 1.0
        t0 = time.time()
        while time.time() - t0 < timeout:
            sp.header.stamp = s.get_clock().now().to_msg(); s.sp.publish(sp)
            rclpy.spin_once(s, timeout_sec=0.1)
            if s.pose and math.dist(s.here(), (x, y, z)) < ARRIVE_M: return True
        s.get_logger().warn(f'goto ({x:.0f},{y:.0f},{z:.0f}) timed out'); return False

    def hold(s, x, y, z, sec):
        t0, samples = time.time(), []
        while time.time() - t0 < sec:
            s.goto(x, y, z, timeout=0.2)
            if s.pose: samples.append(s.here())
        return samples

    def log_drop(s, tid, tx, ty, samples):
        if not samples: samples = [s.here()]
        rx, ry, rz = samples[-1]
        mx = sum(p[0] for p in samples) / len(samples); my = sum(p[1] for p in samples) / len(samples)
        spread = max(math.hypot(p[0]-mx, p[1]-my) for p in samples)
        off = math.hypot(rx - tx, ry - ty)
        s.drops.append((tid, tx, ty, rx, ry, rz, mx, my, spread, len(samples)))
        with open(DROPS_CSV, 'w') as f:
            f.write('id,est_x,est_y,rel_x,rel_y,rel_z,mean_x,mean_y,spread_m,samples\n')
            for d in s.drops:
                f.write(','.join(f'{v:.3f}' if isinstance(v, float) else str(v) for v in d) + '\n')
        s.get_logger().info(f'target #{tid}: released at ({rx:.2f},{ry:.2f}) | '
                            f'{off:.2f} m from estimate | spread {spread:.2f} m')

    def run(s):
        targets = [(r['id'], float(r['x']), float(r['y']))
                  for r in csv.DictReader(open(DET_CSV)) if r['confirmed'] == '1']
        s.get_logger().info(f'delivering to {len(targets)} confirmed targets: {targets}')
        while rclpy.ok() and not (s.state and s.state.connected and s.pose): s.spin(0.2)
        s.call(s.mode, SetMode.Request(custom_mode='GUIDED')); s.spin(1.0)
        if not (s.state.armed or s.call(s.arm, CommandBool.Request(value=True)).success):
            s.get_logger().error('arming refused'); return
        s.goto(s.here()[0], s.here()[1], SEARCH_ALT)     # climb from wherever it is
        for tid, tx, ty in targets:
            s.goto(tx, ty, SEARCH_ALT); s.goto(tx, ty, REFINE_ALT); s.spin(2.0)
            s.goto(tx, ty, DROP_ALT)
            samples = s.hold(tx, ty, DROP_ALT, HOLD_S)
            s.log_drop(tid, tx, ty, samples)
            s.goto(tx, ty, SEARCH_ALT)
        s.call(s.mode, SetMode.Request(custom_mode='RTL'))
        s.get_logger().info('deliveries done - RTL')

def main():
    rclpy.init(); d = Deliver()
    try: d.run()
    except KeyboardInterrupt: pass
    d.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
