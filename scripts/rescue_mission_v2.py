#!/usr/bin/env python3
"""RescueSwarm single-drone autonomous mission. Uses NO survivor coordinates.
1. Take off, fly a lawnmower survey over the search box around home.
2. Read confirmed targets from ai_node (/ai/targets).
3. Each target, nearest first: fly over, drop to REFINE_ALT so ai_node re-observes
   it from low altitude, re-centre on the refined position, descend to DROP_ALT,
   hold (simulated drop), climb.
4. RTL."""
import argparse, json, math, os, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL

SEARCH_ALT, REFINE_ALT, DROP_ALT = 20.0, 8.0, 5.0
ap = argparse.ArgumentParser(description='RescueSwarm mission')
ap.add_argument('half', nargs='?', type=float, default=170.0, help='search box half-size, m (world frame)')
ap.add_argument('--ns', default='', help='ROS namespace of this drone, e.g. /uav1')
ap.add_argument('--origin', nargs=2, type=float, default=[0.0, 0.0], help='home of this drone in world coords, m')
ap.add_argument('--ylim', nargs=2, type=float, default=None, help='survey lane y range, world coords, m')
ap.add_argument('--alt', type=float, default=SEARCH_ALT, help='search altitude, m')
A, _ = ap.parse_known_args()
HALF_X = HALF_Y = A.half
NS, (OX, OY), SEARCH_ALT = A.ns, A.origin, A.alt
LANE_M = 30.0             # image is 37 m wide at 20 m -> ~20% sidelap
ARRIVE_M, HOLD_S = 2.0, 5.0
DROPS_CSV = os.path.expanduser('~/rescueswarm_sim/deliveries' + ('_' + NS.strip('/') if NS else '') + '.csv')

class Mission(Node):
    def __init__(s):
        super().__init__('rescue_mission' + ('_' + NS.strip('/') if NS else ''))
        s.pose = s.state = None; s.targets = []; s.drops = []
        s.create_subscription(PoseStamped, NS + '/mavros/local_position/pose',
                              lambda m: setattr(s, 'pose', m), qos_profile_sensor_data)
        s.create_subscription(State, NS + '/mavros/state',
                              lambda m: setattr(s, 'state', m), qos_profile_sensor_data)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        s.create_subscription(String, NS + '/ai/targets',
                              lambda m: setattr(s, 'targets', json.loads(m.data)), latched)
        s.sp   = s.create_publisher(PoseStamped, NS + '/mavros/setpoint_position/local', 10)
        s.arm  = s.create_client(CommandBool, NS + '/mavros/cmd/arming')
        s.mode = s.create_client(SetMode, NS + '/mavros/set_mode')
        s.tko  = s.create_client(CommandTOL, NS + '/mavros/cmd/takeoff')

    def spin(s, sec):
        t0 = time.time()
        while time.time() - t0 < sec: rclpy.spin_once(s, timeout_sec=0.05)

    def call(s, cli, req, tries=5, per_try=8.0):
        cli.wait_for_service()
        for _ in range(tries):              # a lost reply must not freeze the drone
            f = cli.call_async(req); t0 = time.time()
            while not f.done() and time.time() - t0 < per_try: rclpy.spin_once(s, timeout_sec=0.05)
            if f.done(): return f.result()
            s.get_logger().warn('service call got no reply, retrying')
        raise RuntimeError('service call failed after retries')

    def here(s):
        p = s.pose.pose.position; return p.x, p.y, p.z

    def goto(s, x, y, z, timeout=180.0):
        sp = PoseStamped(); sp.header.frame_id = 'map'
        sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = float(x), float(y), float(z)
        sp.pose.orientation.w = 1.0            # yaw = facing east, fixed for the whole mission
        t0 = time.time()
        while time.time() - t0 < timeout:
            sp.header.stamp = s.get_clock().now().to_msg(); s.sp.publish(sp)
            rclpy.spin_once(s, timeout_sec=0.1)
            if s.pose and math.dist(s.here(), (x, y, z)) < ARRIVE_M: return True
        if timeout > 1.0: s.get_logger().warn(f'goto ({x:.0f},{y:.0f},{z:.0f}) timed out')
        return False

    def hold(s, x, y, z, sec):
        t0, samples = time.time(), []
        while time.time() - t0 < sec:
            s.goto(x, y, z, timeout=0.2)
            if s.pose: samples.append(s.here())
        return samples

    def deliver(s, t):
        tid = t['id']
        s.goto(t['x'], t['y'], SEARCH_ALT)
        s.goto(t['x'], t['y'], REFINE_ALT)
        s.spin(2.0)                                           # low-altitude re-observation
        r = next((u for u in s.targets if u['id'] == tid), t)
        s.get_logger().info(f"target #{tid}: survey ({t['x']:.1f}, {t['y']:.1f}) "
                            f"-> refined ({r['x']:.1f}, {r['y']:.1f})")
        s.goto(r['x'], r['y'], REFINE_ALT)
        s.goto(r['x'], r['y'], DROP_ALT)
        samples = s.hold(r['x'], r['y'], DROP_ALT, HOLD_S)
        s.log_drop(tid, r, samples)
        s.goto(r['x'], r['y'], SEARCH_ALT)

    def log_drop(s, tid, r, samples):
        if not samples: samples = [s.here()]
        rx, ry, rz = samples[-1]                      # release point = end of hold
        mx = sum(p[0] for p in samples) / len(samples)
        my = sum(p[1] for p in samples) / len(samples)
        spread = max(math.hypot(p[0] - mx, p[1] - my) for p in samples)
        off = math.hypot(rx - r['x'], ry - r['y'])
        s.drops.append((tid, r['x'], r['y'], rx, ry, rz, mx, my, spread, len(samples)))
        with open(DROPS_CSV, 'w') as f:
            f.write('id,est_x,est_y,rel_x,rel_y,rel_z,mean_x,mean_y,spread_m,samples\n')
            for d in s.drops:
                f.write(','.join(f'{v:.3f}' if isinstance(v, float) else str(v) for v in d) + '\n')
        s.get_logger().info(f'target #{tid}: payload released at ({rx:.2f}, {ry:.2f}, {rz:.1f}) '
                            f'| {off:.2f} m from estimate | hold spread {spread:.2f} m')

    def run(s):
        s.get_logger().info('waiting for FCU connection + local pose...')
        while rclpy.ok() and not (s.state and s.state.connected and s.pose): s.spin(0.2)
        s.call(s.mode, SetMode.Request(custom_mode='GUIDED')); s.spin(1.0)
        for _ in range(30):          # EKF3 may refuse arming for a while after boot
            if s.call(s.arm, CommandBool.Request(value=True)).success: break
            s.get_logger().info('arming refused (EKF still settling?), retrying in 3 s'); s.spin(3.0)
        else:
            s.get_logger().error('could not arm'); return
        s.call(s.tko, CommandTOL.Request(altitude=SEARCH_ALT))
        while s.here()[2] < SEARCH_ALT - 1.0: s.spin(0.2)

        Y0, Y1 = A.ylim if A.ylim else (-HALF_Y, HALF_Y)          # world frame
        ys = [Y0 + i * LANE_M for i in range(int((Y1 - Y0) / LANE_M + 1e-6) + 1)]
        for i, y in enumerate(ys):
            xa, xb = (-HALF_X, HALF_X) if i % 2 == 0 else (HALF_X, -HALF_X)
            s.get_logger().info(f'survey lane {i+1}/{len(ys)}  y={y:.0f} m')
            s.goto(xa - OX, y - OY, SEARCH_ALT); s.goto(xb - OX, y - OY, SEARCH_ALT)   # world -> own local frame
        s.spin(2.0)

        todo = list(s.targets)
        s.get_logger().info(f'survey complete: {len(todo)} confirmed targets')
        while todo:
            cx, cy, _ = s.here()
            t = min(todo, key=lambda t: math.hypot(t['x'] - cx, t['y'] - cy)); todo.remove(t)
            s.deliver(t)
        s.call(s.mode, SetMode.Request(custom_mode='RTL'))
        s.get_logger().info('all deliveries done - RTL')

def main():
    rclpy.init(); m = Mission()
    try: m.run()
    except KeyboardInterrupt: pass
    m.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
