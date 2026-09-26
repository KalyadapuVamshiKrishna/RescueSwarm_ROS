#!/usr/bin/env python3
"""RescueSwarm single-drone autonomous mission. Uses NO survivor coordinates.
1. Take off, fly a lawnmower survey over the search box around home.
2. Read confirmed targets from ai_node (/ai/targets).
3. Each target, nearest first: fly over, drop to REFINE_ALT so ai_node re-observes
   it from low altitude, re-centre on the refined position, descend to DROP_ALT,
   hold (simulated drop), climb.
4. RTL."""
import json, math, os, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL

SEARCH_ALT, REFINE_ALT, DROP_ALT = 20.0, 8.0, 5.0
HALF_X = HALF_Y = float(sys.argv[1]) if len(sys.argv) > 1 else 170.0  # search box half-size, m
LANE_M = 30.0             # image is 37 m wide at 20 m -> ~20% sidelap
ARRIVE_M, HOLD_S = 2.0, 5.0
DROPS_CSV = os.path.expanduser('~/rescueswarm_sim/deliveries.csv')

class Mission(Node):
    def __init__(s):
        super().__init__('rescue_mission')
        s.pose = s.state = None; s.targets = []; s.drops = []
        s.create_subscription(PoseStamped, '/mavros/local_position/pose',
                              lambda m: setattr(s, 'pose', m), qos_profile_sensor_data)
        s.create_subscription(State, '/mavros/state',
                              lambda m: setattr(s, 'state', m), qos_profile_sensor_data)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        s.create_subscription(String, '/ai/targets',
                              lambda m: setattr(s, 'targets', json.loads(m.data)), latched)
        s.sp   = s.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        s.arm  = s.create_client(CommandBool, '/mavros/cmd/arming')
        s.mode = s.create_client(SetMode, '/mavros/set_mode')
        s.tko  = s.create_client(CommandTOL, '/mavros/cmd/takeoff')

    def spin(s, sec):
        t0 = time.time()
        while time.time() - t0 < sec: rclpy.spin_once(s, timeout_sec=0.05)

    def call(s, cli, req):
        cli.wait_for_service(); f = cli.call_async(req)
        while not f.done(): rclpy.spin_once(s, timeout_sec=0.05)
        return f.result()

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
        if not s.call(s.arm, CommandBool.Request(value=True)).success:
            s.get_logger().error('arming refused - check the MAVProxy console'); return
        s.call(s.tko, CommandTOL.Request(altitude=SEARCH_ALT))
        while s.here()[2] < SEARCH_ALT - 1.0: s.spin(0.2)

        ys = [-HALF_Y + i * LANE_M for i in range(int(2 * HALF_Y / LANE_M) + 1)]
        for i, y in enumerate(ys):
            xa, xb = (-HALF_X, HALF_X) if i % 2 == 0 else (HALF_X, -HALF_X)
            s.get_logger().info(f'survey lane {i+1}/{len(ys)}  y={y:.0f} m')
            s.goto(xa, y, SEARCH_ALT); s.goto(xb, y, SEARCH_ALT)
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
