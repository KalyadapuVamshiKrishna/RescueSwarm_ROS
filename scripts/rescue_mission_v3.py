#!/usr/bin/env python3
"""RescueSwarm mission, scenario-aware. Uses NO survivor coordinates.
Surveys this drone's share of a polygon (lanes planned by swarm_lib, the same planner that drew the preview),
then delivers to each confirmed target with a low-altitude re-check, then RTL.
Identical to rescue_mission_v2.py except for where the survey lanes come from.

  rescue_mission_v3.py --scenario ~/rescueswarm_sim/scenarios/rand_7 --ns /uav1 --origin 0 0 --index 0 --count 2 --alt 20
"""
import argparse, json, math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL

SEARCH_ALT, REFINE_ALT, DROP_ALT = 20.0, 8.0, 5.0
ARRIVE_M, HOLD_S = 2.0, 5.0
KITS = 6                      # BOM: 6 kits per drone

ap = argparse.ArgumentParser(description='RescueSwarm scenario mission')
ap.add_argument('--scenario', required=True, help='scenario folder containing scenario.json')
ap.add_argument('--ns', default='', help='ROS namespace of this drone, e.g. /uav1')
ap.add_argument('--origin', nargs=2, type=float, default=[0.0, 0.0], help='this drone\'s home in world coordinates, m')
ap.add_argument('--index', type=int, default=0, help='this drone\'s position in the team (0 = first)')
ap.add_argument('--count', type=int, default=2, help='number of drones sharing the survey')
ap.add_argument('--alt', type=float, default=SEARCH_ALT, help='search altitude, m')
ap.add_argument('--lane', type=float, default=None, help='lane spacing override, m')
A, _ = ap.parse_known_args()
NS, (OX, OY), SEARCH_ALT = A.ns, A.origin, A.alt
TAG = NS.strip('/')
DROPS_CSV = os.path.expanduser('~/rescueswarm_sim/deliveries' + ('_' + TAG if TAG else '') + '.csv')


def build_survey():
    """This drone's survey legs [(x0, x1, y), ...] in WORLD coordinates, from the scenario polygon."""
    sc = L.load_json(os.path.join(os.path.expanduser(A.scenario), 'scenario.json'))
    pl = sc.get('plan', {})
    starts = [tuple(sc['spawns'].get('uav%d' % (i + 1), (0.0, 0.0))) for i in range(A.count)]
    plans = L.plan_all([tuple(p) for p in sc['polygon']], A.count, A.lane or pl.get('lane_m', L.LANE_M),
                       pl.get('overshoot_m', L.OVERSHOOT_M), starts)
    return plans[A.index]['legs'], sc


class Mission(Node):
    def __init__(s):
        super().__init__('rescue_mission' + ('_' + TAG if TAG else ''))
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
        # live view feed (read by swarm_view.py): status at 2 Hz, events kept for late subscribers
        s.status_pub = s.create_publisher(String, NS + '/mission/status', 10)
        s.event_pub = s.create_publisher(String, NS + '/mission/events',
                                         QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                                    durability=DurabilityPolicy.TRANSIENT_LOCAL))
        s.st = dict(phase='waiting', lane=0, lanes=0, target=None, targets=0, delivered=0, kits=KITS)
        s.create_timer(0.5, lambda: s.status_pub.publish(String(data=json.dumps(s.st))))

    def ev(s, **kw):
        kw['t'] = time.time()
        s.event_pub.publish(String(data=json.dumps(kw)))
        s.status_pub.publish(String(data=json.dumps(s.st)))   # status follows every event at once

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
        s.st['delivered'] += 1; s.st['kits'] -= 1; s.st['target'] = None
        s.ev(type='release', id=tid, x=round(rx + OX, 2), y=round(ry + OY, 2), off=round(off, 2))
        s.get_logger().info(f'target #{tid}: payload released at ({rx:.2f}, {ry:.2f}, {rz:.1f}) '
                            f'| {off:.2f} m from estimate | hold spread {spread:.2f} m')

    def deliver(s, t):
        tid = t['id']
        s.st['target'] = tid
        s.ev(type='serve', id=tid, x=round(t['x'] + OX, 2), y=round(t['y'] + OY, 2))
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

    def run(s):
        legs, sc = build_survey()
        s.get_logger().info(f"scenario {sc['name']}: {len(legs)} survey lanes for drone {A.index + 1} of {A.count}")
        s.st['lanes'] = len(legs)
        s.ev(type='plan', lanes=len(legs), km=round(sum(abs(b - a) for a, b, _ in legs) / 1000, 2))
        s.get_logger().info('waiting for FCU connection + local pose...')
        while rclpy.ok() and not (s.state and s.state.connected and s.pose): s.spin(0.2)
        s.call(s.mode, SetMode.Request(custom_mode='GUIDED')); s.spin(1.0)
        for _ in range(30):          # EKF3 may refuse arming for a while after boot
            if s.call(s.arm, CommandBool.Request(value=True)).success: break
            s.get_logger().info('arming refused (EKF still settling?), retrying in 3 s'); s.spin(3.0)
        else:
            s.st['phase'] = 'failed'; s.ev(type='failed', why='could not arm')
            s.get_logger().error('could not arm'); return
        s.st['phase'] = 'takeoff'; s.ev(type='takeoff', alt=SEARCH_ALT)
        s.call(s.tko, CommandTOL.Request(altitude=SEARCH_ALT))
        while s.here()[2] < SEARCH_ALT - 1.0: s.spin(0.2)

        for i, (x0, x1, y) in enumerate(legs):
            s.st.update(phase='survey', lane=i + 1)
            s.ev(type='lane', lane=i + 1, lanes=len(legs), y=round(y, 1))
            s.get_logger().info(f'survey lane {i+1}/{len(legs)}  y={y:.0f} m  x {x0:.0f} -> {x1:.0f}')
            s.goto(x0 - OX, y - OY, SEARCH_ALT); s.goto(x1 - OX, y - OY, SEARCH_ALT)   # world -> own local frame
        s.spin(2.0)

        todo = list(s.targets)
        s.get_logger().info(f'survey complete: {len(todo)} confirmed targets')
        s.st.update(phase='deliver', targets=len(todo))
        s.ev(type='survey_done', targets=len(todo))
        while todo:
            cx, cy, _ = s.here()
            t = min(todo, key=lambda t: math.hypot(t['x'] - cx, t['y'] - cy)); todo.remove(t)
            s.deliver(t)
        s.st.update(phase='rtl', target=None); s.ev(type='rtl')
        s.call(s.mode, SetMode.Request(custom_mode='RTL'))
        s.get_logger().info('all deliveries done - RTL')


def main():
    rclpy.init(); m = Mission()
    try: m.run()
    except KeyboardInterrupt: pass
    m.destroy_node(); rclpy.shutdown()


if __name__ == '__main__': main()
