#!/usr/bin/env python3
"""RescueSwarm drone-side mission, v4: follows the plan published by the GCS coordinator.

  rescue_mission_v4.py --ns /uav1 --origin 0 0 --alt 20 [--refine-alt 15 --drop-alt 15]

What changed from v3: the drone no longer decides its own lanes or deliveries. It reads /uavN/gcs/plan
(latched JSON) and executes it:
  mode 'survey'   fly the listed lanes (skipping ids already flown); when none are left, report survey_done and hold
  mode 'deliver'  work through the queue: deliver items, and 'reload' items (land at launch, wait, relaunch)
  mode 'final'    return to launch
Actions are atomic (a lane, a delivery, a reload); a newer plan is picked up between actions.
Delivery profile: search altitude -> re-observe at --refine-alt (2 s) -> release at --drop-alt (5 s hold, stand-in for the
winch) -> back to search altitude. Defaults 15 m / 15 m (v3: 8 m / 5 m). The kit's drift and swing below the drone are NOT
simulated, so the scored release point is the drone's position, not where a lowered kit would land.
Kits are ENFORCED: a delivery with no kit left forces a reload first (interlock).
Safety: with no new plan for --gcs-timeout seconds while holding, the drone returns to launch by itself.

Same /uavN/mission/status and /uavN/mission/events feed as v3 (dashboard unchanged), plus:
  events: lane_done, queue_done, reload; fields id/gid/seq/cycle_s
  status: serving_gid
"""
import argparse, json, math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL

SEARCH_ALT, REFINE_ALT, DROP_ALT = 20.0, 15.0, 15.0
ARRIVE_M, HOLD_S = 2.0, 5.0
KITS = 6                      # BOM: 6 kits per drone
REFINE_MATCH_M = 3.0          # a re-observation within this of the GCS estimate is the same survivor

ap = argparse.ArgumentParser(description='RescueSwarm plan-driven mission')
ap.add_argument('--ns', default='', help='ROS namespace of this drone, e.g. /uav1')
ap.add_argument('--origin', nargs=2, type=float, default=[0.0, 0.0], help="this drone's home in world coordinates, m")
ap.add_argument('--alt', type=float, default=SEARCH_ALT, help='search altitude, m')
ap.add_argument('--refine-alt', type=float, default=REFINE_ALT, help='altitude of the low re-observation before a drop, m (v3 used 8)')
ap.add_argument('--drop-alt', type=float, default=DROP_ALT, help='payload release altitude, m (v3 used 5; the BOM winch lowers the kit from 10-15 m)')
ap.add_argument('--plan-wait', type=float, default=120.0, help='give up if no plan arrives before take-off, s')
ap.add_argument('--gcs-timeout', type=float, default=120.0, help='[placeholder] holding this long with no new plan -> return to launch, s')
ap.add_argument('--reload-s', type=float, default=None, help='override the reload time carried in the plan, s')
A, _ = ap.parse_known_args()
NS, (OX, OY), SEARCH_ALT, REFINE_ALT, DROP_ALT = A.ns, A.origin, A.alt, A.refine_alt, A.drop_alt
TAG = NS.strip('/')
DROPS_CSV = os.path.expanduser('~/rescueswarm_sim/deliveries' + ('_' + TAG if TAG else '') + '.csv')


class Mission(Node):
    def __init__(s):
        super().__init__('rescue_mission' + ('_' + TAG if TAG else ''))
        s.pose = s.state = s.plan = None
        s.plan_t = time.time()
        s.targets, s.drops = [], []
        s.create_subscription(PoseStamped, NS + '/mavros/local_position/pose', lambda m: setattr(s, 'pose', m), qos_profile_sensor_data)
        s.create_subscription(State, NS + '/mavros/state', lambda m: setattr(s, 'state', m), qos_profile_sensor_data)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        s.create_subscription(String, NS + '/ai/targets', lambda m: setattr(s, 'targets', json.loads(m.data)), latched)
        s.create_subscription(String, NS + '/gcs/plan', s.on_plan, latched)
        s.sp = s.create_publisher(PoseStamped, NS + '/mavros/setpoint_position/local', 10)
        s.arm = s.create_client(CommandBool, NS + '/mavros/cmd/arming')
        s.mode = s.create_client(SetMode, NS + '/mavros/set_mode')
        s.tko = s.create_client(CommandTOL, NS + '/mavros/cmd/takeoff')
        s.status_pub = s.create_publisher(String, NS + '/mission/status', 10)
        s.event_pub = s.create_publisher(String, NS + '/mission/events',
                                         QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                                    durability=DurabilityPolicy.TRANSIENT_LOCAL))
        s.st = dict(phase='waiting', lane=0, lanes=0, target=None, targets=0, delivered=0, kits=KITS, serving_gid=None)
        s.create_timer(0.5, lambda: s.status_pub.publish(String(data=json.dumps(s.st))))
        s.flown, s.done = set(), set()

    # ---- plumbing (same patterns as v3) ----------------------------------------------------------
    def on_plan(s, m):
        p = json.loads(m.data)
        if s.plan is None or p['seq'] > s.plan['seq']:
            s.plan, s.plan_t = p, time.time()
            s.get_logger().info('plan seq %d: %s, %d lanes, %d queue items' % (p['seq'], p['mode'], len(p['survey']), len(p['queue'])))

    def ev(s, **kw):
        kw['t'] = time.time()
        s.event_pub.publish(String(data=json.dumps(kw)))
        s.status_pub.publish(String(data=json.dumps(s.st)))

    def spin(s, sec):
        t0 = time.time()
        while time.time() - t0 < sec: rclpy.spin_once(s, timeout_sec=0.05)

    def call(s, cli, req, tries=5, per_try=8.0):
        cli.wait_for_service()
        for _ in range(tries):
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

    # ---- launch / land / reload -------------------------------------------------------------------
    def launch(s):
        s.call(s.mode, SetMode.Request(custom_mode='GUIDED')); s.spin(1.0)
        for _ in range(30):          # EKF3 may refuse arming for a while after boot
            if s.call(s.arm, CommandBool.Request(value=True)).success: break
            s.get_logger().info('arming refused (EKF still settling?), retrying in 3 s'); s.spin(3.0)
        else:
            return False
        s.call(s.tko, CommandTOL.Request(altitude=SEARCH_ALT))
        while s.here()[2] < SEARCH_ALT - 1.0: s.spin(0.2)
        return True

    def reload(s, reload_s, forced=False):
        """Fly home, land, wait for the kit swap, take off again. Kits are refilled only after relaunch."""
        s.st.update(phase='reload', target=None, serving_gid=None)
        s.ev(type='reload_start', forced=forced)
        s.goto(0.0, 0.0, SEARCH_ALT)                   # own local origin = own launch point
        s.call(s.mode, SetMode.Request(custom_mode='LAND'))
        t0 = time.time()
        while time.time() - t0 < 120.0 and not (s.here()[2] < 0.3 and not (s.state and s.state.armed)):
            s.spin(0.3)
        s.spin(reload_s)
        if not s.launch():
            s.st['phase'] = 'failed'; s.ev(type='failed', why='could not relaunch after reload'); raise SystemExit(1)
        s.st['kits'] = KITS
        s.ev(type='reload', kits=KITS)
        s.get_logger().info('reloaded: %d kits, back at %.0f m' % (KITS, SEARCH_ALT))

    # ---- survey ----------------------------------------------------------------------------------
    def fly_lane(s, lane, p):
        n_done = len([l for l in p['survey'] if l['id'] in s.flown])
        s.st.update(phase='survey', lane=n_done + 1, lanes=len(p['survey']), target=None)
        s.ev(type='lane', id=lane['id'], lane=n_done + 1, lanes=len(p['survey']), y=round(lane['y'], 1))
        s.get_logger().info(f"survey lane {lane['id']} ({n_done + 1}/{len(p['survey'])})  y={lane['y']:.0f} m  x {lane['x0']:.0f} -> {lane['x1']:.0f}")
        s.goto(lane['x0'] - OX, lane['y'] - OY, SEARCH_ALT); s.goto(lane['x1'] - OX, lane['y'] - OY, SEARCH_ALT)
        s.flown.add(lane['id'])
        s.ev(type='lane_done', id=lane['id'])

    # ---- delivery ---------------------------------------------------------------------------------
    def refined(s, lx, ly):
        """Best local-frame estimate for a survivor expected at (lx, ly): the nearest of this drone's own
        confirmed tracks within REFINE_MATCH_M, else the GCS estimate. (Matched by position, not id: the
        survivor may have been found by the OTHER drone.)"""
        c = [u for u in s.targets if math.hypot(u['x'] - lx, u['y'] - ly) < REFINE_MATCH_M]
        if not c: return lx, ly, False
        b = min(c, key=lambda u: math.hypot(u['x'] - lx, u['y'] - ly)); return b['x'], b['y'], True

    def deliver(s, q):
        gid, t0 = q['gid'], time.time()
        lx, ly = q['x'] - OX, q['y'] - OY
        s.st.update(phase='deliver', target=gid, serving_gid=gid)
        s.ev(type='serve', id=gid, gid=gid, x=round(q['x'], 2), y=round(q['y'], 2))
        s.goto(lx, ly, SEARCH_ALT); s.goto(lx, ly, REFINE_ALT)
        s.spin(2.0)                                           # low-altitude re-observation
        rx, ry, own = s.refined(lx, ly)
        s.get_logger().info(f"target #{gid}: GCS ({lx:.1f}, {ly:.1f}) -> refined ({rx:.1f}, {ry:.1f}) [{'own track' if own else 'no own track'}]")
        s.goto(rx, ry, REFINE_ALT); s.goto(rx, ry, DROP_ALT)
        samples = s.hold(rx, ry, DROP_ALT, HOLD_S)
        if not samples: samples = [s.here()]
        px, py, pz = samples[-1]                              # release point = end of hold
        mx = sum(p[0] for p in samples) / len(samples); my = sum(p[1] for p in samples) / len(samples)
        spread = max(math.hypot(p[0] - mx, p[1] - my) for p in samples)
        off = math.hypot(px - rx, py - ry)
        s.drops.append((gid, rx, ry, px, py, pz, mx, my, spread, len(samples)))
        with open(DROPS_CSV, 'w') as f:
            f.write('id,est_x,est_y,rel_x,rel_y,rel_z,mean_x,mean_y,spread_m,samples\n')
            for d in s.drops: f.write(','.join(f'{v:.3f}' if isinstance(v, float) else str(v) for v in d) + '\n')
        s.done.add(gid)
        s.st['delivered'] += 1; s.st['kits'] -= 1; s.st.update(target=None, serving_gid=None)
        s.goto(px, py, SEARCH_ALT)
        s.ev(type='release', id=gid, gid=gid, x=round(px + OX, 2), y=round(py + OY, 2), off=round(off, 2),
             cycle_s=round(time.time() - t0, 1))
        s.get_logger().info(f'target #{gid}: payload released at ({px:.2f}, {py:.2f}, {pz:.1f}) | {off:.2f} m from estimate | hold spread {spread:.2f} m')

    def next_item(s, p):
        for q in p['queue']:
            if q['type'] == 'deliver' and q['gid'] in s.done: continue
            if q['type'] == 'reload' and s.st['kits'] > 0: continue      # only reload when the kits are really out
            return q
        return None

    # ---- waiting for the GCS ------------------------------------------------------------------------
    def wait_new_plan(s, seq, what):
        s.st.update(phase='hold', target=None, serving_gid=None)
        s.get_logger().info(f'{what}: holding for the next GCS plan')
        t0 = time.time()
        x, y, _ = s.here()
        while rclpy.ok() and s.plan['seq'] <= seq:
            s.goto(x, y, SEARCH_ALT, timeout=0.3)
            if time.time() - max(t0, s.plan_t) > A.gcs_timeout:
                s.get_logger().error(f'no plan from the GCS for {A.gcs_timeout:.0f} s - returning to launch')
                s.ev(type='gcs_timeout'); return False
        return True

    # ---- the mission ------------------------------------------------------------------------------------
    def run(s):
        s.get_logger().info('waiting for FCU connection, local pose and a GCS plan...')
        t0 = time.time()
        while rclpy.ok() and not (s.state and s.state.connected and s.pose and s.plan): 
            s.spin(0.2)
            if time.time() - t0 > A.plan_wait and not s.plan:
                s.st['phase'] = 'failed'; s.ev(type='failed', why='no GCS plan'); s.get_logger().error('no GCS plan - not flying'); return
        if not s.launch():
            s.st['phase'] = 'failed'; s.ev(type='failed', why='could not arm'); s.get_logger().error('could not arm'); return
        s.st['phase'] = 'takeoff'; s.ev(type='takeoff', alt=SEARCH_ALT)
        s.ev(type='plan', lanes=len(s.plan['survey']), km=round(sum(abs(l['x1'] - l['x0']) for l in s.plan['survey']) / 1000, 2))
        while rclpy.ok():
            p = s.plan
            if p['mode'] == 'survey':
                lane = next((l for l in p['survey'] if l['id'] not in s.flown), None)
                if lane: s.fly_lane(lane, p); continue
                s.ev(type='survey_done', seq=p['seq'], targets=len(s.targets))
                if not s.wait_new_plan(p['seq'], 'survey done'): break
            elif p['mode'] == 'deliver':
                s.st.update(targets=len([q for q in p['queue'] if q['type'] == 'deliver']))
                q = s.next_item(p)
                if q is None:
                    s.ev(type='queue_done', seq=p['seq'])
                    if not s.wait_new_plan(p['seq'], 'queue done'): break
                    continue
                reload_s = A.reload_s if A.reload_s is not None else p.get('reload_s', 60.0)
                if q['type'] == 'reload': s.reload(reload_s)
                elif s.st['kits'] <= 0: s.reload(reload_s, forced=True)   # interlock: never fly out without a kit
                else: s.deliver(q)
            else:                                                          # 'final'
                break
        s.st.update(phase='rtl', target=None, serving_gid=None); s.ev(type='rtl')
        s.call(s.mode, SetMode.Request(custom_mode='RTL'))
        s.get_logger().info('RTL')


def main():
    rclpy.init(); m = Mission()
    try: m.run()
    except KeyboardInterrupt: pass
    m.destroy_node(); rclpy.shutdown()


if __name__ == '__main__': main()
