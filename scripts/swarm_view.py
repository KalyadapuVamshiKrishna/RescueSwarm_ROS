#!/usr/bin/env python3
"""RescueSwarm live view: a read-only browser dashboard for the two-drone simulation.

  swarm_view.py --scenario ~/rescueswarm_sim/scenarios/rand_7            # live, from the ROS topics
  swarm_view.py --scenario ~/rescueswarm_sim/scenarios/rand_7 --demo     # no ROS: synthetic drones fly the plan
  swarm_view.py --world ~/ardupilot_gazebo/worlds/iris_runway.sdf         # default world (no polygon)

Open http://localhost:8090, or http://<this-pc-ip>:8090 from another machine on the network.
start_swarm.sh starts it automatically and records the feed to <run>/viz.jsonl.
Read-only: it subscribes to topics and never sends anything to the drones.
"""
import argparse
import json
import math
import os
import random
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L

HERE = os.path.dirname(os.path.abspath(__file__))
UAVS = ['uav1', 'uav2']
KITS = 6            # BOM: 6 kits per drone
MERGE_M = 4.0       # same radius ai_node uses to merge sightings
LIMIT_S = 1800      # competition mission time
PUSH_HZ = 4.0
REC_HZ = 2.0
COVER_MIN_ALT = 10.0
SILENT_S = 10.0     # no position from any drone for this long = the run has ended
TERMINAL = ('rtl', 'done', 'failed')
STOP_AT_RTL = False  # demo only: stop feeding data once RTL is commanded (what start_swarm.sh does to a real run)


# ----------------------------------------------------------------------------- coverage grid
class Grid:
    """2 m cells inside the polygon; a cell counts as seen once it falls inside a usable camera footprint."""

    def __init__(g, poly, step=2.0):
        g.step = step
        g.x0, g.y0, x1, y1 = L.bounds(poly)
        g.nx = int((x1 - g.x0) / step) + 1
        g.ny = int((y1 - g.y0) / step) + 1
        g.inside = set()
        g.seen = set()
        for i in range(g.nx):
            for j in range(g.ny):
                if L.point_in_poly(g.x0 + (i + .5) * step, g.y0 + (j + .5) * step, poly):
                    g.inside.add((i, j))

    def mark(g, x, y, yaw, hx, hy):
        c, s = math.cos(yaw), math.sin(yaw)
        r = math.hypot(hx, hy)
        for i in range(max(0, int((x - r - g.x0) / g.step)), min(g.nx, int((x + r - g.x0) / g.step) + 1)):
            for j in range(max(0, int((y - r - g.y0) / g.step)), min(g.ny, int((y + r - g.y0) / g.step) + 1)):
                k = (i, j)
                if k in g.inside and k not in g.seen:
                    dx = g.x0 + (i + .5) * g.step - x
                    dy = g.y0 + (j + .5) * g.step - y
                    if abs(dx * c + dy * s) <= hx and abs(-dx * s + dy * c) <= hy:
                        g.seen.add(k)

    def pct(g):
        return 100.0 * len(g.seen) / max(1, len(g.inside))


# ----------------------------------------------------------------------------- shared state
class State:
    def __init__(s, sc):
        s.lock = threading.RLock()
        s.sc = sc
        s.d = {u: dict(u=u, link=False, last=0.0, conn=False, mode='', armed=False, x=None, y=None, z=0.0, yaw=0.0,
                       course=None, spd_xy=0.0, dist=0.0, gs=None, climb=None, hdg=None, thr=None, volt=None, pct=None, sats=None, fix=None,
                       phase='', lane=0, lanes=0, target=None, targets=0, delivered=0, kits=KITS) for u in UAVS}
        s.dets = {u: {} for u in UAVS}           # id -> {'id','x','y','hits'} in world frame
        s.releases = []
        s.events = []
        s.seq = 0
        s.trails = {u: [] for u in UAVS}         # [x, y, z, yaw]
        s.t0 = time.time()
        s.t_arm = None
        s.t_end = None                         # mission clock stops here
        s.end_reason = ''                      # 'complete' | 'landed' | 'feed stopped'
        s.t_disarm = None
        s.t_done = {}                          # drone -> time its mission reached rtl/done/failed
        s.prev_v = {u: None for u in UAVS}
        s.odo = {u: 0.0 for u in UAVS}
        s.vel = {u: [0.0, 0.0] for u in UAVS}
        s.seen_ev = set()
        s.prev_link = {u: None for u in UAVS}
        s.grid = Grid(sc['polygon']) if sc.get('polygon') else None
        s.dets_version = 0

    def event(s, u, text, kind='info'):
        s.seq += 1
        s.events.append(dict(seq=s.seq, t=time.time(), u=u, text=text, kind=kind))
        del s.events[:-300]

    # -- inputs (from ROS or the demo) --
    def on_pose(s, u, x, y, z, yaw):
        with s.lock:
            d = s.d[u]
            now = time.time()
            d.update(x=x, y=y, z=z, yaw=yaw, last=now)
            pv = s.prev_v[u]
            if pv and 0 < now - pv[0] < 2.0:
                dt, dx, dy = now - pv[0], x - pv[1], y - pv[2]
                step = math.sqrt(dx * dx + dy * dy + (z - pv[3]) ** 2)
                if step < 30:
                    s.odo[u] += step
                    d['dist'] = round(s.odo[u], 1)          # rounded copy only: rounding each sample would lose ~10%
                a = min(1.0, dt / 0.5)
                s.vel[u][0] += a * (dx / dt - s.vel[u][0])
                s.vel[u][1] += a * (dy / dt - s.vel[u][1])
                d['spd_xy'] = round(math.hypot(*s.vel[u]), 2)
                if d['spd_xy'] > 1.0:
                    d['course'] = round(math.degrees(math.atan2(s.vel[u][0], s.vel[u][1])) % 360, 1) % 360
            s.prev_v[u] = (now, x, y, z)
            tr = s.trails[u]
            if not tr or math.dist(tr[-1][:2], (x, y)) > 2.0 or abs(tr[-1][2] - z) > 1.0:
                tr.append([round(x, 2), round(y, 2), round(z, 1), round(yaw, 3)])
                del tr[:-8000]
            if s.grid and z > COVER_MIN_ALT:
                s.grid.mark(x, y, yaw, *L.footprint_half(z))

    def on_fc(s, u, mode=None, armed=None, conn=None):
        with s.lock:
            d = s.d[u]
            if mode is not None and mode != d['mode']:
                if d['mode']:
                    s.event(u, 'mode %s' % mode)
                d['mode'] = mode
            if armed is not None and armed != d['armed']:
                s.event(u, 'armed' if armed else 'disarmed', 'good' if armed else 'info')
                d['armed'] = armed
                if armed and s.t_arm is None:
                    s.t_arm = time.time()
                if armed:
                    s.t_disarm = None
                elif s.t_arm and not any(v['armed'] for v in s.d.values()):
                    s.t_disarm = time.time()
            if conn is not None:
                d['conn'] = conn

    def on_telem(s, u, **kw):
        with s.lock:
            s.d[u].update({k: v for k, v in kw.items() if v is not None})

    def on_targets(s, u, targets, ox, oy):
        with s.lock:
            cur = s.dets[u]
            for t in targets:
                tid = t['id']
                x, y = t['x'] + ox, t['y'] + oy
                if tid not in cur:
                    s.event(u, 'found target #%s at (%.0f, %.0f)' % (tid, x, y), 'good')
                cur[tid] = dict(id=tid, x=round(x, 2), y=round(y, 2), hits=t.get('hits', 0))
            s.dets_version += 1

    def on_status(s, u, st):
        with s.lock:
            s.d[u].update({k: st[k] for k in ('phase', 'lane', 'lanes', 'target', 'targets', 'delivered', 'kits') if k in st})
            if s.d[u]['phase'] in TERMINAL:
                s.t_done.setdefault(u, time.time())
            else:
                s.t_done.pop(u, None)

    def on_mission_event(s, u, ev):
        with s.lock:
            key = (u, ev.get('t'), ev.get('type'), ev.get('id'), ev.get('lane'))
            if key in s.seen_ev:
                return
            s.seen_ev.add(key)
            k = ev.get('type')
            if k == 'plan':
                s.event(u, 'plan: %d lanes, %.1f km' % (ev.get('lanes', 0), ev.get('km', 0)))
            elif k == 'takeoff':
                s.event(u, 'taking off to %.0f m' % ev.get('alt', 0))
            elif k == 'lane':
                s.event(u, 'lane %d/%d (y = %.0f m)' % (ev.get('lane', 0), ev.get('lanes', 0), ev.get('y', 0)))
            elif k == 'survey_done':
                s.event(u, 'survey done: %d targets confirmed' % ev.get('targets', 0), 'good')
            elif k == 'serve':
                s.event(u, 'serving target #%s' % ev.get('id'))
            elif k == 'release':
                s.releases.append(dict(u=u, id=ev.get('id'), x=ev.get('x'), y=ev.get('y'), t=ev.get('t')))
                s.event(u, 'payload released for #%s (%.2f m from estimate)' % (ev.get('id'), ev.get('off', 0)), 'good')
            elif k == 'rtl':
                s.event(u, 'all deliveries done, returning to launch')
            elif k == 'failed':
                s.event(u, 'mission failed: %s' % ev.get('why', ''), 'warn')
            else:
                s.event(u, str(ev))

    # -- outputs --
    def merged(s):
        pts = [(u, d['x'], d['y']) for u in UAVS for d in s.dets[u].values()]
        groups = []
        for u, x, y in pts:
            for g in groups:
                if math.dist((g['x'], g['y']), (x, y)) < MERGE_M:
                    g['by'].add(u)
                    break
            else:
                groups.append(dict(x=x, y=y, by={u}))
        return groups

    def update_end(s, now):
        """Stop the mission clock when the run is over. 'complete' (every drone has finished its deliveries) is final;
        'landed' and 'feed stopped' are provisional and clear if the drones arm or data resumes."""
        if s.end_reason == 'complete' or not s.t_arm:
            return
        reason, t = '', None
        last = [d['last'] for d in s.d.values() if d['last']]
        if len(s.t_done) == len(UAVS):
            reason, t = 'complete', max(s.t_done.values())
        elif s.t_disarm and not any(d['armed'] for d in s.d.values()):
            reason, t = 'landed', s.t_disarm
        elif len(last) == len(UAVS) and now - max(last) > SILENT_S:
            reason, t = 'feed stopped', max(last)
        if reason != s.end_reason:
            s.end_reason, s.t_end = reason, t
            mmss = '%d:%02d' % divmod(int(t - s.t_arm), 60) if t else ''
            if reason == 'complete':
                s.event(None, 'all deliveries done: mission clock stopped at %s' % mmss, 'good')
            elif reason == 'landed':
                s.event(None, 'all drones disarmed: mission clock stopped at %s' % mmss, 'good')
            elif reason == 'feed stopped':
                s.event(None, 'no data for %d s, run ended: mission clock stopped at %s' % (SILENT_S, mmss), 'warn')
            else:
                s.event(None, 'data resumed: mission clock running again')
        elif reason:
            s.t_end = t

    def snapshot(s):
        with s.lock:
            now = time.time()
            s.update_end(now)
            drones = []
            for u in UAVS:
                d = dict(s.d[u])
                d['age'] = round(now - d['last'], 1) if d['last'] else None
                link = d['age'] is not None and d['age'] < 2.0
                if s.prev_link[u] and not link and not s.end_reason:
                    s.event(u, 'link lost: no position for 2 s', 'warn')
                elif s.prev_link[u] is False and link:
                    s.event(u, 'link back', 'good')
                if d['last']:
                    s.prev_link[u] = link
                d['link'] = link
                d['found'] = len(s.dets[u])
                drones.append(d)
            g = s.merged()
            return dict(t=now, t_arm=s.t_arm, t0=s.t0,
                        elapsed=((s.t_end or now) - s.t_arm) if s.t_arm else None, ended=bool(s.end_reason), end_reason=s.end_reason, run='%s|%.0f' % (s.sc['name'], s.t0),
                        cov=round(s.grid.pct(), 1) if s.grid else None,
                        drones=drones,
                        dets=[dict(v, u=u) for u in UAVS for v in s.dets[u].values()],
                        found=len(g), both=sum(1 for x in g if len(x['by']) > 1),
                        releases=list(s.releases), delivered=len(s.releases),
                        events=s.events[-60:], seq=s.seq, dv=s.dets_version)

    def history(s):
        with s.lock:
            return dict(trails={u: list(v) for u, v in s.trails.items()})


# ----------------------------------------------------------------------------- scenario
def load_scenario(A):
    sc = dict(name='default world', polygon=None, humans=[], spawns=dict(L.DEFAULT_SPAWNS), plans=[],
              alts=dict(L.DEFAULT_ALTS), area_m2=None)
    world = os.path.expanduser(A.world) if A.world else None
    if world and os.path.exists(world):
        spawns, humans = L.read_world(open(world).read())
        sc.update(spawns=spawns, humans=humans)
    if A.scenario:
        j = L.load_json(os.path.join(os.path.expanduser(A.scenario), 'scenario.json'))
        poly = [tuple(p) for p in j['polygon']]
        spawns = {u: tuple(v) for u, v in j['spawns'].items()}
        pl = j.get('plan', {})
        count = pl.get('count', 2)
        starts = [spawns.get('uav%d' % (i + 1), (0.0, 0.0)) for i in range(count)]
        try:                                                       # the same planner the mission flies (time-balanced, altitude-aware)
            import gcs_core as G
            alts_ = [pl.get('alts', {}).get('uav%d' % (i + 1), L.DEFAULT_ALTS.get('uav%d' % (i + 1), 20.0)) for i in range(count)]
            lg = G.make_initial_legs(poly, starts, planner='blocks', alts=alts_) if count == 2 else None
            plans = [dict(legs=lg['uav%d' % (i + 1)], lanes=len(lg['uav%d' % (i + 1)]), length_m=G.legs_length(lg['uav%d' % (i + 1)])) for i in range(2)] if lg else None
        except Exception:
            plans = None
        if plans is None:
            plans = L.plan_all(poly, count, pl.get('lane_m', L.LANE_M), pl.get('overshoot_m', L.OVERSHOOT_M), starts)
        sc.update(name=j['name'], polygon=poly, spawns=spawns, area_m2=j.get('area_m2'),
                  humans=[dict(name=h['name'], x=h['x'], y=h['y']) for h in j['humans']],
                  alts=pl.get('alts', sc['alts']),
                  plans=[dict(legs=p['legs'], lanes=p['lanes'], km=round(p['length_m'] / 1000, 2)) for p in plans])
    return sc


def public_scenario(sc):
    return dict(name=sc['name'], polygon=sc['polygon'], humans=sc['humans'], spawns=sc['spawns'],
                plans=sc['plans'], alts=sc['alts'], area_m2=sc['area_m2'], uavs=UAVS, kits=KITS,
                merge_m=MERGE_M, limit_s=LIMIT_S, cover_min_alt=COVER_MIN_ALT,
                cam=dict(w=L.CAM_W, h=L.CAM_H, f=L.CAM_F, eff=L.EFF))


# ----------------------------------------------------------------------------- live source: ROS
def start_ros(st):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String, Float64
    from sensor_msgs.msg import BatteryState
    from mavros_msgs.msg import State as FCState, VfrHud
    try:
        from mavros_msgs.msg import GPSRAW
    except ImportError:
        GPSRAW = None

    rclpy.init(args=[])
    n = Node('swarm_view')
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    history = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sensor = qos_profile_sensor_data

    def wire(u, ox, oy):
        def pose(m):
            p, q = m.pose.position, m.pose.orientation
            st.on_pose(u, p.x + ox, p.y + oy, p.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

        def batt(m):
            pc = m.percentage
            st.on_telem(u, volt=round(m.voltage, 2), pct=round(pc * 100) if pc == pc and 0 <= pc <= 1 else None)

        def js(fn):
            def cb(m):
                try:
                    fn(json.loads(m.data))
                except (ValueError, KeyError, TypeError):
                    pass
            return cb

        n.create_subscription(PoseStamped, '/%s/mavros/local_position/pose' % u, pose, sensor)
        n.create_subscription(FCState, '/%s/mavros/state' % u,
                              lambda m: st.on_fc(u, mode=m.mode, armed=m.armed, conn=m.connected), sensor)
        n.create_subscription(VfrHud, '/%s/mavros/vfr_hud' % u,
                              lambda m: st.on_telem(u, gs=round(m.groundspeed, 2), climb=round(m.climb, 2),
                                                    hdg=int(m.heading), thr=round(m.throttle, 3)), sensor)
        n.create_subscription(BatteryState, '/%s/mavros/battery' % u, batt, sensor)
        if GPSRAW is not None:
            n.create_subscription(GPSRAW, '/%s/mavros/gpsstatus/gps1/raw' % u,
                                  lambda m: st.on_telem(u, sats=int(m.satellites_visible), fix=int(m.fix_type)), sensor)
        n.create_subscription(String, '/%s/ai/targets' % u, js(lambda d: st.on_targets(u, d, ox, oy)), latched)
        n.create_subscription(String, '/%s/mission/status' % u, js(lambda d: st.on_status(u, d)), 10)
        n.create_subscription(String, '/%s/mission/events' % u, js(lambda d: st.on_mission_event(u, d)), history)

    for u in UAVS:
        ox, oy = st.sc['spawns'].get(u, (0.0, 0.0))
        wire(u, ox, oy)
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    return 'ROS topics /uav1, /uav2' + ('' if GPSRAW else ' (no GPSRAW message type: satellite count hidden)')


# ----------------------------------------------------------------------------- demo source
class DemoDrone(threading.Thread):
    """Flies the planned lanes, 'detects' true survivors under its footprint, delivers, returns. No physics."""

    def __init__(dm, st, u, idx, speed):
        super().__init__(daemon=True)
        dm.st, dm.u, dm.idx, dm.speed = st, u, idx, speed
        dm.dt = 0.05
        sx, sy = st.sc['spawns'][u]
        dm.home = (sx, sy)
        dm.p = [sx, sy, 0.0]
        dm.yaw = 0.0
        dm.alt = float(st.sc['alts'].get(u, 20.0))
        dm.legs = st.sc['plans'][idx]['legs'] if st.sc['plans'] else []
        dm.gs = dm.climb = 0.0
        dm.found = {}
        dm.hits = {}
        dm.status = dict(phase='waiting', lane=0, lanes=len(dm.legs), target=None, targets=0, delivered=0, kits=KITS)
        dm.rng = random.Random(u)
        dm.t_status = 0.0

    def ev(dm, **kw):
        kw['t'] = time.time()
        dm.st.on_mission_event(dm.u, kw)
        dm.st.on_status(dm.u, dm.status)          # the real mission publishes status on every event too

    def tick(dm):
        time.sleep(dm.dt / dm.speed)
        st = dm.st
        st.on_pose(dm.u, dm.p[0], dm.p[1], dm.p[2], dm.yaw)
        st.on_telem(dm.u, gs=round(dm.gs, 2), climb=round(dm.climb, 2), hdg=int((90 - math.degrees(dm.yaw)) % 360),
                    thr=round(0.34 + 0.02 * dm.gs / 9 + 0.04 * max(0, dm.climb) / 2.5, 3), volt=50.4, pct=100, sats=10, fix=3)
        if dm.p[2] > COVER_MIN_ALT:
            hx, hy = L.footprint_half(dm.p[2])
            for h in st.sc['humans']:
                if abs(h['x'] - dm.p[0]) <= hx and abs(h['y'] - dm.p[1]) <= hy:
                    n = h['name']
                    dm.hits[n] = dm.hits.get(n, 0) + 1
                    if n not in dm.found and dm.hits[n] >= 3:
                        dm.found[n] = dict(id=len(dm.found), x=h['x'] - dm.home[0] + dm.rng.gauss(0, .04),
                                           y=h['y'] - dm.home[1] + dm.rng.gauss(0, .04), hits=3)
                    if n in dm.found:
                        dm.found[n]['hits'] = dm.hits[n]
            st.on_targets(dm.u, [v for v in dm.found.values() if v['hits'] >= 3], *dm.home)
        now = time.time()
        if now - dm.t_status > 0.5 / dm.speed:
            dm.t_status = now
            st.on_status(dm.u, dm.status)

    def fly(dm, x, y, z, v=8.9, vz=2.5):
        while True:
            dx, dy, dz = x - dm.p[0], y - dm.p[1], z - dm.p[2]
            h = math.hypot(dx, dy)
            if h < 0.15 and abs(dz) < 0.1:
                break
            sh = min(h, v * dm.dt)
            sz = max(-vz * dm.dt, min(vz * dm.dt, dz))
            if h > 1e-6:
                dm.p[0] += dx / h * sh
                dm.p[1] += dy / h * sh
            dm.p[2] += sz
            dm.gs, dm.climb = sh / dm.dt, sz / dm.dt
            dm.tick()
        dm.gs = dm.climb = 0.0

    def hold(dm, sec):
        t = 0.0
        while t < sec:
            dm.tick()
            t += dm.dt

    def run(dm):
        st, u = dm.st, dm.u
        dm.hold(3 + 2 * dm.idx)
        st.on_fc(u, mode='GUIDED', conn=True)
        dm.ev(type='plan', lanes=len(dm.legs), km=st.sc['plans'][dm.idx]['km'] if st.sc['plans'] else 0)
        st.on_fc(u, armed=True)
        dm.status['phase'] = 'takeoff'
        dm.ev(type='takeoff', alt=dm.alt)
        dm.fly(dm.p[0], dm.p[1], dm.alt)
        for i, (x0, x1, y) in enumerate(dm.legs):
            dm.status.update(phase='survey', lane=i + 1)
            dm.ev(type='lane', lane=i + 1, lanes=len(dm.legs), y=y)
            dm.fly(x0, y, dm.alt)
            dm.fly(x1, y, dm.alt)
        todo = sorted(dm.found.values(), key=lambda t: t['id'])
        dm.status.update(phase='deliver', targets=len(todo), lane=len(dm.legs))
        dm.ev(type='survey_done', targets=len(todo))
        while todo:
            cx, cy = dm.p[0], dm.p[1]
            t = min(todo, key=lambda t: math.hypot(t['x'] + dm.home[0] - cx, t['y'] + dm.home[1] - cy))
            todo.remove(t)
            wx, wy = t['x'] + dm.home[0], t['y'] + dm.home[1]
            dm.status['target'] = t['id']
            dm.ev(type='serve', id=t['id'], x=wx, y=wy)
            dm.fly(wx, wy, dm.alt)
            dm.fly(wx, wy, 8.0)
            dm.hold(2.0)
            dm.fly(wx, wy, 5.0)
            dm.hold(5.0)
            dm.status['delivered'] += 1
            dm.status['kits'] -= 1
            dm.status['target'] = None
            dm.ev(type='release', id=t['id'], x=round(dm.p[0], 2), y=round(dm.p[1], 2), off=round(abs(dm.rng.gauss(0, .02)), 2))
            dm.fly(wx, wy, dm.alt)
        dm.status.update(phase='rtl', target=None)
        dm.ev(type='rtl')
        if STOP_AT_RTL:
            while True:
                time.sleep(1.0)               # feed stops here, as when start_swarm.sh ends the run at the RTL command
        st.on_fc(u, mode='RTL')
        dm.fly(dm.p[0], dm.p[1], 15.0)
        dm.fly(dm.home[0], dm.home[1], 15.0)
        dm.fly(dm.home[0], dm.home[1], 0.0, vz=1.0)
        st.on_fc(u, armed=False)
        dm.status['phase'] = 'done'
        while True:
            dm.tick()


def start_demo(st, speed):
    if not st.sc['plans']:
        raise SystemExit('--demo needs --scenario (it flies the planned lanes)')
    for i, u in enumerate(UAVS):
        DemoDrone(st, u, i, speed).start()
    return 'demo: synthetic drones at %gx speed (no ROS)' % speed


# ----------------------------------------------------------------------------- recording
def recorder(st, path):
    last_dv, last_seq, t_alive = -1, 0, time.time()
    with open(path, 'w') as f:
        f.write(json.dumps(dict(kind='scenario', sc=public_scenario(st.sc))) + '\n')
        while True:
            time.sleep(1.0 / REC_HZ)
            s = st.snapshot()
            if any(d['link'] for d in s['drones']) or not any(d['last'] for d in s['drones']):
                t_alive = time.time()
            elif time.time() - t_alive > 30:
                continue          # run is over: stop growing the file
            rec = dict(kind='frame', t=round(s['t'], 2), cov=s['cov'], found=s['found'], delivered=s['delivered'],
                       drones=[{k: d[k] for k in ('u', 'x', 'y', 'z', 'yaw', 'gs', 'climb', 'mode', 'armed', 'phase',
                                                  'lane', 'target', 'kits', 'link', 'course', 'dist')} for d in s['drones']])
            if s['dv'] != last_dv:
                rec['dets'] = s['dets']
                last_dv = s['dv']
            new = [e for e in s['events'] if e['seq'] > last_seq]
            if new:
                rec['ev'] = new
                last_seq = new[-1]['seq']
            f.write(json.dumps(rec) + '\n')
            f.flush()


# ----------------------------------------------------------------------------- HTTP
def make_handler(st, page):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send_json(self, obj):
            b = json.dumps(obj).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-cache')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            path = self.path.split('?')[0]
            if path in ('/', '/index.html'):
                b = open(page, 'rb').read()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Cache-Control', 'no-cache')
                self.send_header('Content-Length', str(len(b)))
                self.end_headers()
                self.wfile.write(b)
            elif path == '/api/scenario':
                self.send_json(public_scenario(st.sc))
            elif path == '/api/history':
                self.send_json(st.history())
            elif path == '/api/state':
                self.send_json(st.snapshot())
            elif path == '/events':
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream')
                self.send_header('Cache-Control', 'no-cache')
                self.send_header('Connection', 'keep-alive')
                self.end_headers()
                try:
                    while True:
                        self.wfile.write(('data: %s\n\n' % json.dumps(st.snapshot())).encode())
                        self.wfile.flush()
                        time.sleep(1.0 / PUSH_HZ)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
            else:
                self.send_error(404)
    return H


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scenario', help='scenario folder (with scenario.json)')
    ap.add_argument('--world', help='world SDF (survivors and spawns when there is no scenario)')
    ap.add_argument('--port', type=int, default=8090)
    ap.add_argument('--record', help='write the feed to this .jsonl file')
    ap.add_argument('--demo', action='store_true', help='no ROS: synthetic drones fly the planned lanes')
    ap.add_argument('--speed', type=float, default=1.0, help='demo speed-up factor')
    ap.add_argument('--stop-at-rtl', action='store_true', help='demo: stop the data when RTL is commanded')
    A = ap.parse_args()

    global STOP_AT_RTL
    STOP_AT_RTL = A.stop_at_rtl
    sc = load_scenario(A)
    st = State(sc)
    src = start_demo(st, A.speed) if A.demo else start_ros(st)
    if A.record:
        threading.Thread(target=recorder, args=(st, os.path.expanduser(A.record)), daemon=True).start()
    page = os.path.join(HERE, 'swarm_view.html')
    if not os.path.exists(page):
        raise SystemExit('swarm_view.html not found next to swarm_view.py')
    # rclpy.init() takes over SIGINT/SIGTERM and would leave this process (and its port) alive after pkill/Ctrl+C: take them back
    signal.signal(signal.SIGTERM, lambda *a: os._exit(0))
    signal.signal(signal.SIGINT, lambda *a: os._exit(0))
    try:
        srv = ThreadingHTTPServer(('0.0.0.0', A.port), make_handler(st, page))
    except OSError as e:
        raise SystemExit('swarm_view: port %d is already in use (%s).\n  Probably an earlier swarm_view; stop it with:  pkill -9 -f swarm_view.py\n  or pick another port with --port'
                         % (A.port, e.strerror))
    srv.daemon_threads = True
    print('swarm_view: %s | scenario %s | http://localhost:%d%s'
          % (src, sc['name'], A.port, (' | recording %s' % A.record) if A.record else ''), flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
