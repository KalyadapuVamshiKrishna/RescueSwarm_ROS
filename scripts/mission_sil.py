#!/usr/bin/env python3
"""Software-in-the-loop test: runs the REAL rescue_mission_v4.py for both drones and the REAL gcs_core.Coordinator, in virtual time,
against a simple flight-controller model and a fake ai_node. No ROS, no Gazebo needed (ROS is replaced by ros_stubs/).

  python3 mission_sil.py                                  # one scenario
  python3 mission_sil.py --spec shape=3,launch=7,people=2 --cruise 10 --phantom
  python3 mission_sil.py --kits 3                         # force reloads

What is real: the mission programs (lane carrot, reflex, verification, reload, plan handling), the coordinator (fusion, allocation,
lane stealing, claims, zones, failover), the lane planner. What is modelled: the aircraft (speed-limited point mass: horizontal speed
--cruise, 2 m/s vertical, no acceleration lag), the detector (3 sightings inside the usable camera footprint, noise ~1.5% of height,
tracks republished at 1 Hz like ai_node), messaging (instant). So it checks the LOGIC and the PROTOCOL end to end, not flight dynamics.
"""
import argparse
import importlib.util
import json
import math
import os
import random
import sys
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, 'ros_stubs'))
for _m in [m for m in sys.modules if m.split('.')[0] in ('rclpy', 'geometry_msgs', 'std_msgs', 'mavros_msgs')]:
    del sys.modules[_m]
sys.path.remove(os.path.join(HERE, 'ros_stubs'))
sys.path.insert(0, os.path.join(HERE, 'ros_stubs'))

import time as _time
import swarm_lib as L
import gcs_core as G
import scn
import rclpy
import rclpy.node
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State

DT = 0.05


class Sched:
    """Lockstep virtual time: threads block in spin_once; the main loop advances time when every live thread is waiting."""

    def __init__(self):
        self.cv = threading.Condition()
        self.t = 0.0
        self.waiting = {}
        self.stop = False

    def wait(self, dt):
        with self.cv:
            tid = threading.get_ident()
            wake = self.t + max(dt, 1e-3)
            self.waiting[tid] = wake
            self.cv.notify_all()
            while self.t < wake and not self.stop:
                self.cv.wait()
            self.waiting.pop(tid, None)

    def run(self, threads, max_t, step):
        with self.cv:
            while self.t < max_t and any(th.is_alive() for th in threads):
                while not all((th.ident in self.waiting) or not th.is_alive() for th in threads):
                    self.cv.wait(timeout=0.02)
                self.t = round(self.t + DT, 6)
                step(DT)
                self.cv.notify_all()
                self.cv.wait(timeout=0.0005)
            self.stop = True
            self.cv.notify_all()


class FCU:
    def __init__(self, home, cruise, vz=2.0):
        self.x = self.y = self.z = 0.0
        self.home, self.cruise, self.vz = home, cruise, vz
        self.armed, self.mode, self.sp, self.sp_t = False, 'STABILIZE', None, -99.0
        self.dist = 0.0

    def step(self, dt, t):
        if not self.armed:
            return
        tgt = None
        if self.mode == 'LAND':
            tgt = (self.x, self.y, 0.0)
        elif self.mode == 'RTL':
            tgt = (0.0, 0.0, max(self.z, 10.0)) if math.hypot(self.x, self.y) > 1.0 else (0.0, 0.0, 0.0)
        elif self.sp is not None:
            tgt = self.sp
        if tgt is None:
            return
        hx, hy = tgt[0] - self.x, tgt[1] - self.y
        h = math.hypot(hx, hy)
        step = min(h, self.cruise * dt)
        if h > 1e-9:
            self.x += hx / h * step
            self.y += hy / h * step
            self.dist += step
        dz = tgt[2] - self.z
        self.z += max(-self.vz * dt, min(self.vz * dt, dz))
        if self.mode in ('LAND', 'RTL') and self.z <= 0.05 and math.hypot(self.x, self.y) <= 1.0 + 1e-9:
            self.z, self.armed = 0.0, False


class AI:
    """Stand-in for ai_node: 3 sightings inside the usable footprint confirm a track; the track keeps counting sightings while the
    drone looks; tracks are republished once a second. Optional phantoms are tracks that were 'confirmed' but have no survivor."""

    def __init__(self, humans, rng, phantoms=()):
        self.truth = [(h['x'], h['y']) for h in humans]
        self.rng = rng
        self.tr = {}                     # truth index -> dict(id, n, sw, sx, sy)
        self.next_id = 1
        self.fake = []
        for p in phantoms:
            self.fake.append(dict(id=1000 + len(self.fake), n=10, x=p[0], y=p[1], world=True))

    def step(self, dt, fcu, home):
        if not fcu.armed or fcu.z < 2.0:
            return
        hx, hy = L.footprint_half(fcu.z)
        wx, wy = fcu.x + home[0], fcu.y + home[1]
        for i, (x, y) in enumerate(self.truth):
            if math.hypot(x - wx, y - wy) < 8.0 and False:
                continue
            if abs(x - wx) <= hx and abs(y - wy) <= hy:
                t = self.tr.get(i)
                if t is None:
                    t = self.tr[i] = dict(id=self.next_id, n=0.0, sw=0.0, sx=0.0, sy=0.0)
                    self.next_id += 1
                frames = dt * 15.0
                sig = 0.015 * fcu.z
                w = (1.0 / max(fcu.z, 1.0) ** 2) * frames
                t['n'] += frames
                t['sw'] += w
                t['sx'] += w * (x + self.rng.gauss(0, sig))
                t['sy'] += w * (y + self.rng.gauss(0, sig))

    def publish(self, home):
        out = []
        for t in self.tr.values():
            if t['n'] >= 3:
                out.append(dict(id=t['id'], x=round(t['sx'] / t['sw'] - home[0], 2), y=round(t['sy'] / t['sw'] - home[1], 2), n=round(t['n'])))
        for f in self.fake:
            out.append(dict(id=f['id'], x=round(f['x'] - home[0], 2), y=round(f['y'] - home[1], 2), n=f['n']))
        return out


class World:
    def __init__(self, humans, spawns, cruise, phantoms=None, rng=None):
        self.s = Sched()
        self.rng = rng or random.Random(1)
        self.homes = {u: tuple(spawns[u]) for u in ('uav1', 'uav2')}
        self.fcu = {u: FCU(self.homes[u], cruise) for u in self.homes}
        self.ai = {u: AI(humans, self.rng, (phantoms or {}).get(u, ())) for u in self.homes}
        self.nodes = {}
        self.lock = threading.Lock()
        self.coord = None
        self.events = []
        self.min_sep = 1e9
        self.dead = set()
        self.rtl_sent = set()
        self.drops = {u: [] for u in self.homes}
        self.released = []
        self.last_targets = {u: -9.0 for u in self.homes}
        self.last_pose = {u: -9.0 for u in self.homes}
        self.last_tick = -9.0
        self.last_state = -9.0

    # ---- ROS stub hooks -----------------------------------------------------------------------------
    def register(self, node):
        for u in self.homes:
            if ('rescue_mission_' + u) == node.node_name:
                self.nodes[u] = node

    def uav_of(self, topic):
        return topic.split('/')[1]

    def on_publish(self, node, topic, msg):
        u = self.uav_of(topic)
        with self.lock:
            if topic.endswith('/setpoint_position/local'):
                p = msg.pose.position
                self.fcu[u].sp, self.fcu[u].sp_t = (p.x, p.y, p.z), self.s.t
            elif topic.endswith('/mission/status') and self.coord:
                self.coord.on_status(u, json.loads(msg.data), self.s.t)
            elif topic.endswith('/mission/events'):
                ev = json.loads(msg.data)
                self.events.append((self.s.t, u, ev))
                if self.coord:
                    self.coord.on_event(u, ev, self.s.t)
                if ev.get('type') == 'release':
                    self.released.append((self.s.t, u, ev))

    def on_service(self, node, topic, req):
        u = self.uav_of(topic)
        f = self.fcu[u]

        class R:
            success = True
        with self.lock:
            if topic.endswith('/set_mode'):
                f.mode = req.custom_mode
                if f.mode == 'GUIDED':
                    f.sp = None
            elif topic.endswith('/cmd/arming'):
                f.armed = bool(req.value) and f.mode == 'GUIDED' or (not req.value and False)
                R.success = f.armed
            elif topic.endswith('/cmd/takeoff'):
                f.sp = (f.x, f.y, float(req.altitude))
        return R

    # ---- one physics step ---------------------------------------------------------------------------------------
    def step(self, dt):
        t = self.s.t
        for u in self.homes:
            self.fcu[u].step(dt, t)
            self.ai[u].step(dt, self.fcu[u], self.homes[u])
        a, b = self.fcu['uav1'], self.fcu['uav2']
        if a.z > 3 and b.z > 3:
            ha, hb = self.homes['uav1'], self.homes['uav2']
            self.min_sep = min(self.min_sep, math.sqrt((a.x + ha[0] - b.x - hb[0]) ** 2 + (a.y + ha[1] - b.y - hb[1]) ** 2 + (a.z - b.z) ** 2))
        for u, node in self.nodes.items():
            f = self.fcu[u]
            if u in self.dead:
                if t - self.last_pose[u] >= 0.05 - 1e-9 and self.coord:        # the flight controller and MAVROS still report
                    self.last_pose[u] = t
                    self.coord.on_pose(u, f.x, f.y, t)
                continue
            if t - self.last_pose[u] >= 0.05 - 1e-9:
                self.last_pose[u] = t
                m = PoseStamped()
                m.pose.position.x, m.pose.position.y, m.pose.position.z = f.x, f.y, f.z
                if 'pose' in node.subs:
                    node.subs['pose'](m)
                cb = node.subs.get('/%s/mavros/local_position/pose' % u)
                if cb:
                    cb(m)
                if self.coord:
                    self.coord.on_pose(u, f.x, f.y, t)
            if t - self.last_state >= 0.5:
                st = State()
                st.connected, st.armed, st.mode = True, f.armed, f.mode
                cb = node.subs.get('/%s/mavros/state' % u)
                if cb:
                    cb(st)
            if t - self.last_targets[u] >= 1.0 - 1e-9:
                self.last_targets[u] = t
                tg = self.ai[u].publish(self.homes[u])
                cb = node.subs.get('/%s/ai/targets' % u)
                if cb:
                    cb(String(data=json.dumps(tg)))
                if self.coord:
                    self.coord.on_targets(u, tg, t)
            if u in self.dead:
                continue
            for tm in node.timers:
                if t >= tm[2]:
                    tm[2] = t + tm[0]
                    tm[1]()
        if t - self.last_state >= 0.5:
            self.last_state = t
        if self.coord and t - self.last_tick >= 1.0 - 1e-9:
            self.last_tick = t
            self.publish(self.coord.tick(t))
            for u in getattr(self.coord, 'kill_cmds', []):                 # the GCS asked for RTL on a drone it declared dead
                if u not in self.rtl_sent:
                    self.rtl_sent.add(u)
                    self.fcu[u].mode = 'RTL'

    def publish(self, plans):
        for u, p in plans.items():
            node = self.nodes.get(u)
            if node and ('/%s/gcs/plan' % u) in node.subs:
                node.subs['/%s/gcs/plan' % u](String(data=json.dumps(p)))


def load_mission(u, home, alt, extra=()):
    """Import rescue_mission_v4.py as a separate module for each drone (it reads its settings from argv at import)."""
    argv = ['rescue_mission_v4.py', '--ns', '/' + u, '--origin', str(home[0]), str(home[1]), '--alt', str(alt)] + list(extra)
    old = sys.argv
    sys.argv = argv
    try:
        spec = importlib.util.spec_from_file_location('mission_' + u, os.path.join(HERE, 'rescue_mission_v4.py'))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    finally:
        sys.argv = old
    mod.DROPS_CSV = os.path.join('/tmp', 'sil_deliveries_%s.csv' % u)
    return mod


def run(spec, cruise=8.9, alts=(20.0, 25.0), dalts=None, cfg=None, phantom=False, kits=None, mission_args=(), max_t=900.0, quiet=True,
        kill=None, planner='blocks', stagger=5.0, phantom_pos=None):
    """Fly one scenario with the real mission code. Returns a result dict."""
    r = scn.build(**spec)
    poly, humans, spawns = r['poly'], r['humans'], r['spawns']
    cfg = dict(G.CFG, cruise_ms=cruise, **(cfg or {}))
    starts = [spawns['uav1'], spawns['uav2']]
    legs = G.make_initial_legs(poly, starts, planner=planner, alts=list(alts), v=cruise)
    dalts = dalts or alts
    info = {u: dict(origin=starts[i], alt=alts[i], dalt=dalts[i]) for i, u in enumerate(('uav1', 'uav2'))}
    ph = {'uav2': [(spawns['uav1'][0] + 12.0, spawns['uav1'][1] + 9.0)]} if phantom else None
    if phantom_pos:
        ph = {'uav2': list(phantom_pos)}
    # a phantom is a false track reported by uav2 about 15 m from the launch point
    world = World(humans, spawns, cruise, ph, random.Random(str(r['meta']['spec'])))
    world.coord = G.Coordinator(info, legs, cfg)
    rclpy.node.Node.WORLD = world
    def spin(node, timeout):
        if node.node_name.replace('rescue_mission_', '') in world.dead:
            raise SystemExit              # the mission program of this drone has crashed
        world.s.wait(timeout)
    rclpy._spin = spin
    rclpy._ok = lambda: not world.s.stop
    rclpy.node._Log.quiet = quiet
    _time.time = lambda: world.s.t
    mods, threads, nodes = {}, [], {}
    for i, u in enumerate(('uav1', 'uav2')):
        mods[u] = load_mission(u, starts[i], dalts[i], list(mission_args) + (['--start-delay', str(stagger)] if (i == 1 and stagger) else []))
        if kits is not None:
            mods[u].KITS = kits
        nodes[u] = mods[u].Mission()
        nodes[u].st['kits'] = kits if kits is not None else mods[u].KITS
    world.publish(world.coord.take_plans())                    # initial plans (latched in the real system)

    def body(u):
        try:
            nodes[u].run()
        except SystemExit:
            pass
        except Exception as e:                                   # a crash in the mission code is a test failure, show it
            import traceback
            traceback.print_exc()
            world.events.append((world.s.t, u, dict(type='CRASH', why=repr(e))))
    for u in ('uav1', 'uav2'):
        th = threading.Thread(target=body, args=(u,), daemon=True)
        threads.append(th)
    def step(dt):
        world.step(dt)
        if kill:
            for u, tk in kill.items():
                if world.s.t >= tk and u not in world.dead:
                    world.dead.add(u)                        # companion-computer crash: mission program gone, FCU keeps its last setpoint
    for th in threads:
        th.start()
    world.s.run(threads, max_t, step)
    for th in threads:
        th.join(timeout=2.0)
    rel = [(t, u, ev) for t, u, ev in world.released]
    got = {}
    for t, u, ev in rel:
        j = min(range(len(humans)), key=lambda j: math.hypot(ev['x'] - humans[j]['x'], ev['y'] - humans[j]['y']))
        if math.hypot(ev['x'] - humans[j]['x'], ev['y'] - humans[j]['y']) < 1.5:
            got.setdefault(j, []).append(u)
    types = {}
    for _, u, ev in world.events:
        types[ev['type']] = types.get(ev['type'], 0) + 1
    return dict(spec=r['meta']['spec'], mission_s=max([t for t, _, _ in rel], default=0.0), end=world.s.t,
                delivered=len(got), dup=sum(1 for v in got.values() if len(v) > 1), kits_used=len(rel),
                to_nobody=len(rel) - sum(len(v) for v in got.values()),
                per_drone={u: sum(1 for _, x, _ in rel if x == u) for u in ('uav1', 'uav2')},
                events=types, crashed=[e for _, _, e in world.events if e['type'] == 'CRASH'], min_sep=world.min_sep,
                found=len({(u, i) for u in world.ai for i in world.ai[u].tr}), coord_log=world.coord.log,
                phase=world.coord.phase, world=world)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--spec', default='shape=3,launch=7,people=2')
    ap.add_argument('--cruise', type=float, default=8.9)
    ap.add_argument('--phantom', action='store_true', help='uav2 reports one false track near the launch point')
    ap.add_argument('--kits', type=int, default=None)
    ap.add_argument('--stagger', type=float, default=5.0, help='seconds the second drone waits before taking off')
    ap.add_argument('--verbose', action='store_true')
    A = ap.parse_args()
    r = run(scn.parse_spec(A.spec), cruise=A.cruise, phantom=A.phantom, kits=A.kits, quiet=not A.verbose, stagger=A.stagger)
    print('%s | mission %.1f min (ends %.0f s) | delivered %d/10, dup %d, kits used %d (to nobody %d) | per drone %s | phase %s | closest approach %.1f m'
          % (r['spec'], r['mission_s'] / 60, r['end'], r['delivered'], r['dup'], r['kits_used'], r['to_nobody'], r['per_drone'], r['phase'], r['min_sep']))
    print('events:', r['events'], '| crashes:', r['crashed'])


if __name__ == '__main__':
    main()
