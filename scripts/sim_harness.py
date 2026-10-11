#!/usr/bin/env python3
"""Kinematic harness: runs the REAL Coordinator (gcs_core.py) against two simulated drones that obey the
same plan protocol as rescue_mission_v4.py, on the REAL lane planner and scenario generators.

It is a planning-level model: speeds and delivery time come from CFG (8.9 m/s, 40 s). It checks the
coordinator's logic (barrier, balanced allocation, kits and reloads, failover, no duplicate deliveries)
and gives planning-level mission times. It does NOT replace the Gazebo run: no physics, no camera.

  python3 sim_harness.py                       # 20 random maps, coordinated vs independent
  python3 sim_harness.py --kill uav2@150       # kill uav2 150 s after start on every map
"""
import argparse
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L
import make_area
import place_humans
import gcs_core as G
import scn

FRAME_HZ = 15.0
DT = 0.5


SCN_DEFAULT = dict(n=10, layout='uniform', area_ha=10.0, min_spacing=10.0, edge_margin=3.0, irregularity=0.8,
                   stretch=1.3, offset=0.0, bearing=0.0, max_extent=400.0, home_clear=20.0)


def make_scenario(seed, n=10, layout='uniform', area_ha=10.0, min_spacing=10.0, **kw):
    """Same generators and seeds as make_area.py / place_humans.py. The launch grid is centred on the origin;
    --offset/--bearing move the AREA away from it. Returns polygon, survivors, launch positions."""
    p = dict(SCN_DEFAULT, n=n, layout=layout, area_ha=area_ha, min_spacing=min_spacing, **kw)
    poly, _, _ = make_area.generate(seed, p['area_ha'] * 1e4, p['irregularity'], p['stretch'], 0, p['offset'],
                                    p['bearing'], p['max_extent'], 0.45)
    spawns = L.random_launch(seed)
    rng = random.Random('humans-%d' % seed)
    humans = place_humans.place(poly, p['n'], rng, p['min_spacing'], p['edge_margin'], p['home_clear'], spawns, p['layout'])
    return poly, humans, spawns


class SimDrone:
    def __init__(self, name, origin, alt, cfg, humans, rng, kill_at=None, phantoms=None, verify=True, dalt=None, delay=0.0):
        self.name, self.origin, self.alt, self.cfg = name, tuple(origin), alt, cfg
        self.dalt = dalt if dalt is not None else alt            # altitude flown between deliveries (survey altitude is self.alt)
        self.cur_alt = alt                                       # altitude of the lane being flown (a lane carries its planned altitude)
        self.phantoms, self.verify, self.rejects = list(phantoms or []), verify, 0
        self.auto, self.reflex, self.resume = bool(cfg.get('interleave', False)), [], None
        self.truth = [(h['x'], h['y']) for h in humans]
        self.rng = rng
        self.pos = tuple(origin)
        self.t = 0.0
        self.kits = cfg['kits']
        self.plan, self.seq_seen = None, -1
        self.flown, self.done_gids = set(), set()
        self.act = None
        self.hold_sent = None
        self.dead = False
        self.kill_at = kill_at
        self.found = {}                  # truth index -> (x, y) estimate
        self.local_id = {}               # truth index -> stable local id (issued in order of discovery)
        self.events = []
        self.releases = []               # (t, gid, x, y)
        self.dist = 0.0
        self.reloads = 0
        self.state = 'takeoff'
        self.act = dict(kind='takeoff', t_end=cfg['takeoff_s'] + delay, a=self.pos, b=self.pos, t_start=0.0)      # delay = staggered start
        self.t_takeoff_done = None
        self.t_first_lane = None

    def ev(self, **kw):
        self.events.append(kw)

    @property
    def z(self):
        """Height above launch, m (conservative: a delivery is counted at its LOWEST altitude)."""
        a = self.act
        if self.dead and a is None:
            return self.alt
        if a is None:
            return self.alt
        k = a['kind']
        if k == 'takeoff':
            return self.alt * min(1.0, (self.t - a['t_start']) / max(a['t_end'] - a['t_start'], 1e-6))
        if k in ('serve', 'reject'):
            return min(self.cfg['drop_alt'], self.cfg['refine_alt']) if k == 'serve' else self.cfg['refine_alt']
        if k == 'reloading':
            return 0.0
        if k in ('to_target', 'to_home', 'rtl'):
            return self.dalt
        return self.cur_alt

    # --- activity helpers --------------------------------------------------------------------
    def start(self, kind, a, b, dur, **kw):
        self.act = dict(kind=kind, a=a, b=b, t_start=self.t, t_end=self.t + max(dur, 1e-6), **kw)

    def move(self, kind, b, **kw):
        d = math.dist(self.pos, b)
        self.start(kind, self.pos, b, d / self.cfg['cruise_ms'], **kw)

    def step(self, t):
        """Advance to time t. Returns nothing; events are appended to self.events."""
        if self.dead:
            return
        if self.kill_at is not None and t >= self.kill_at:
            self.dead = True
            return
        a = self.act
        if a and a['kind'] in ('fly', 'transit') and self.plan and a['lane']['id'] not in {l['id'] for l in self.plan['survey']}:
            self.act, self.resume = None, None                     # the GCS took this lane out of the plan: stop flying it
            self.t = t
            self._decide()
            return
        if a:
            f = min(1.0, (t - a['t_start']) / (a['t_end'] - a['t_start']))
            new = (a['a'][0] + (a['b'][0] - a['a'][0]) * f, a['a'][1] + (a['b'][1] - a['a'][1]) * f)
            self.dist += math.dist(self.pos, new)
            self.pos = new
            if a['kind'] == 'fly':
                self._look()
                if self.reflex and a['kind'] == 'fly':
                    i = self.reflex.pop(0)
                    e = self.found[i]
                    self.resume = a
                    detour = 2.0 * math.dist(self.pos, e) / self.cfg['cruise_ms']          # out to the survivor and back to the lane
                    self.start('auto', self.pos, self.pos, G.deliver_time(self.cur_alt, self.cfg) + detour, item=dict(x=e[0], y=e[1], gid=None))
                    return
            if t >= a['t_end']:
                self.t = t
                self._finish(a)
        if self.act is None:
            self.t = t
            self._decide()

    # --- perception (stand-in for the camera + ai_node: usable footprint, 3 sightings) ------------
    def _look(self):
        hx, hy = L.footprint_half(self.cur_alt)
        for i, (x, y) in enumerate(self.truth):
            if abs(x - self.pos[0]) <= hx and abs(y - self.pos[1]) <= hy:
                self.sight[i] = self.sight.get(i, 0) + FRAME_HZ * DT
                if self.sight[i] >= 3 and i not in self.found:
                    self.found[i] = (x + self.rng.gauss(0, 0.3), y + self.rng.gauss(0, 0.3))
                    self.local_id[i] = len(self.local_id) + 1
                    if self.auto and self.kits - len(self.reflex) - (1 if self.act and self.act['kind'] == 'auto' else 0) > self.plan.get('reflex_reserve', self.cfg.get('reflex_reserve', 0)) and (self.cfg.get('reflex_cap') is None or len(self.releases) + len(self.reflex) + (1 if self.act and self.act['kind'] == 'auto' else 0) < self.cfg['reflex_cap']) and self.act and \
                            self.act['kind'] in ('fly', 'auto') and self.plan and \
                            any(a <= self.found[i][1] <= b for a, b in self.plan.get('auto_zone', [])):
                        self.reflex.append(i)
                        self.ev(type='auto_serve', x=self.found[i][0], y=self.found[i][1])       # claim it NOW, deliver in turn

    sight = None

    def targets_local(self):
        real = [dict(id=self.local_id[i], x=e[0] - self.origin[0], y=e[1] - self.origin[1], n=10)
                for i, e in sorted(self.found.items(), key=lambda kv: self.local_id[kv[0]])]
        # false detections (e.g. the other drone's red parts seen from above): confirmed by the detector, nothing there
        fake = [dict(id=1000 + k, x=p[0] - self.origin[0], y=p[1] - self.origin[1], n=10) for k, p in enumerate(self.phantoms)]
        return real + fake

    # --- the v4 loop: actions are atomic; the plan is re-read between them -----------------------------
    def _finish(self, a):
        k = a['kind']
        self.act = None
        if k == 'takeoff':
            self.t_takeoff_done = self.t
            self.ev(type='takeoff')
        elif k == 'transit':
            if self.t_first_lane is None:
                self.t_first_lane = self.t
            self.move('fly', (a['lane']['x1'], a['lane']['y']), lane=a['lane'])
        elif k == 'fly':
            self.flown.add(a['lane']['id'])
            self.ev(type='lane_done', id=a['lane']['id'])
        elif k == 'to_target':
            it = a['item']
            real = any(math.dist((it['x'], it['y']), t) < 3.0 for t in self.truth)
            if real or not self.verify:
                self.start('serve', self.pos, self.pos, G.deliver_time(self.dalt, self.cfg), item=it)
            else:                                           # look from the refine altitude, find nothing, refuse
                self.start('reject', self.pos, self.pos, G.reject_time(self.dalt, self.cfg), item=it)
        elif k == 'auto':
            it = a['item']
            self.kits -= 1
            self.releases.append((self.t, None, it['x'], it['y'], self.name))               # released over the survivor
            self.ev(type='release', x=it['x'], y=it['y'])
            r = self.resume
            if self.reflex:                                           # more claimed targets waiting: serve them before resuming the lane
                i = self.reflex.pop(0)
                e = self.found[i]
                detour = 2.0 * math.dist(self.pos, e) / self.cfg['cruise_ms']
                self.start('auto', self.pos, self.pos, G.deliver_time(self.cur_alt, self.cfg) + detour, item=dict(x=e[0], y=e[1], gid=None))
                return
            self.resume = None
            if self.plan and r['lane']['id'] not in {l['id'] for l in self.plan['survey']}:
                return                                                # lane withdrawn while we were delivering
            self.start('fly', self.pos, r['b'], math.dist(self.pos, r['b']) / self.cfg['cruise_ms'], lane=r['lane'])
        elif k == 'reject':
            self.done_gids.add(a['item']['gid'])
            self.rejects += 1
            self.ev(type='rejected', gid=a['item']['gid'], why='nothing confirmed')
        elif k == 'serve':
            it = a['item']
            self.done_gids.add(it['gid'])
            self.kits -= 1
            self.releases.append((self.t, it['gid'], self.pos[0], self.pos[1], self.name))
            self.ev(type='release', gid=it['gid'])
        elif k == 'to_home':
            self.start('reloading', self.pos, self.pos, self.cfg['land_s'] + self.cfg['reload_s'] + self.cfg['takeoff_s'])
        elif k == 'reloading':
            self.kits, self.reloads = self.cfg['kits'], self.reloads + 1
            self.ev(type='reload')
        elif k == 'rtl':
            self.state = 'done'

    def next_item(self, p):
        for q in p['queue']:
            if q['type'] == 'deliver' and q['gid'] in self.done_gids:
                continue
            if q['type'] == 'reload' and self.kits > 0:           # only reload when the kits are really out
                continue
            return q
        return None

    def _decide(self):
        """Same loop as rescue_mission_v4.py: the plan's lanes first, then its delivery queue, then 'idle'."""
        if self.sight is None:
            self.sight = {}
        p = self.plan
        if p is None or self.state == 'done':
            return
        self.seq_seen = p['seq']
        if p['mode'] == 'final':
            self.move('rtl', self.origin)
            return
        nxt = next((l for l in p['survey'] if l['id'] not in self.flown), None)
        if nxt:
            self.cur_alt = nxt.get('alt', self.alt)
            self.ev(type='lane', id=nxt['id'])
            self.move('transit', (nxt['x0'], nxt['y']), lane=nxt)
            return
        q = self.next_item(p)
        if q is not None and q['type'] == 'deliver' and self.kits <= 0:
            q = dict(type='reload')                                # interlock: never fly out without a kit
        if q is not None:
            if q['type'] == 'reload':
                self.move('to_home', self.origin)
            else:
                self.ev(type='serve', gid=q['gid'])                       # announced when the drone sets off, like the real mission
                self.move('to_target', (q['x'], q['y']), item=q)
            return
        if self.hold_sent != p['seq']:
            self.hold_sent = p['seq']
            self.ev(type='idle', seq=p['seq'])


class Independent:
    """Baseline = rescue_mission_v3 behaviour: each drone delivers what IT found, nearest first, no kit limit."""

    def __init__(self, drones, legs, cfg):
        self.d = drones
        self.cfg = cfg
        self.out = {}
        self.targets = {}
        self.seq = 0
        self.phase = 'survey'
        for n in drones:
            self.seq += 1
            self.out[n] = dict(seq=self.seq, mode='survey', reload_s=0, queue=[],
                               survey=[dict(id='%s-%d' % (n, i + 1), x0=a, x1=b, y=y) for i, (a, b, y) in enumerate(legs[n])])
        self.done = set()
        self.pos = {n: tuple(drones[n]['origin']) for n in drones}
        self.queued = set()

    def on_targets(self, n, t, now):
        o = self.d[n]['origin']
        self.targets[n] = [(x['x'] + o[0], x['y'] + o[1]) for x in t]

    def on_pose(self, n, x, y, now):
        o = self.d[n]['origin']
        self.pos[n] = (x + o[0], y + o[1])

    def on_status(self, *a): pass

    def on_event(self, n, ev, now):
        if ev['type'] == 'idle' and n not in self.queued:
            self.queued.add(n)
            todo, pos, q = list(self.targets.get(n, [])), self.pos[n], []
            while todo:
                t = min(todo, key=lambda t: math.dist(pos, t))
                todo.remove(t)
                q.append(dict(type='deliver', gid='%s-%d' % (n, len(q) + 1), x=t[0], y=t[1]))
                pos = t
            self.seq += 1
            self.out[n] = dict(seq=self.seq, mode='deliver', reload_s=0, queue=q, survey=[])
        elif ev['type'] == 'idle':
            self.done.add(n)

    def tick(self, now):
        if len(self.done) == len(self.d) and self.phase != 'done':
            self.phase = 'done'
            for n in self.d:
                self.seq += 1
                self.out[n] = dict(seq=self.seq, mode='final', reload_s=0, queue=[], survey=[])
        o, self.out = self.out, {}
        return o

    take_plans = tick


def run_spec(spec, coordinated=True, kill=None, cfg=None, max_t=3000.0, alts=(20.0, 25.0), lane_m=L.LANE_M, phantoms=None, verify=True, planner='blocks', dalts=None, stagger=5.0):
    """Fly one scenario built from the three axes (spec = scn.build keywords, e.g. dict(shape=3, launch=7, people=2))."""
    r = scn.build(**spec)
    return _simulate(r['poly'], r['humans'], r['spawns'], r['meta'], coordinated, kill, cfg, max_t, alts, lane_m, phantoms, verify, planner, dalts, stagger)


def run(seed, n=10, layout='uniform', coordinated=True, kill=None, cfg=None, max_t=3000.0, scn=None):
    """Legacy entry (launch grid at the origin, area offset by make_area). Kept for the old experiments."""
    scn = dict(scn or {})
    scn.setdefault('n', n)
    scn.setdefault('layout', layout)
    poly, humans, spawns = make_scenario(seed, **scn)
    return _simulate(poly, humans, spawns, dict(seed=seed), coordinated, kill, cfg, max_t, (20.0, 25.0), L.LANE_M)


def _simulate(poly, humans, spawns, meta, coordinated, kill, cfg, max_t, alts, lane_m, phantoms=None, verify=True, planner='legacy', dalts=None, stagger=0.0):
    cfg = dict(G.CFG, **(cfg or {}))
    starts = [spawns['uav1'], spawns['uav2']]
    legs = G.make_initial_legs(poly, starts, lane_m, planner=planner, alts=list(alts), v=cfg['cruise_ms'], survivors=cfg.get('survivors', None), dalts=list(dalts or alts))
    dalts = dalts or alts
    info = {'uav1': dict(origin=starts[0], alt=alts[0], dalt=dalts[0]), 'uav2': dict(origin=starts[1], alt=alts[1], dalt=dalts[1])}
    rng = random.Random(str(meta.get('spec', meta.get('seed'))))
    kill = kill or {}
    phantoms = phantoms or {}
    drones = {u: SimDrone(u, info[u]['origin'], info[u]['alt'], cfg, humans, rng, kill.get(u), phantoms.get(u), verify, info[u]['dalt'], stagger if u == 'uav2' else 0.0) for u in info}
    coord = G.Coordinator(info, legs, cfg) if coordinated else Independent(info, legs, cfg)
    t, next_tick = 0.0, 0.0
    last_release = 0.0
    survey_end = 0.0
    barrier_t = None
    min_sep = (1e9, 0.0, 1e9)      # (3D distance, time, horizontal distance at that moment)
    while t < max_t:
        t += DT
        for u, d in drones.items():
            if not d.dead:
                d.step(t)
            if d.dead:
                continue
            coord.on_pose(u, d.pos[0] - d.origin[0], d.pos[1] - d.origin[1], t)
            coord.on_targets(u, d.targets_local(), t)
            coord.on_status(u, dict(kits=d.kits), t)
            while d.events:
                ev = d.events.pop(0)
                if ev['type'] == 'release':
                    last_release = t
                if ev['type'] == 'lane_done':
                    survey_end = t
                coord.on_event(u, ev, t)
        d1, d2 = drones["uav1"], drones["uav2"]
        if d1.z >= 10.0 and d2.z >= 10.0:                      # both airborne (launch and landing are in one 12 ft square by design)
            hz = math.dist(d1.pos, d2.pos); d3 = math.hypot(hz, d1.z - d2.z)
            if d3 < min_sep[0]:
                min_sep = (d3, t, hz)
        if t >= next_tick:
            next_tick = t + 1.0
            for u, p in coord.tick(t).items():
                drones[u].plan = p
            if barrier_t is None and getattr(coord, 'phase', '') in ('deliver',):
                barrier_t = t
        if getattr(coord, 'phase', '') in ('done', 'abort') or all(d.state == 'done' or d.dead for d in drones.values()):
            break
    rel = [r for d in drones.values() for r in d.releases]
    got = {}
    for (tt, gid, x, y, u) in rel:
        j = min(range(len(humans)), key=lambda j: math.dist((x, y), (humans[j]['x'], humans[j]['y'])))
        if math.dist((x, y), (humans[j]['x'], humans[j]['y'])) < 1.5:
            got.setdefault(j, []).append(u)
    found = len({i for d in drones.values() for i in d.found})
    to_nobody = len(rel) - sum(len(v) for v in got.values())
    live = [d for d in drones.values() if d.t_first_lane is not None and d.t_takeoff_done is not None]
    transit = sum(d.t_first_lane - d.t_takeoff_done for d in live) / len(live) if live else 0.0
    return dict(seed=meta.get('seed'), meta=meta, layout=meta.get('layout'), n=len(humans), found=found, delivered=len(got),
                dup=sum(1 for v in got.values() if len(v) > 1), mission_s=last_release,
                barrier_s=barrier_t if barrier_t is not None else survey_end, survey_end_s=survey_end, transit_in_s=transit, per_drone={u: len(d.releases) for u, d in drones.items()},
                found_idx=sorted({i for d in drones.values() for i in d.found}), flown={u: sorted(d.flown) for u, d in drones.items()},
                last_release={u: max([r[0] for r in d.releases], default=0.0) for u, d in drones.items()},
                lanes_done={u: len(d.flown) for u, d in drones.items()},
                to_nobody=to_nobody, rejects=sum(d.rejects for d in drones.values()), kits_used=len(rel),
                reloads=sum(d.reloads for d in drones.values()), dead=[u for u, d in drones.items() if d.dead],
                min_sep_m=min_sep[0], min_sep_t=min_sep[1], launch=spawns, poly=poly, humans=humans, legs=legs,
                log=getattr(coord, 'log', []), end=t)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=20)
    ap.add_argument('--n', type=int, default=10)
    ap.add_argument('--layout', default='uniform')
    ap.add_argument('--kill', default=None, help='e.g. uav2@150 (seconds after start)')
    ap.add_argument('--reload-s', type=float, default=None)
    A = ap.parse_args()
    kill = None
    if A.kill:
        u, s = A.kill.split('@')
        kill = {u: float(s)}
    cfg = {'reload_s': A.reload_s} if A.reload_s is not None else None
    print('%-5s %-10s | %-34s | %-34s' % ('seed', 'layout', 'independent (v3 behaviour)', 'coordinated (GCS)'))
    tot = {'ind': [], 'co': []}
    for s in range(1, A.seeds + 1):
        a = run(s, A.n, A.layout, False, kill, cfg)
        b = run(s, A.n, A.layout, True, kill, cfg)
        f = lambda r: '%4.1f min  found %2d/%2d  deliv %2d dup %d  split %s' % (r['mission_s'] / 60, r['found'], r['n'], r['delivered'], r['dup'], '/'.join(str(v) for v in r['per_drone'].values()))
        print('%-5d %-10s | %-34s | %s  reload %d' % (s, A.layout, f(a), f(b), b['reloads']))
        tot['ind'].append(a['mission_s'] / 60)
        tot['co'].append(b['mission_s'] / 60)
    m = lambda v: sum(v) / len(v)
    print('mean mission time: independent %.2f min | coordinated %.2f min' % (m(tot['ind']), m(tot['co'])))


if __name__ == '__main__':
    main()
