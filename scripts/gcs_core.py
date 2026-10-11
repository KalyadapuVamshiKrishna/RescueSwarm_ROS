#!/usr/bin/env python3
"""RescueSwarm GCS coordinator - logic core. Pure Python (no ROS), so it can be unit-tested anywhere.

The GCS laptop owns the plan; the drones follow it (star topology, no drone-to-drone link):

  SURVEY   GCS gives each drone its survey lanes.  Drones report confirmed targets (ai_node).
  BARRIER  When every living drone has finished its lanes, nothing is delivered yet.
  DELIVER  GCS fuses all detections, then allocates deliveries to BOTH drones (balanced, kit-aware,
           with automatic reload trips).  New detections or a dead drone trigger a re-allocation.
  FINAL    Every target delivered (or nobody left alive): GCS tells the survivors to return to launch.

Failover: a drone silent for `dead_after_s` is declared dead.  Its unflown lanes go to the survivor
(the lane it was flying is flown again from just behind its last known position) and its undelivered
targets are re-allocated.  The GCS also commands RTL on the dead drone's flight controller.

Everything here is in WORLD coordinates (x east, y north, origin = simulator home).
Numbers marked [measured] come from the Rev 11 documentation; [placeholder] are not measured yet and
must be replaced from sim or flight data - they are all in CFG and can be overridden.
"""
import itertools
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L

CFG = dict(
    cruise_ms=L.CRUISE_MS,   # [measured] 8.9 m/s average over a 200 m leg (Phase 3 T6)
    refine_alt=15.0,         # re-observation altitude before a drop, m (v4 default; was 8 m)
    drop_alt=15.0,           # payload release altitude, m (was 5 m; the BOM winch lowers the kit from 10-15 m)
    deliver_fixed_s=10.5,    # [fitted to two measured runs] non-vertical part of a delivery cycle: holds (2 s + 5 s) + goto overheads
    vertical_ms=2.0,         # [fitted] effective vertical speed. 10.5 s + 0.5 s/m x vertical metres reproduces the measured
                             #   25.5 s (uav1, 20 m) and 30.5 s (uav2, 25 m) for the old 8 m / 5 m profile. EXTRAPOLATED to the new profile
    deliver_s=28.0,          # fallback when a drone has no altitude (mean of the two measurements)
    merge_m=4.0,             # same as ai_node's de-duplication radius
    kits=6,                  # BOM: 6 kits per drone
    reload_s=60.0,           # [placeholder] time on the ground to swap kits
    land_s=10.0,             # [placeholder] descent from search altitude
    takeoff_s=10.0,          # [placeholder] climb to search altitude (Rev 11 T3: 20 m in about 10 s)
    dead_after_s=10.0,       # [placeholder] silence before a drone is declared dead
    start_timeout_s=240.0,   # [placeholder] a drone that never reports within this is declared dead
    verify_s=5.0,            # [= the drone's 2 s look + up to 3 s extra look] time spent at the refine altitude before refusing a target
    planner='blocks',        # lane planner: 'blocks' = time-balanced, altitude-aware, trimmed ends; 'legacy' = the v3 planner
    foresight=None,          # [experiment, off] total survivors, to let the steal estimate foresee deliveries not yet found
    total_survivors=10,      # survivors in the area (the competition: always 10). Once that many are found the survey is stopped; None = never stop early
    flow='run',              # 'run' = no barrier: each drone flies its lanes then goes straight on to its delivery queue;
                             # 'barrier' = the old search-then-deliver flow (kept for comparison)
    interleave=True,         # a drone delivers at once to its own fresh detections inside the rows only it can see (plan 'auto_zone')
    zone_margin_m=3.0,       # [placeholder] exclusive rows stop this far inside the shared edge (altitude wobble widens the other camera's reach)
    claim_grace_s=2.5,       # [placeholder] a target inside its finder's own zone is not given to anyone else for this long, so the finder's claim can arrive
    density=False,           # [experiment] expected deliveries per drone from the density of survivors it has found so far
    steal_busy=False,        # [experiment] a BUSY drone may also take lanes when the other's predicted finish is later by steal_busy_margin_s
    steal_busy_margin_s=25.0,
    steal_front=False,       # [experiment] a stolen lane is flown before the receiver's own unflown lanes
    gate_reflex=False,       # [experiment] a drone's zone is withdrawn while the other drone is idle (new finds go to the GCS)
    reflex_reserve=1,        # a drone keeps this many kits out of immediate claims, so the GCS can place late finds (at most 5 claims with 6 kits)
    steal=True,              # an idle / lighter drone takes unstarted lanes from the busier one
    steal_margin_s=8.0,      # only move a lane if it improves the predicted finish by more than this
    stall_abort_s=90.0,      # [placeholder] ALL feeds stale this long = a GCS/sim-wide stall, not a drone loss: abort after this
    lane_overlap=2.0,        # re-fly this many along-track footprint half-widths behind a dead drone's last position
)


def _d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def deliver_time(alt, cfg=CFG):
    """Non-travel seconds of one delivery cycle for a drone surveying at `alt`: descend to the re-observation
    altitude, descend to the drop altitude, hold, climb back to `alt`. Vertical metres / vertical_ms + fixed holds."""
    if not alt:
        return cfg['deliver_s']
    vert = abs(alt - cfg['refine_alt']) + abs(cfg['refine_alt'] - cfg['drop_alt']) + abs(alt - cfg['drop_alt'])
    return cfg['deliver_fixed_s'] + vert / cfg['vertical_ms']


def reject_time(alt, cfg=CFG):
    """Seconds a drone spends on a target it refuses: go down to the refine altitude, look, climb back (travel not included)."""
    return 3.5 + cfg['verify_s'] + 2 * abs(alt - cfg['refine_alt']) / cfg['vertical_ms']


# ----------------------------------------------------------------------------- detection fusion
def sightings(t):
    """Weight of one ai_node target. The key name is not in the docs, so accept the likely ones."""
    for k in ('n', 'count', 'sightings', 'hits'):
        if k in t and t[k]:
            return float(t[k])
    return 1.0


class Fuse:
    """Merges the confirmed-target lists of all drones into one list of global targets (gid).

    Each (drone, local id) keeps its latest report; reports within `merge_m` of each other (single
    linkage) form one global target at their sighting-weighted mean. A global target keeps its gid
    and its delivery status across re-clustering; if tracks merge, 'delivered' wins, then 'rejected'."""

    RANK = {'open': 0, 'assigned': 1, 'claimed': 2, 'rejected': 3, 'delivered': 4}

    def __init__(self, merge_m=CFG['merge_m']):
        self.merge_m = merge_m
        self.members = {}        # (uav, local id) -> (x, y, n)  world coordinates
        self.member_gid = {}
        self.tracks = {}         # gid -> dict(gid, x, y, n, uavs, status, owner, by)
        self.next_gid = 1

    def update(self, uav, origin, targets, now=None):
        changed = False
        self.now = now
        for t in targets:
            v = (t['x'] + origin[0], t['y'] + origin[1], sightings(t))
            if self.members.get((uav, t['id'])) != v:
                self.members[(uav, t['id'])] = v
                changed = True
        if changed:
            self._recluster()
        return changed

    def _recluster(self):
        keys = list(self.members)
        parent = {k: k for k in keys}

        def find(k):
            while parent[k] != k:
                parent[k] = parent[parent[k]]
                k = parent[k]
            return k
        for a, b in itertools.combinations(keys, 2):
            if _d(self.members[a][:2], self.members[b][:2]) < self.merge_m:
                parent[find(a)] = find(b)
        groups = {}
        for k in keys:
            groups.setdefault(find(k), []).append(k)
        tracks, used, new_map = {}, set(), {}
        for g in sorted(groups.values(), key=lambda g: sorted(g)[0]):
            prev_gids = sorted({self.member_gid[k] for k in g if k in self.member_gid})
            gid = next((p for p in prev_gids if p not in used), None)
            if gid is None:
                gid, self.next_gid = self.next_gid, self.next_gid + 1
            used.add(gid)
            w = sum(self.members[k][2] for k in g)
            x = sum(self.members[k][0] * self.members[k][2] for k in g) / w
            y = sum(self.members[k][1] * self.members[k][2] for k in g) / w
            olds = [self.tracks[p] for p in prev_gids if p in self.tracks]
            best = max(olds, key=lambda o: self.RANK[o['status']]) if olds else None
            tracks[gid] = dict(gid=gid, x=x, y=y, n=w, uavs=sorted({k[0] for k in g}), first=(self.tracks[gid]['first'] if gid in self.tracks else getattr(self, 'now', None)),
                               status=best['status'] if best else 'open',
                               owner=best['owner'] if best else None, by=best['by'] if best else None)
            for k in g:
                new_map[k] = gid
        self.tracks, self.member_gid = tracks, new_map


# ----------------------------------------------------------------------------- delivery allocation
def schedule(drone, order, pts, cfg=CFG):
    """Time for `drone` to serve `order` (list of gids). drone: dict(pos, t0, kits, home).
    Inserts a reload trip (fly home, land, reload, take off) whenever the kits run out.
    Returns (finish_time_s, items) with items = [('deliver', gid) | ('reload', None)]."""
    t, pos, kits, items = drone['t0'], drone['pos'], drone['kits'], []
    v, ds = cfg['cruise_ms'], drone.get('deliver_s', cfg['deliver_s'])
    for g in order:
        if kits <= 0:
            t += _d(pos, drone['home']) / v + cfg['land_s'] + cfg['reload_s'] + cfg['takeoff_s']
            pos, kits = drone['home'], cfg['kits']
            items.append(('reload', None))
        t += _d(pos, pts[g]) / v + ds
        pos, kits = pts[g], kits - 1
        items.append(('deliver', g))
    return t, items


def _cost(routes, drones, pts, cfg):
    fins = [schedule(d, routes[d['name']], pts, cfg)[0] for d in drones if routes[d['name']]]
    return (max(fins), sum(fins)) if fins else (0.0, 0.0)


def allocate(targets, drones, cfg=CFG, tries=24, seed=0):
    """Balanced allocation: minimise the time the LAST drone finishes (then total flying time).
    targets: [{'gid','x','y'}]; drones: [{'name','pos','t0','kits','home'}].
    Returns ({name: [gid, ...]}, makespan_s). Greedy insertion from many random orders, then
    relocate / swap / 2-opt local search. Reloads are costed inside schedule()."""
    pts = {t['gid']: (t['x'], t['y']) for t in targets}
    gids = list(pts)
    names = [d['name'] for d in drones]
    if not gids or not drones:
        return {n: [] for n in names}, 0.0
    rng = random.Random(seed)
    best = None
    for _ in range(tries):
        order = gids[:]
        rng.shuffle(order)
        routes = {n: [] for n in names}
        for g in order:                                   # cheapest insertion by (makespan, total)
            cand = None
            for n in names:
                for p in range(len(routes[n]) + 1):
                    routes[n].insert(p, g)
                    c = _cost(routes, drones, pts, cfg)
                    routes[n].pop(p)
                    if cand is None or c < cand[0]:
                        cand = (c, n, p)
            routes[cand[1]].insert(cand[2], g)
        cur = _cost(routes, drones, pts, cfg)
        improved = True
        while improved:
            improved = False
            for src in names:                             # relocate
                for i in range(len(routes[src])):
                    g = routes[src].pop(i)
                    move = None
                    for dst in names:
                        for p in range(len(routes[dst]) + 1):
                            routes[dst].insert(p, g)
                            c = _cost(routes, drones, pts, cfg)
                            routes[dst].pop(p)
                            if c < cur and (move is None or c < move[0]):
                                move = (c, dst, p)
                    if move:
                        routes[move[1]].insert(move[2], g)
                        cur, improved = move[0], True
                        break
                    routes[src].insert(i, g)
                if improved:
                    break
            if improved:
                continue
            for a, b in itertools.combinations(names, 2):  # swap across drones
                for i, j in itertools.product(range(len(routes[a])), range(len(routes[b]))):
                    routes[a][i], routes[b][j] = routes[b][j], routes[a][i]
                    c = _cost(routes, drones, pts, cfg)
                    if c < cur:
                        cur, improved = c, True
                        break
                    routes[a][i], routes[b][j] = routes[b][j], routes[a][i]
                if improved:
                    break
            if improved:
                continue
            for n in names:                               # 2-opt inside a route
                r = routes[n]
                for i, j in itertools.combinations(range(len(r) + 1), 2):
                    r[i:j] = r[i:j][::-1]
                    c = _cost(routes, drones, pts, cfg)
                    if c < cur:
                        cur, improved = c, True
                        break
                    r[i:j] = r[i:j][::-1]
                if improved:
                    break
        if best is None or cur < best[0]:
            best = (cur, {n: r[:] for n, r in routes.items()})
    return best[1], best[0][0]


def allocate_exact(targets, drones, cfg=CFG):
    """Brute force optimum (tiny cases only, n <= 7). Used by the tests to measure the heuristic's gap."""
    pts = {t['gid']: (t['x'], t['y']) for t in targets}
    gids, names = list(pts), [d['name'] for d in drones]
    best = (float('inf'), float('inf')), None
    for assign in itertools.product(range(len(names)), repeat=len(gids)):
        groups = [[g for g, a in zip(gids, assign) if a == k] for k in range(len(names))]
        for perms in itertools.product(*[itertools.permutations(g) for g in groups]):
            routes = {n: list(p) for n, p in zip(names, perms)}
            c = _cost(routes, drones, pts, cfg)
            if c < best[0]:
                best = (c, routes)
    return best[1], best[0][0]


# ----------------------------------------------------------------------------- survey geometry
def partial_lane(leg, last_xy, alt, cfg=CFG):
    """Unflown part of a lane after a drone died at last_xy. leg = (x0, x1, y).
    Re-flies from `lane_overlap` along-track footprint half-widths behind the last position,
    so a survivor that was half-seen is not lost. A drone that was not on the lane re-flies all of it."""
    x0, x1, y = leg
    if last_xy is None or abs(last_xy[1] - y) > 15.0:
        return leg
    hx, _ = L.footprint_half(alt)
    s = 1.0 if x1 >= x0 else -1.0
    start = last_xy[0] - s * cfg['lane_overlap'] * hx
    start = min(max(start, min(x0, x1)), max(x0, x1))
    return (start, x1, y) if abs(x1 - start) > 1.0 else None


def chain_legs(start_xy, legs):
    """Order extra lanes so the drone sweeps them monotonically in y, starting from whichever extreme
    lane (southmost or northmost) has an end nearer to start_xy; each lane is flown from the end
    nearer to where the drone is."""
    if not legs:
        return []
    legs = sorted(legs, key=lambda l: l['y'])

    def nearest_end(l):
        return min(_d(start_xy, (l['x0'], l['y'])), _d(start_xy, (l['x1'], l['y'])))
    if nearest_end(legs[-1]) < nearest_end(legs[0]):
        legs = legs[::-1]
    out, pos = [], start_xy
    for l in legs:
        a, b = l['x0'], l['x1']
        if _d(pos, (b, l['y'])) < _d(pos, (a, l['y'])):
            a, b = b, a
        out.append(dict(l, x0=a, x1=b))
        pos = (b, l['y'])
    return out


# ----------------------------------------------------------------------------- the coordinator
class Coordinator:
    """Event-driven state machine. Feed it what the drones publish; it returns plans to publish.

    drones: {name: dict(origin=(x, y) world position of its spawn, alt=survey altitude)}
    legs:   {name: [(x0, x1, y), ...]} initial survey plan (world coordinates)."""

    def __init__(self, drones, legs, cfg=None):
        self.cfg = dict(CFG, **(cfg or {}))
        self.fuse = Fuse(self.cfg['merge_m'])
        self.phase = 'survey'
        self.seq = 0
        self.log = []
        self.d = {}
        for n, info in drones.items():
            self.d[n] = dict(origin=tuple(info['origin']), alt=info['alt'], dalt=info.get('dalt', info['alt']), alive=True, last_seen=None, last_status=None, last_pose=None,
                             st='survey', pos=tuple(info['origin']), kits=self.cfg['kits'], flown=set(),
                             lane_id=None, serving=None, survey=[], queue=[], plan_seq=0, ready_seq=-1)
            self.d[n]['survey'] = [dict(id='%s-%d' % (n, i + 1), x0=a, x1=b, y=y, alt=info['alt']) for i, (a, b, y) in enumerate(legs[n])]
        self.out = {}
        self.t0 = None
        self._sig = None
        self.claims = []
        self.suspended = None            # {uav: [lanes]} while the survey is stopped because every survivor has been found
        if self.cfg['flow'] == 'run':
            self.phase = 'run'
        for n in self.d:
            self._publish(n, 'run' if self.cfg['flow'] == 'run' else 'survey')

    # ---- plan bookkeeping -------------------------------------------------------------------
    def exclusive_rows(self, n):
        """South-north intervals that ONLY drone n's camera covers (its lanes' footprint rows minus every other living drone's).
        A drone may act on its own fresh detections there without asking: nobody else can have seen the same survivor."""
        def rows(m):
            iv = sorted((l['y'] - L.footprint_half(l.get('alt', self.d[m]['alt']))[1], l['y'] + L.footprint_half(l.get('alt', self.d[m]['alt']))[1])
                        for l in self.d[m]['survey'])
            out = []
            for a, b in iv:
                if out and a <= out[-1][1] + 1e-6:
                    out[-1][1] = max(out[-1][1], b)
                else:
                    out.append([a, b])
            return out
        mine = rows(n)
        for m in self.alive():
            if m == n:
                continue
            for a, b in rows(m):                              # subtract the other drone's rows
                nxt = []
                for x0, x1 in mine:
                    if b <= x0 or a >= x1:
                        nxt.append([x0, x1])
                    else:
                        if x0 < a:
                            nxt.append([x0, a])
                        if b < x1:
                            nxt.append([b, x1])
                mine = nxt
        margin = self.cfg['zone_margin_m']                      # stay clear of the shared edge: the other drone's footprint grows ~0.8 m per metre of altitude error
        return [[round(a + margin, 1), round(b - margin, 1)] for a, b in mine if b - a > 2 * margin]

    @staticmethod
    def _plan_sig(queue, survey):
        return ([(q['type'], q.get('gid') or q.get('pid')) for q in queue], [l['id'] + '%.0f%.0f' % (l['x0'], l['x1']) for l in survey])

    def _gated(self, n):
        """gate_reflex: while another drone has nothing left to do, drone n does not claim new finds: they go to the GCS, which gives them
        to whoever can start them soonest (the idle drone)."""
        if not self.cfg['gate_reflex']:
            return False
        return any(self.d[m]['alive'] and m != n and self.d[m]['st'] == 'hold' and not self._remaining(m) for m in self.d)

    def _publish(self, n, mode):
        d = self.d[n]
        self.seq += 1
        d['plan_seq'] = self.seq
        d['_pub'] = self._plan_sig(d['queue'], d['survey'])
        if mode != 'final':
            d['st'] = 'run' if self.cfg['flow'] == 'run' else d['st']
        plan = dict(seq=self.seq, mode=mode, reload_s=self.cfg['reload_s'], reflex_reserve=self.cfg['reflex_reserve'],
                    survey=[dict(l) for l in d['survey']], queue=[dict(q) for q in d['queue']],
                    auto_zone=self.exclusive_rows(n) if (self.cfg['interleave'] and mode == 'run' and not self._gated(n)) else [])
        self.out[n] = plan
        self.note('plan', uav=n, seq=self.seq, mode=mode, lanes=len(d['survey']),
                  queue=[q.get('gid', 'reload') for q in d['queue']])

    def note(self, kind, **kw):
        self.log.append(dict(kind=kind, **kw))

    def take_plans(self):
        out, self.out = self.out, {}
        return out

    def alive(self):
        return [n for n in self.d if self.d[n]['alive']]

    # ---- inputs -----------------------------------------------------------------------------
    def on_targets(self, n, targets, now):
        self._seen(n, now)
        if self.fuse.update(n, self.d[n]['origin'], targets, now):
            self.note('fused', n=len(self.fuse.tracks))
        # a track nobody owns during delivery -> re-plan on the next tick

    def on_status(self, n, st, now):
        self._seen(n, now)
        d = self.d[n]
        d['last_status'] = now
        if 'kits' in st:
            d['kits'] = st['kits']
        d['serving'] = st.get('serving_gid', d['serving'])

    def on_pose(self, n, x_local, y_local, now):
        self._seen(n, now)
        self.d[n]['last_pose'] = now
        o = self.d[n]['origin']
        self.d[n]['pos'] = (x_local + o[0], y_local + o[1])

    def on_event(self, n, ev, now):
        self._seen(n, now)
        d, k = self.d[n], ev.get('type')
        d['last_status'] = now
        if k == 'lane':
            d['lane_id'] = ev.get('id')
            d['st'] = 'survey'
        elif k == 'lane_aborted':
            d['lane_id'] = None
        elif k == 'lane_done':
            d['flown'].add(ev.get('id'))
            d['lane_id'] = None
            self.note('lane_done', uav=n, id=ev.get('id'))
        elif k in ('idle', 'survey_done', 'queue_done') and ev.get('seq', 0) >= d['plan_seq']:
            d['st'] = 'hold'
        elif k == 'auto_serve':                                    # reflex: the drone is delivering to its own fresh detection
            self.claims.append(dict(uav=n, x=ev['x'], y=ev['y'], t=now))
            self._apply_claims()
        elif k == 'serve':
            d['serving'] = ev.get('gid')
        elif k == 'rejected':                                     # the drone looked from the refine altitude and saw nothing there
            g = ev.get('gid')
            if g is None and 'x' in ev:
                g = self._nearest_gid(ev['x'], ev['y'])
            tr = self.fuse.tracks.get(g)
            if tr and tr['status'] != 'delivered':
                tr['status'], tr['owner'] = 'rejected', None
            d['serving'] = None
            self.note('rejected', uav=n, gid=g, why=ev.get('why', ''))
        elif k == 'release':
            g = ev.get('gid')
            if g is None and 'x' in ev:
                g = self._nearest_gid(ev['x'], ev['y'])
            tr = self.fuse.tracks.get(g)
            if tr:
                tr['status'], tr['by'] = 'delivered', n
            d['serving'] = None
            self.note('release', uav=n, gid=g)
        elif k == 'failed':
            self._declare_dead(n, now, 'reported: %s' % ev.get('why'))

    def _nearest_gid(self, x, y, within=6.0):
        best = min(self.fuse.tracks.values(), key=lambda t: _d((t['x'], t['y']), (x, y)), default=None)
        return best['gid'] if best and _d((best['x'], best['y']), (x, y)) <= within else None

    def _apply_claims(self):
        """A claim names a place, not a gid; it attaches to the fused track there as soon as that track exists."""
        keep = []
        for c in self.claims:
            g = self._nearest_gid(c['x'], c['y'])
            if g is None:
                keep.append(c)
                continue
            tr = self.fuse.tracks[g]
            if tr['status'] in ('open', 'assigned'):
                tr['status'], tr['owner'] = 'claimed', c['uav']
                self.note('claimed', uav=c['uav'], gid=g)
        self.claims = [c for c in keep if True]

    def _seen(self, n, now):
        if self.t0 is None:
            self.t0 = now
        self.d[n]['last_seen'] = now

    # ---- the loop -----------------------------------------------------------------------------
    def tick(self, now):
        """Call at about 1 Hz. Returns {name: plan} for plans that changed (also via take_plans())."""
        if self.t0 is None:
            self.t0 = now
        self._liveness(now)
        alive = self.alive()
        if not alive:
            if self.phase != 'abort':
                self.phase = 'abort'
                self.note('abort', why='no drone left alive')
            return self.take_plans()
        if self.phase == 'run':
            self._tick_run(now)
        elif self.phase == 'survey' and all(self.d[n]['st'] == 'hold' for n in alive):
            self._start_delivery(now)
        elif self.phase == 'deliver':
            open_tracks = [t for t in self.fuse.tracks.values() if t['status'] == 'open']
            if open_tracks:
                self.note('replan', why='%d unassigned target(s)' % len(open_tracks))
                self._allocate(now)
            elif all(t['status'] in ('delivered', 'rejected') for t in self.fuse.tracks.values()) and \
                    all(self.d[n]['st'] == 'hold' for n in alive):
                self._finish()
        return self.take_plans()

    def _stale_reason(self, n, now):
        d = self.d[n]
        if d['last_status'] is None:                           # never heard from its mission program
            if now - self.t0 > self.cfg['start_timeout_s']:
                return 'no mission status for %.0f s after start' % (now - self.t0)
        elif now - d['last_status'] > self.cfg['dead_after_s']:
            return 'mission program silent for %.0f s' % (now - d['last_status'])
        elif d['last_pose'] is not None and now - d['last_pose'] > self.cfg['dead_after_s']:
            return 'no position data for %.0f s' % (now - d['last_pose'])
        return None

    def _liveness(self, now):
        """A drone is declared dead only when it is stale while at least one OTHER drone is still fresh.
        If every living drone goes stale together, the problem is common to all (the simulator or the GCS
        link stalled, a laptop hiccup, a paused Gazebo): the GCS waits, and only after `stall_abort_s`
        declares them lost and aborts. Right after a stall clears there is a grace period, so a drone that
        resumes a moment later than its peer is not mistaken for a dead one."""
        alive = self.alive()
        if not alive or now < getattr(self, 'grace_until', 0.0):
            return
        stale = {n: self._stale_reason(n, now) for n in alive}
        stale = {n: w for n, w in stale.items() if w}
        fresh = [n for n in alive if n not in stale]
        if not stale:
            if getattr(self, 'stall_since', None) is not None:
                self.note('stall_cleared', after_s=round(now - self.stall_since, 1))
                self.stall_since = None
            return
        if fresh:
            if getattr(self, 'stall_since', None) is not None:     # feeds are coming back: give everyone a fresh window
                self.note('stall_cleared', after_s=round(now - self.stall_since, 1))
                self.stall_since = None
                self.grace_until = now + self.cfg['dead_after_s']
                return
            for n, why in stale.items():
                self._declare_dead(n, now, why)
            return
        if getattr(self, 'stall_since', None) is None:
            self.stall_since = now
            self.note('stall', drones=sorted(stale), why='every living drone is stale at once: treating it as a common-mode stall, not a loss')
        elif now - self.stall_since > self.cfg['stall_abort_s']:
            for n, why in stale.items():
                self._declare_dead(n, now, 'all feeds stale for %.0f s (%s)' % (now - self.stall_since, why))

    # ---- the no-barrier flow ------------------------------------------------------------------------
    def _remaining(self, n):
        d = self.d[n]
        return [l for l in d['survey'] if l['id'] not in d['flown']]

    def _survey_left(self, n):
        """(seconds of survey still to fly, position where the drone will be when it has finished its lanes)."""
        d, v = self.d[n], self.cfg['cruise_ms']
        pos, t, first = d['pos'], 0.0, True
        for l in self._remaining(n):
            if first and l['id'] == d['lane_id'] and abs(pos[1] - l['y']) < 15.0:      # lane in progress: from where it is
                t += abs(l['x1'] - pos[0]) / v
            else:
                t += _d(pos, (l['x0'], l['y'])) / v + abs(l['x1'] - l['x0']) / v
            pos, first = (l['x1'], l['y']), False
        return t, pos

    def _expected_deliveries(self, n):
        """Survivors not yet found are expected to lie in the lanes nobody has flown yet. With the total known (10), drone n is expected
        to find its share. Uniform share by remaining lane length; with `density` the share is weighted by how many survivors each
        drone's rows have produced per metre flown so far (a prior of one survey-lane keeps early estimates calm)."""
        total = self.cfg.get('foresight') or (self.cfg['total_survivors'] if self.cfg.get('density') else None)
        if not total:
            return 0.0
        unfound = max(0, total - sum(1 for t in self.fuse.tracks.values() if t['status'] != 'rejected'))
        if unfound == 0:
            return 0.0
        rem = {m: sum(abs(l['x1'] - l['x0']) for l in self._remaining(m)) for m in self.alive()}
        if not self.cfg.get('density'):
            tot = sum(rem.values())
            return unfound * rem.get(n, 0.0) / tot if tot > 0 else 0.0
        lanes = [(l['y'], m) for m in self.d for l in self.d[m]['survey']]
        found = {m: 0 for m in self.d}
        for t in self.fuse.tracks.values():
            if t['status'] != 'rejected' and lanes:
                found[min(lanes, key=lambda p: abs(p[0] - t['y']))[1]] += 1
        L0, d0 = 600.0, total / max(1.0, sum(abs(l['x1'] - l['x0']) for m in self.d for l in self.d[m]['survey']))
        w = {}
        for m in self.alive():
            flown = sum(abs(l['x1'] - l['x0']) for l in self.d[m]['survey'] if l['id'] in self.d[m]['flown'])
            w[m] = (found[m] + d0 * L0) / (flown + L0) * rem[m]
        tot = sum(w.values())
        return unfound * w.get(n, 0.0) / tot if tot > 0 else 0.0

    def _finish_estimate(self, n):
        """Predicted time until drone n has flown its lanes AND served its queue (known targets, plus the deliveries it is
        expected to make for survivors it has not found yet)."""
        d, c = self.d[n], self.cfg
        t, pos = self._survey_left(n)
        t += self._expected_deliveries(n) * (deliver_time(d['dalt'], c) + 2.0)
        pts = {t_['gid']: (t_['x'], t_['y']) for t_ in self.fuse.tracks.values()}
        order = [q['gid'] for q in d['queue'] if q['type'] == 'deliver' and q['gid'] in pts
                 and self.fuse.tracks[q['gid']]['status'] not in ('delivered', 'rejected')]
        real = dict(name=n, pos=pos, t0=t, kits=d['kits'], home=d['origin'], deliver_s=deliver_time(d['dalt'], c))
        return schedule(real, order, pts, c)[0]

    def _found_count(self):
        """Survivors accounted for: every fused target that has not been refused as false."""
        return sum(1 for t in self.fuse.tracks.values() if t['status'] != 'rejected')

    def _update_search(self, now):
        """With the number of survivors known, the survey stops the moment that many have been found: the drones abort the lane they
        are on, skip the unflown ones and the GCS re-balances the remaining deliveries over both drones. If a target is then refused
        as false (so a real survivor is still missing), the lanes come back."""
        total = self.cfg['total_survivors']
        if not total:
            return False
        found = self._found_count()
        if self.suspended is None and found >= total:
            self.suspended = {}
            for n in self.alive():
                d = self.d[n]
                left = [l for l in d['survey'] if l['id'] not in d['flown']]
                self.suspended[n] = left
                d['survey'] = [l for l in d['survey'] if l['id'] in d['flown']]
            self.note('search_stopped', found=found, lanes_skipped=sum(len(v) for v in self.suspended.values()))
            return True
        if self.suspended is not None and found < total:
            for n, lanes in self.suspended.items():
                if self.d[n]['alive']:
                    self.d[n]['survey'] = self.d[n]['survey'] + lanes
                else:                                           # a drone lost meanwhile: its skipped lanes go to the others
                    for m in self.alive():
                        self.d[m]['survey'] = self.d[m]['survey'] + lanes
                        break
            self.suspended = None
            self.note('search_resumed', found=found)
            return True
        return False

    def _in_grace(self, t, now, zones):
        """A track is held back while a drone that saw it may still claim it: it is inside that drone's exclusive rows and the
        drone has been telling us about it for less than claim_grace_s."""
        if not self.cfg['interleave'] or t['status'] != 'open' or t.get('first') is None:
            return False
        if now - t['first'] >= self.cfg['claim_grace_s']:
            return False
        return any(self.d[u]['alive'] and any(a <= t['y'] <= b for a, b in zones.get(u, [])) and self.d[u]['kits'] > self.cfg['reflex_reserve'] for u in t['uavs'])

    def _signature(self):
        return (tuple(sorted((g, t['status']) for g, t in self.fuse.tracks.items())),
                tuple((n, self.d[n]['alive'], self.d[n]['st'] == 'hold', len(self._remaining(n))) for n in self.d))

    def _tick_run(self, now):
        alive = self.alive()
        if self.claims:
            self._apply_claims()
        if self._update_search(now):
            self._sig = None                                    # lanes changed: re-plan everything this tick
        sig = self._signature()
        zones = {n: self.exclusive_rows(n) for n in alive} if self.cfg['interleave'] else {}
        waiting = [t for t in self.fuse.tracks.values() if self._in_grace(t, now, zones)]
        if waiting:                                             # re-check next tick, when the grace may have run out
            sig = None
        if sig is None or sig != self._sig:                     # something changed: lanes, targets, drones
            self._sig = sig
            changed = self._steal_lanes(now) if self.cfg['steal'] else False
            changed = changed or any(self.d[n].get('_pub') is not None and self.d[n]['_pub'][1] != self._plan_sig([], self.d[n]['survey'])[1] for n in alive)
            self._replan_run(now, publish_all=changed, hold={t['gid'] for t in waiting})
            self._sig = None if waiting else self._signature()
        if all(t['status'] in ('delivered', 'rejected') for t in self.fuse.tracks.values()) and \
                all(self.d[n]['st'] == 'hold' and not self._remaining(n) for n in alive):
            self._finish()

    def _steal_lanes(self, now):
        """A drone that is IDLE (lanes flown, nothing queued, reported idle) takes unstarted lanes from the drone with the most
        work left, as long as that lowers the predicted finish by more than the margin. A lane that has been moved once is never
        moved again (no ping-pong), and the donor always keeps its next lane (it may be starting it right now)."""
        c, v = self.cfg, self.cfg['cruise_ms']
        alive = self.alive()
        idle = [n for n in alive if self.d[n]['st'] == 'hold' and not self._remaining(n)]
        if len(alive) < 2 or (not idle and not c['steal_busy']):
            return False
        moved = False
        for _ in range(8):
            W_all = {n: self._finish_estimate(n) for n in alive}
            recv = idle[0] if idle else min(alive, key=lambda n: W_all[n])
            donor = max((n for n in alive if n != recv), key=lambda n: W_all[n])
            W_d, W_r = W_all[donor], W_all[recv]
            margin = c['steal_margin_s'] if idle else c['steal_busy_margin_s']
            dd, rd = self.d[donor], self.d[recv]
            rem = [l for l in self._remaining(donor) if l['id'] != dd['lane_id']]
            movable = [l for l in rem[1:] if not l.get('stolen')]
            if not movable:
                break
            _, pos_r = self._survey_left(recv)
            cand = min(movable, key=lambda l: min(_d(pos_r, (l['x0'], l['y'])), _d(pos_r, (l['x1'], l['y']))))
            length = abs(cand['x1'] - cand['x0'])
            a, b = cand['x0'], cand['x1']
            if _d(pos_r, (b, cand['y'])) < _d(pos_r, (a, cand['y'])):
                a, b = b, a
            add = _d(pos_r, (a, cand['y'])) / v + length / v + deliver_time(rd['dalt'], c) * 0.0
            if W_r + add >= W_d - margin:
                break                                           # it would not finish sooner: leave the lane where it is
            dd['survey'] = [l for l in dd['survey'] if l['id'] != cand['id']]
            newl = dict(cand, x0=a, x1=b, stolen=True)
            if c['steal_front']:                                 # fly it next, before the receiver's own unflown lanes
                lst = list(rd['survey'])
                idx = next((i for i, l in enumerate(lst) if l['id'] not in rd['flown'] and l['id'] != rd['lane_id']), len(lst))
                rd['survey'] = lst[:idx] + [newl] + lst[idx:]
            else:
                rd['survey'] = list(rd['survey']) + [newl]
            self.note('lane_stolen', by=recv, **{'from': donor, 'lane': cand['id'], 'donor_finish_s': round(W_d, 1), 'receiver_finish_s': round(W_r, 1)})
            moved = True
            break                                               # one lane per decision; the next tick re-evaluates with real progress
        return moved

    def _replan_run(self, now, publish_all=False, hold=()):
        """Assign every known, undelivered target across the living drones. A drone still flying lanes is available for
        deliveries only after its lanes (t0 = survey time left, position = end of its last lane). Publishes a plan only
        to the drones whose lanes or queue changed."""
        c = self.cfg
        todo = [t for t in self.fuse.tracks.values() if t['status'] in ('open', 'assigned') and t['gid'] not in hold]
        pts = {t['gid']: (t['x'], t['y']) for t in self.fuse.tracks.values()}
        pinned, plan_in, start_of = {}, [], {}
        for n in self.alive():
            d = self.d[n]
            t_left, pos_end = self._survey_left(n)
            g = d['serving']
            base = dict(name=n, pos=pos_end, t0=t_left, kits=d['kits'], home=d['origin'], deliver_s=deliver_time(d['dalt'], c))
            start_of[n] = dict(base)
            if g in self.fuse.tracks and self.fuse.tracks[g]['status'] not in ('delivered', 'rejected'):
                pinned[n] = g
                todo = [t for t in todo if t['gid'] != g]
                plan_in.append(dict(base, pos=pts[g], t0=t_left + base['deliver_s'] / 2, kits=d['kits'] - 1))
            else:
                plan_in.append(base)
        routes, mk = allocate(todo, plan_in, c) if todo else ({n: [] for n in self.alive()}, 0.0)
        changed = []
        for n in self.alive():
            d = self.d[n]
            order = ([pinned[n]] if n in pinned else []) + routes[n]
            _, items = schedule(start_of[n], order, pts, c)
            queue = []
            for kind, g in items:
                if kind == 'reload':
                    queue.append(dict(type='reload'))
                else:
                    tr = self.fuse.tracks[g]
                    queue.append(dict(type='deliver', gid=g, x=round(tr['x'], 2), y=round(tr['y'], 2)))
                    tr['status'], tr['owner'] = 'assigned', n
            sig_new = self._plan_sig(queue, d['survey'])
            if sig_new != d.get('_pub') or publish_all:
                d['queue'] = queue
                self._publish(n, 'run')
                changed.append(n)
        if changed:
            self.note('allocated', makespan_s=round(mk, 1), updated=changed,
                      routes={n: [q.get('gid', 'reload') for q in self.d[n]['queue']] for n in self.alive()})

    def _start_delivery(self, now):
        self.phase = 'deliver'
        self.note('barrier', t=round(now - (self.t0 or now), 1), targets=len(self.fuse.tracks))
        self._allocate(now)

    def _allocate(self, now):
        """(Re)allocate every undelivered target across the living drones. A drone that is in the middle of
        a delivery keeps it as the first item of its queue."""
        c = self.cfg
        todo = [t for t in self.fuse.tracks.values() if t['status'] not in ('delivered', 'rejected')]
        pts = {t['gid']: (t['x'], t['y']) for t in self.fuse.tracks.values()}
        pinned, plan_in = {}, []
        for n in self.alive():
            d = self.d[n]
            g = d['serving']
            real = dict(name=n, pos=d['pos'], t0=0.0, kits=d['kits'], home=d['origin'], deliver_s=deliver_time(d['dalt'], c))
            if g in self.fuse.tracks and self.fuse.tracks[g]['status'] not in ('delivered', 'rejected'):
                pinned[n] = g
                todo = [t for t in todo if t['gid'] != g]
                # for the optimiser the drone is already at the pinned target with one kit fewer
                plan_in.append(dict(real, pos=pts[g], t0=real['deliver_s'] / 2, kits=d['kits'] - 1))
            else:
                plan_in.append(real)
        routes, mk = allocate(todo, plan_in, c)
        for n in self.alive():
            d = self.d[n]
            order = ([pinned[n]] if n in pinned else []) + routes[n]
            real = dict(name=n, pos=d['pos'], t0=0.0, kits=d['kits'], home=d['origin'], deliver_s=deliver_time(d['dalt'], c))
            _, items = schedule(real, order, pts, c)
            queue = []
            for kind, g in items:
                if kind == 'reload':
                    queue.append(dict(type='reload'))
                else:
                    tr = self.fuse.tracks[g]
                    queue.append(dict(type='deliver', gid=g, x=round(tr['x'], 2), y=round(tr['y'], 2)))
                    tr['status'], tr['owner'] = 'assigned', n
            d['queue'], d['st'] = queue, 'deliver'
            self._publish(n, 'deliver')
        self.note('allocated', makespan_s=round(mk, 1),
                  routes={n: [q.get('gid', 'reload') for q in self.d[n]['queue']] for n in self.alive()})

    def _finish(self):
        self.phase = 'done'
        for n in self.alive():
            self._publish(n, 'final')
        self.note('done')

    # ---- failover -------------------------------------------------------------------------------
    def _declare_dead(self, n, now, why):
        d = self.d[n]
        if not d['alive']:
            return
        d['alive'] = False
        self.note('dead', uav=n, why=why, phase=self.phase)
        self.kill_cmds = getattr(self, 'kill_cmds', []) + [n]       # the node sends RTL to its flight controller
        for t in self.fuse.tracks.values():                          # its undelivered targets go back to the pool
            if t['owner'] == n and t['status'] in ('assigned', 'claimed'):
                t['status'], t['owner'] = 'open', None
        alive = self.alive()
        if not alive:
            return
        if self.phase in ('survey', 'run'):
            self._reassign_survey(n, alive)
        # the next tick() sees the open targets and re-allocates

    def _reassign_survey(self, dead, alive):
        left = []
        for l in self.d[dead]['survey']:
            if l['id'] in self.d[dead]['flown']:
                continue
            if l['id'] == self.d[dead]['lane_id']:
                p = partial_lane((l['x0'], l['x1'], l['y']), self.d[dead]['pos'], l.get('alt', self.d[dead]['alt']), self.cfg)
                if p is None:
                    continue
                l = dict(l, id=l['id'] + 'r', x0=p[0], x1=p[1])
            left.append(l)
        self.d[dead]['survey'] = []
        if not left:
            return
        # share the leftovers between survivors by path length (usually one survivor)
        per = {n: [] for n in alive}
        load = {n: sum(abs(l['x1'] - l['x0']) for l in self.d[n]['survey'] if l['id'] not in self.d[n]['flown']) for n in alive}
        for l in sorted(left, key=lambda l: l['y']):
            tgt = min(alive, key=lambda n: load[n])
            per[tgt].append(l)
            load[tgt] += abs(l['x1'] - l['x0'])
        for n in alive:
            if not per[n]:
                continue
            d = self.d[n]
            own = [l for l in d['survey'] if l['id'] not in d['flown']]
            end = (own[-1]['x1'], own[-1]['y']) if own else d['pos']
            d['survey'] = own + chain_legs(end, per[n])
            d['st'] = 'survey'
            self._publish(n, 'run' if self.cfg['flow'] == 'run' else 'survey')
            self.note('survey_taken_over', uav=n, extra_lanes=len(per[n]))


# ----------------------------------------------------------------------------- lane planner v2 (time-balanced, altitude-aware)
SPACING_RATIO = 0.95        # lane spacing as a fraction of the usable swath (the legacy 30 m at 31.7 m is 0.946)
END_MARGIN_M = 2.0          # a lane may stop this far short of where the camera can still see the area edge


def swath_m(alt):
    """Usable across-track width of the camera footprint at `alt` (EFF already applied)."""
    return 2.0 * L.footprint_half(alt)[1]


def trimmed_overshoot(alt):
    """Negative overshoot: the camera sees `hx` metres ahead of the drone, so a lane can end that far before the area edge."""
    return -(L.footprint_half(alt)[0] - END_MARGIN_M)


def _lanes_in_range(poly, ya, yb, spacing, overshoot, step=2.0):
    """East-west lanes covering the strip ya..yb of the polygon (same sampling as swarm_lib.plan_lanes)."""
    K = max(1, math.ceil((yb - ya) / spacing - 1e-9))
    sp = (yb - ya) / K
    lanes = []
    for k in range(K):
        lo = ya + k * sp
        n = max(3, int(sp / step) + 1)
        xa, xb = [], []
        for j in range(n):
            for a, b in L.scan_segments(poly, lo + sp * (j + 0.5) / n):
                xa.append(a)
                xb.append(b)
        if xa:
            a, b = min(xa) - overshoot, max(xb) + overshoot
            if b - a < 2.0:                                   # a sliver at a tip of the outline: keep a short pass
                m = 0.5 * (min(xa) + max(xb))
                a, b = m - 1.0, m + 1.0
            lanes.append(dict(y=lo + sp / 2, xa=a, xb=b))
    return lanes


def _legs(lanes, start, reverse):
    """Order the lanes south->north (or the reverse) with the first lane entered at the end nearer `start`."""
    seq = lanes[::-1] if reverse else lanes
    legs, fwd = [], True
    for k, l in enumerate(seq):
        if k == 0:
            fwd = _d(start, (l['xa'], l['y'])) <= _d(start, (l['xb'], l['y']))
        else:
            fwd = not fwd
        legs.append((l['xa'], l['xb'], l['y']) if fwd else (l['xb'], l['xa'], l['y']))
    return legs


def _legs_time(legs, start, v):
    if not legs:
        return 0.0
    t = _d(start, (legs[0][0], legs[0][2])) / v + sum(abs(b - a) for a, b, _ in legs) / v
    t += sum(math.hypot(legs[j][0] - legs[j - 1][1], legs[j][2] - legs[j - 1][2]) for j in range(1, len(legs))) / v
    return t


def plan_blocks(poly, starts, alts, v=CFG['cruise_ms'], trim=True, ratio=SPACING_RATIO, grid=6.0, survivors=None, dalts=None, cfg=None):
    """Two drones, two contiguous blocks (south/north), each with lane spacing set by ITS OWN altitude's swath and lane ends
    trimmed to what the camera sees. Chooses which drone takes which block, where to split, and which way each block is swept,
    to minimise the time of the slower drone (transit from the launch point included). With `survivors` (always 10 in this
    competition) each block is also charged its expected deliveries: survivors x its share of the area x its delivery cycle,
    so the drone whose deliveries take longer (it flies higher) gets a slightly smaller block.
    Returns {'uav1': legs, 'uav2': legs}, info dict with predicted times."""
    _, y0, _, y1 = L.bounds(poly)
    ov = [trimmed_overshoot(a) if trim else L.OVERSHOOT_M for a in alts]
    sp = [swath_m(a) * ratio for a in alts]
    cfg = dict(CFG, **(cfg or {}))
    cyc = [deliver_time((dalts or alts)[i], cfg) + 2.0 for i in range(2)]
    area = L.poly_area(poly)
    best = None
    ys = y0 + grid
    while ys < y1 - grid:
        for south in (0, 1):                                  # which drone takes the southern block
            north = 1 - south
            lan_s = _lanes_in_range(poly, y0, ys, sp[south], ov[south])
            lan_n = _lanes_in_range(poly, ys, y1, sp[north], ov[north])
            if not lan_s or not lan_n:
                continue
            for rs in (False, True):
                legs_s = _legs(lan_s, starts[south], rs)
                t_s = _legs_time(legs_s, starts[south], v)
                for rn in (False, True):
                    legs_n = _legs(lan_n, starts[north], rn)
                    t_n = _legs_time(legs_n, starts[north], v)
                    if survivors:
                        a_s = sum(abs(l['xb'] - l['xa']) for l in lan_s) * sp[south]
                        a_n = sum(abs(l['xb'] - l['xa']) for l in lan_n) * sp[north]
                        tot_a = max(a_s + a_n, 1.0)
                        f_s, f_n = t_s + survivors * a_s / tot_a * cyc[south], t_n + survivors * a_n / tot_a * cyc[north]
                    else:
                        f_s, f_n = t_s, t_n
                    c = (max(f_s, f_n), f_s + f_n)
                    if best is None or c < best[0]:
                        best = (c, ys, south, legs_s, legs_n, t_s, t_n)
        ys += grid
    if best is None:                                           # degenerate outline: fall back to the legacy planner
        return make_initial_legs(poly, starts, planner='legacy'), dict(planner='legacy')
    _, ys, south, legs_s, legs_n, t_s, t_n = best
    out = {'uav%d' % (south + 1): legs_s, 'uav%d' % (2 - south): legs_n}
    return out, dict(planner='blocks', split_y=round(ys, 1), south_drone='uav%d' % (south + 1),
                     predicted_s={'uav%d' % (south + 1): round(t_s, 1), 'uav%d' % (2 - south): round(t_n, 1)})


def make_initial_legs(poly, starts, lane_m=L.LANE_M, overshoot=L.OVERSHOOT_M, planner='legacy', alts=None, v=CFG['cruise_ms'], survivors=None, dalts=None):
    """{uavN: legs}. planner 'legacy' = the v3 planner (equal lane spacing, contiguous blocks by length);
    'blocks' = plan_blocks (altitude-aware spacing, trimmed lane ends, time-balanced split)."""
    if planner == 'blocks' and len(starts) == 2:
        return plan_blocks(poly, starts, alts or [20.0, 25.0], v, survivors=survivors, dalts=dalts)[0]
    plans = L.plan_all(poly, len(starts), lane_m, overshoot, starts)
    return {'uav%d' % (i + 1): p['legs'] for i, p in enumerate(plans)}


def legs_length(legs):
    """Path length in metres of one drone's legs, including the hops between lanes."""
    return sum(abs(b - a) for a, b, _ in legs) + sum(math.hypot(legs[j][0] - legs[j - 1][1], legs[j][2] - legs[j - 1][2]) for j in range(1, len(legs)))
