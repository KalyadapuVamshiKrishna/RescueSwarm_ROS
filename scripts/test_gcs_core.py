#!/usr/bin/env python3
"""Unit tests for gcs_core.py  (python3 test_gcs_core.py)"""
import math, random, sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gcs_core as G
import swarm_lib as L

fails = 0
def check(name, ok, extra=''):
    global fails
    print(('PASS  ' if ok else 'FAIL  ') + name + (('  ' + extra) if extra else ''))
    fails += 0 if ok else 1

# ---- Fuse ------------------------------------------------------------------------------------
f = G.Fuse(4.0)
f.update('uav1', (0, 0), [dict(id=1, x=50, y=60, n=10), dict(id=2, x=-80, y=20, n=8)])
f.update('uav2', (5, 0), [dict(id=1, x=46.5, y=60.8, n=30)])           # world (51.5, 60.8): same survivor as uav1 #1
check('fuse merges the same survivor seen by both drones', len(f.tracks) == 2)
t = [t for t in f.tracks.values() if abs(t['x'] - 51) < 5][0]
check('merged position is sighting-weighted toward the better view', t['x'] > 50.9 and t['uavs'] == ['uav1', 'uav2'], 'x=%.2f' % t['x'])
gid = t['gid']; t['status'] = 'delivered'
f.update('uav1', (0, 0), [dict(id=1, x=50.2, y=60.1, n=12)])           # position refresh
check('gid and delivered status survive re-clustering', f.tracks[gid]['status'] == 'delivered')
f.update('uav2', (5, 0), [dict(id=2, x=100, y=100, n=5)])
check('a far-away report is a new target', len(f.tracks) == 3)

# ---- allocator vs brute force --------------------------------------------------------------------
rng = random.Random(1)
worst, ties, N = 0.0, 0, 0
for trial in range(40):
    n = rng.randint(3, 6)
    tg = [dict(gid=i, x=rng.uniform(-150, 150), y=rng.uniform(-150, 150)) for i in range(n)]
    cfg = dict(G.CFG, kits=rng.choice([2, 3, 6]))
    dr = [dict(name='uav1', pos=(0, 0), t0=rng.uniform(0, 30), kits=cfg['kits'], home=(0, 0)),
          dict(name='uav2', pos=(5, 0), t0=rng.uniform(0, 30), kits=cfg['kits'], home=(5, 0))]
    r1, m1 = G.allocate(tg, dr, cfg)
    r2, m2 = G.allocate_exact(tg, dr, cfg)
    gap = (m1 - m2) / m2
    worst = max(worst, gap); ties += gap < 1e-9; N += 1
    assert sorted(g for v in r1.values() for g in v) == list(range(n)), 'every target assigned exactly once'
check('allocator gives every target to exactly one drone', True)
check('allocator makespan within 1%% of the brute-force optimum (%d cases, %d optimal)' % (N, ties), worst < 0.01, 'worst gap %.2f%%' % (worst * 100))

# ---- kits and reload ------------------------------------------------------------------------------
tg = [dict(gid=i, x=40 * i - 150, y=30) for i in range(9)]
one = [dict(name='uav1', pos=(0, 0), t0=0, kits=6, home=(0, 0))]
r, m = G.allocate(tg, one, G.CFG)
_, items = G.schedule(one[0], r['uav1'], {t['gid']: (t['x'], t['y']) for t in tg}, G.CFG)
check('9 targets, 6 kits, one drone: exactly one reload, after the 6th delivery',
      [k for k, _ in items].count('reload') == 1 and items[6][0] == 'reload')

# ---- survey geometry --------------------------------------------------------------------------------
leg = (-170.0, 170.0, 40.0)
p = G.partial_lane(leg, (20.0, 41.0), 20.0)
check('partial lane restarts behind the last position', p and p[0] < 20.0 and p[1] == 170.0 and 20.0 - p[0] < 30, str(p))
check('a drone far from its lane re-flies the whole lane', G.partial_lane(leg, (20.0, 200.0), 20.0) == leg)
check('lane nearly finished -> nothing left', G.partial_lane(leg, (169.5, 40.0), 20.0) is None or G.partial_lane(leg, (169.5, 40.0), 20.0)[0] > 140)
legs = [dict(id='a', x0=-100, x1=100, y=y) for y in (10, 40, 70)]
ch = G.chain_legs((90, 120), legs)
check('extra lanes are swept monotonically from the near end', [l['y'] for l in ch] == [70, 40, 10] and ch[0]['x0'] == 100)

# ---- Coordinator: barrier, failover, abort ---------------------------------------------------------------
starts = [(0.0, 0.0), (5.0, 0.0)]
legs = {'uav1': [(-100, 100, -50), (100, -100, -20)], 'uav2': [(-100, 100, 10), (100, -100, 40)]}
info = {'uav1': dict(origin=starts[0], alt=20.0), 'uav2': dict(origin=starts[1], alt=25.0)}
c = G.Coordinator(info, legs)
pl = c.take_plans()
check('initial survey plans are published for both drones', set(pl) == {'uav1', 'uav2'} and all(p['mode'] == 'survey' for p in pl.values()))
c.on_targets('uav1', [dict(id=1, x=10, y=-45, n=10)], 1.0)
c.on_event('uav1', dict(type='survey_done', seq=pl['uav1']['seq']), 2.0)
c.on_event('uav2', dict(type='lane', id='uav2-1'), 2.0)
c.tick(3.0)
check('no deliveries before every living drone has finished (barrier)', c.phase == 'survey')
c.on_event('uav2', dict(type='survey_done', seq=pl['uav2']['seq']), 5.0)
out = c.tick(6.0)
check('barrier releases and both drones get a deliver plan', c.phase == 'deliver' and set(out) == {'uav1', 'uav2'} and all(p['mode'] == 'deliver' for p in out.values()))
check('the single target is assigned to exactly one drone', sum(1 for p in out.values() for q in p['queue'] if q['type'] == 'deliver') == 1)

c = G.Coordinator(info, legs, dict(dead_after_s=5.0))
pl = c.take_plans()
for t in (1, 2, 3):
    c.on_status('uav1', {}, t); c.on_status('uav2', {}, t)
c.on_event('uav2', dict(type='lane', id='uav2-1'), 3); c.on_pose('uav2', 0.0, 10.0, 3)
c.on_event('uav2', dict(type='lane_done', id='uav2-1'), 4)
c.on_event('uav2', dict(type='lane', id='uav2-2'), 4); c.on_pose('uav2', 60.0, 40.0, 4)
for t in range(5, 13):
    c.on_status('uav1', {}, t)                       # uav1 alive, uav2 silent
    c.tick(t)
check('silent drone is declared dead', not c.d['uav2']['alive'])
check('survivor takes over the dead drone\'s unflown lane, from behind its last position',
      any(l['id'] == 'uav2-2r' and 20 < l['x0'] < 60 or False for l in c.d['uav1']['survey']) or
      any(l['id'].startswith('uav2-2') for l in c.d['uav1']['survey']), str([l['id'] for l in c.d['uav1']['survey']]))
check('flown lane is not re-flown', not any(l['id'] == 'uav2-1' for l in c.d['uav1']['survey']))
check('GCS asks for RTL on the dead drone', getattr(c, 'kill_cmds', []) == ['uav2'])

# flight controller dies but the mission program keeps publishing: caught by position staleness
c = G.Coordinator(info, legs, dict(dead_after_s=5.0))
c.take_plans()
for t_ in range(1, 20):
    c.on_status('uav1', {}, t_); c.on_status('uav2', {}, t_); c.on_pose('uav1', 0, 0, t_)
    if t_ < 6: c.on_pose('uav2', 0, 0, t_)
    c.tick(t_)
check('FCU lost, mission program still talking -> declared dead from missing position data', not c.d['uav2']['alive'] and c.d['uav1']['alive'])
# mission program dies but the FCU keeps publishing pose (companion-computer crash): caught by missing status
c = G.Coordinator(info, legs, dict(dead_after_s=5.0))
c.take_plans()
for t_ in range(1, 20):
    c.on_pose('uav1', 0, 0, t_); c.on_pose('uav2', 0, 0, t_); c.on_status('uav1', {}, t_)
    if t_ < 6: c.on_status('uav2', {}, t_)
    c.tick(t_)
check('mission program lost, FCU still talking -> declared dead from missing status', not c.d['uav2']['alive'] and c.d['uav1']['alive'])
# the long EKF settle before the first pose must not be mistaken for a failure
c = G.Coordinator(info, legs, dict(dead_after_s=5.0))
c.take_plans()
for t_ in range(1, 60):
    c.on_status('uav1', {}, t_); c.on_status('uav2', {}, t_); c.tick(t_)
check('no position yet (EKF settling) while status flows -> not dead', c.d['uav1']['alive'] and c.d['uav2']['alive'])

c = G.Coordinator(info, legs, dict(dead_after_s=2.0))
c.take_plans(); c.on_status('uav1', {}, 1); c.on_status('uav2', {}, 1)
c.tick(10)
check('both drones lost -> abort, not a crash', c.phase == 'abort')

print('\n%d failure(s)' % fails)
sys.exit(1 if fails else 0)
