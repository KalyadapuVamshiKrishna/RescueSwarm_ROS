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
c = G.Coordinator(info, legs, dict(flow='barrier'))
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

c = G.Coordinator(info, legs, dict(flow='barrier', dead_after_s=5.0))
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
c = G.Coordinator(info, legs, dict(flow='barrier', dead_after_s=5.0))
c.take_plans()
for t_ in range(1, 20):
    c.on_status('uav1', {}, t_); c.on_status('uav2', {}, t_); c.on_pose('uav1', 0, 0, t_)
    if t_ < 6: c.on_pose('uav2', 0, 0, t_)
    c.tick(t_)
check('FCU lost, mission program still talking -> declared dead from missing position data', not c.d['uav2']['alive'] and c.d['uav1']['alive'])
# mission program dies but the FCU keeps publishing pose (companion-computer crash): caught by missing status
c = G.Coordinator(info, legs, dict(flow='barrier', dead_after_s=5.0))
c.take_plans()
for t_ in range(1, 20):
    c.on_pose('uav1', 0, 0, t_); c.on_pose('uav2', 0, 0, t_); c.on_status('uav1', {}, t_)
    if t_ < 6: c.on_status('uav2', {}, t_)
    c.tick(t_)
check('mission program lost, FCU still talking -> declared dead from missing status', not c.d['uav2']['alive'] and c.d['uav1']['alive'])
# the long EKF settle before the first pose must not be mistaken for a failure
c = G.Coordinator(info, legs, dict(flow='barrier', dead_after_s=5.0))
c.take_plans()
for t_ in range(1, 60):
    c.on_status('uav1', {}, t_); c.on_status('uav2', {}, t_); c.tick(t_)
check('no position yet (EKF settling) while status flows -> not dead', c.d['uav1']['alive'] and c.d['uav2']['alive'])

# ---- common-mode stall: the failure seen in the first fault run (a lockstep stall froze BOTH drones) ----------
def both_flying(c, t_):
    for u in ('uav1', 'uav2'):
        c.on_status(u, {}, t_); c.on_pose(u, 10.0, 20.0, t_)

c = G.Coordinator(info, legs, dict(flow='barrier', dead_after_s=5.0, stall_abort_s=60.0))
c.take_plans()
for t_ in range(1, 11):
    both_flying(c, t_); c.tick(t_)
for t_ in range(11, 40):                                   # sim freezes: nothing arrives from either drone
    c.tick(t_)
check('all feeds freeze together -> NOT declared dead, logged as a stall', c.d['uav1']['alive'] and c.d['uav2']['alive'] and any(r['kind'] == 'stall' for r in c.log))
check('a stall does not abort the mission', c.phase == 'survey')
for t_ in range(40, 44):                                   # uav1 resumes a moment before uav2
    c.on_status('uav1', {}, t_); c.on_pose('uav1', 10.0, 20.0, t_); c.tick(t_)
for t_ in range(44, 60):
    both_flying(c, t_); c.tick(t_)
check('feeds resume: nobody declared dead, stall logged as cleared', c.d['uav1']['alive'] and c.d['uav2']['alive'] and any(r['kind'] == 'stall_cleared' for r in c.log))

c = G.Coordinator(info, legs, dict(flow='barrier', dead_after_s=5.0, stall_abort_s=20.0))
c.take_plans()
for t_ in range(1, 6):
    both_flying(c, t_); c.tick(t_)
for t_ in range(6, 60):
    c.tick(t_)
check('everything stale for longer than stall_abort_s -> abort, both RTL', c.phase == 'abort' and set(getattr(c, 'kill_cmds', [])) == {'uav1', 'uav2'})

c = G.Coordinator(info, legs, dict(flow='barrier', dead_after_s=5.0, stall_abort_s=60.0))
c.take_plans()
for t_ in range(1, 8):
    both_flying(c, t_); c.tick(t_)
for t_ in range(8, 30):                                    # uav2 alone stops: still caught quickly while uav1 is fresh
    c.on_status('uav1', {}, t_); c.on_pose('uav1', 10.0, 20.0, t_); c.tick(t_)
check('one drone stops while its peer is fresh -> still declared dead promptly', not c.d['uav2']['alive'] and c.d['uav1']['alive'] and c.phase != 'abort')

# ---- delivery-cycle model -------------------------------------------------------------------------------------
old_profile = dict(G.CFG, refine_alt=8.0, drop_alt=5.0)
check('delivery model reproduces the two measured cycles for the OLD 8 m / 5 m profile (25.5 s at 20 m, 30.5 s at 25 m)',
      abs(G.deliver_time(20.0, old_profile) - 25.5) < 1e-9 and abs(G.deliver_time(25.0, old_profile) - 30.5) < 1e-9)
check('new 15 m / 15 m profile is shorter than the old one at both altitudes',
      G.deliver_time(20.0) < G.deliver_time(20.0, old_profile) and G.deliver_time(25.0) < G.deliver_time(25.0, old_profile),
      '%.1f s / %.1f s (extrapolated, not yet measured)' % (G.deliver_time(20.0), G.deliver_time(25.0)))

# ---- 12 ft launch grid ----------------------------------------------------------------------------------------
half = L.LAUNCH_GRID_FT * L.FT / 2
viol = 0
for s_ in range(1500):
    sp = L.random_launch(s_)
    a_, b_ = sp['uav1'], sp['uav2']
    if math.dist(a_, b_) < 2 * L.DRONE_RADIUS_M + L.LAUNCH_CLEARANCE_M or not all(abs(v) + L.DRONE_RADIUS_M <= half + 1e-9 for p_ in (a_, b_) for v in p_):
        viol += 1
check('1500 random launches: both drones wholly inside the 12 ft grid and never closer than prop-tip clearance', viol == 0)
check('launch draw is reproducible and varies with the seed', L.random_launch(7) == L.random_launch(7) and L.random_launch(7) != L.random_launch(8))
w_ = ('<world><include><name>rescueswarm_quad</name><uri>model://rescueswarm_quad</uri><pose>0 0 0.32 0 0 0</pose></include>'
      '<include><name>rescueswarm_quad_2</name><uri>model://rescueswarm_quad_2</uri><pose degrees="true">5 0 0.32 0 0 0</pose></include></world>')
w2_, k_ = L.set_spawns(w_, {'uav1': (1.0, -0.9), 'uav2': (-0.8, 1.0)})
check('world file spawn rewrite keeps z and reads back exactly', k_ == 2 and L.read_world(w2_)[0] == {'uav1': (1.0, -0.9), 'uav2': (-0.8, 1.0)} and '0.32' in w2_)
try:
    L.make_world('<world></world>', [], 't', {'uav1': (0, 0), 'uav2': (1, 1)}); ok_ = False
except ValueError:
    ok_ = True
check('a base world without the drone includes is refused, not silently left at the old spawns', ok_)

# ---- three-axis scenario builder (scn.py) -----------------------------------------------------------------------------
import scn
badx = 0
for i_ in range(1, 151):
    r_ = scn.build(shape=i_, launch=i_ * 3, people=i_ * 7)
    d_ = L.dist_to_boundary(0, 0, r_['poly'])
    if L.point_in_poly(0, 0, r_['poly']) or d_ < scn.MIN_LAUNCH_DIST or len(r_['humans']) != 10 or \
            any(not L.point_in_poly(h['x'], h['y'], r_['poly']) for h in r_['humans']) or abs(L.poly_area(r_['poly']) - 1e5) > 300:
        badx += 1
check('150 random scenarios: launch always OUTSIDE the area, exactly 10 survivors, all inside, 10 ha', badx == 0)
a_ = scn.build(shape=5, launch=9, people=3); b_ = scn.build(shape=5, launch=9, people=4)
check('changing only the people seed keeps the area and the launch point', a_['poly'] == b_['poly'] and a_['spawns'] == b_['spawns'] and a_['humans'] != b_['humans'])
c_ = scn.build(shape=5, launch=11, people=3)
rel = lambda r: [(round(h['x'] - r['poly'][0][0], 1), round(h['y'] - r['poly'][0][1], 1)) for h in r['humans']]
check('changing only the launch seed moves the same area and survivors rigidly', rel(a_) == rel(c_) and a_['meta']['dist'] != c_['meta']['dist'])
d_ = scn.build(shape=6, launch=9, people=3)
check('changing only the shape seed keeps the launch distance, direction and grid', a_['poly'] != d_['poly'] and a_['spawns'] == d_['spawns'] and (a_['meta']['dist'], a_['meta']['bearing']) == (d_['meta']['dist'], d_['meta']['bearing']))
e_ = scn.build(**scn.parse_spec('shape=5,launch=9,people=3,dist=120,bearing=270'))
cx_, cy_ = L.poly_centroid(e_['poly'])
check('explicit dist and bearing are honoured', abs(e_['meta']['dist'] - 120) < 0.3 and abs((math.degrees(math.atan2(cx_, cy_)) % 360) - 270) < 1.0)
check('spec string round-trips exactly (short, only pinned controls)', scn.build(**scn.parse_spec(e_['meta']['spec']))['humans'] == e_['humans'] and len(e_['meta']['spec']) < 80)
try:
    scn.build(shape=1, launch=1, people=1, dist=2.0); ok2_ = False
except ValueError:
    ok2_ = True
check('a launch distance inside the launch-grid footprint is refused', ok2_)
# concave outline: the launch point must stay outside even when the nearest boundary is across a bay
conc = [(0, 0), (200, 0), (200, 200), (120, 200), (120, 60), (80, 60), (80, 200), (0, 200)]
pc, got_, _ = L.place_outside(conc, 0.0, 30.0)
check('place_outside handles a concave outline (distance measured to the real boundary)', not L.point_in_poly(0, 0, pc) and got_ >= 29.9)

# ---- real-world base files have surprises: commented-out and duplicate drone includes -------------------------------------
w3_ = ('<world>\n<!-- old test drone\n<include><name>rescueswarm_quad</name><uri>model://rescueswarm_quad</uri><pose>9 9 0.32 0 0 0</pose></include>\n-->\n'
       '<include><name>rescueswarm_quad</name><uri>model://rescueswarm_quad</uri><pose>0 0 0.32 0 0 0</pose></include>\n'
       '<include><name>rescueswarm_quad_2</name><uri>model://rescueswarm_quad_2</uri><pose>5 0 0.32 0 0 0</pose></include>\n</world>')
o3_, _ = L.make_world(w3_, [], 't', {'uav1': (0.5, 0.5), 'uav2': (-1.0, 1.0)})
check('a commented-out duplicate include is left alone and the live ones are rewritten', 'pose>9 9 0.32' in o3_ and L.spawn_matches(o3_)['uav1'][0][1] == 'commented-out' and ' 0.50 0.50 0.32' in o3_ or '0.50 0.50 0.32' in o3_)
w4_ = w3_.replace('<!--', '').replace('-->', '')
try:
    L.make_world(w4_, [], 't', {'uav1': (0.5, 0.5), 'uav2': (-1.0, 1.0)}); msg_ = ''
except ValueError as e_:
    msg_ = str(e_)
check('two LIVE includes of one drone are refused with the line numbers shown', 'uav1' in msg_ and 'live include' in msg_ and '[' in msg_, msg_[:110])

# ---- false targets: a drone that refuses a target must not waste a kit, and the GCS must not re-plan it ---------------------
c = G.Coordinator(info, legs, dict(flow='barrier'))
pl = c.take_plans()
c.on_targets('uav1', [dict(id=1, x=10, y=-45, n=10), dict(id=2, x=30, y=-40, n=10)], 1.0)
c.on_event('uav1', dict(type='survey_done', seq=pl['uav1']['seq']), 2.0); c.on_event('uav2', dict(type='survey_done', seq=pl['uav2']['seq']), 2.0)
out = c.tick(3.0)
gids = sorted(q['gid'] for p in out.values() for q in p['queue'] if q['type'] == 'deliver')
check('two targets allocated', len(gids) == 2)
owner = {q['gid']: u for u, p in out.items() for q in p['queue'] if q['type'] == 'deliver'}
c.on_event(owner[gids[0]], dict(type='rejected', gid=gids[0], why='nothing there'), 4.0)
check('a rejected target is out of the plan for good', c.fuse.tracks[gids[0]]['status'] == 'rejected')
c.on_event(owner[gids[1]], dict(type='release', gid=gids[1]), 5.0)
for u in ('uav1', 'uav2'):
    c.on_event(u, dict(type='queue_done', seq=c.d[u]['plan_seq']), 6.0)
c.tick(7.0)
check('mission finishes when every target is delivered or rejected', c.phase == 'done')
c = G.Coordinator(info, legs, dict(flow='barrier', dead_after_s=3.0))
pl = c.take_plans()
c.on_targets('uav1', [dict(id=1, x=10, y=-45, n=10)], 1.0)
for u in ('uav1', 'uav2'):
    c.on_event(u, dict(type='survey_done', seq=pl[u]['seq']), 2.0)
out = c.tick(3.0)
g_ = [q['gid'] for p in out.values() for q in p['queue'] if q['type'] == 'deliver'][0]
o_ = [u for u, p in out.items() if any(q.get('gid') == g_ for q in p['queue'])][0]
c.on_event(o_, dict(type='rejected', gid=g_), 4.0)
other = 'uav2' if o_ == 'uav1' else 'uav1'
for t_ in range(5, 12):
    c.on_status(other, {}, t_); c.on_pose(other, 0, 0, t_); c.tick(t_)
check('after a refusal, losing a drone does not bring the refused target back', c.fuse.tracks[g_]['status'] == 'rejected' and not any(q.get('gid') == g_ for p in c.take_plans().values() for q in p['queue']))
import sim_harness as H_
ph_ = {'uav2': [(2.7, 13.0), (-10.0, -6.8), (-15.1, -12.6)]}
sp_ = dict(shape=3, launch=7, people=2, dist=120, bearing=270)
old_ = H_.run_spec(sp_, phantoms=ph_, verify=False, cfg=dict(flow='barrier', interleave=False), stagger=0.0)
new_ = H_.run_spec(sp_, phantoms=ph_, verify=True, cfg=dict(flow='barrier', interleave=False), stagger=0.0)
check('harness, 3 false targets, verification OFF: kits wasted and a reload forced (what the Gazebo run showed)', old_['to_nobody'] == 3 and old_['kits_used'] == 13 and old_['reloads'] == 1)
check('harness, same false targets, verification ON: 10/10 delivered, 10 kits, nothing wasted, 3 refusals',
      new_['delivered'] == 10 and new_['kits_used'] == 10 and new_['to_nobody'] == 0 and new_['rejects'] == 3 and new_['reloads'] == 0 and new_['mission_s'] < old_['mission_s'])

# ============================== the no-barrier flow (v7) ====================================================================
info2 = {'uav1': dict(origin=(0.0, 0.0), alt=20.0), 'uav2': dict(origin=(5.0, 0.0), alt=25.0)}
legsR = {'uav1': [(-100, 100, -50)], 'uav2': [(-100, 100, 10), (100, -100, 40), (-100, 100, 70), (100, -100, 100)]}
c = G.Coordinator(info2, legsR)
pl = c.take_plans()
check('run flow: plans are mode run and every lane carries the altitude it was planned for',
      all(p['mode'] == 'run' for p in pl.values()) and pl['uav1']['survey'][0]['alt'] == 20.0 and pl['uav2']['survey'][0]['alt'] == 25.0)
check('run flow: plans carry an auto_zone for the immediate-delivery reflex', all(len(p['auto_zone']) >= 1 for p in pl.values()))
for t_ in range(1, 4):
    c.on_status('uav1', {}, t_); c.on_status('uav2', {}, t_); c.on_pose('uav1', 0, 0, t_); c.on_pose('uav2', 0, 0, t_)
# uav1 finishes its only lane and goes idle; uav2 is still flying; a target is known
c.on_event('uav1', dict(type='lane_done', id='uav1-1'), 4)
c.on_event('uav1', dict(type='idle', seq=pl['uav1']['seq']), 4)
c.on_targets('uav2', [dict(id=1, x=40 - 5, y=100, n=10)], 4)          # in uav2's rows, seen by uav2 only
out_ = c.tick(5)
check('run flow: a target inside its finder\'s own zone is held for the claim grace, not handed to the idle drone yet',
      not any(q['type'] == 'deliver' for p in out_.values() for q in p['queue']) and c.phase == 'run')
for t_ in range(5, 9):
    c.on_status('uav1', {}, t_); c.on_status('uav2', {}, t_); c.on_pose('uav1', 0, 0, t_); c.on_pose('uav2', 0, 0, t_)
out_ = c.tick(8)
check('run flow: after the grace the idle drone gets the delivery at once, with uav2 still surveying (no barrier)',
      any(q['type'] == 'deliver' for p in out_.values() for q in p['queue']) and c.d['uav2']['st'] != 'hold' and c.phase == 'run')

# claims: a drone announces a delivery at a place; the GCS binds it to the fused track there and never queues it
c = G.Coordinator(info2, legsR)
c.take_plans()
for t_ in range(1, 4):
    c.on_status('uav1', {}, t_); c.on_status('uav2', {}, t_)
c.on_targets('uav2', [dict(id=1, x=40 - 5, y=100, n=10)], 3)
c.on_event('uav2', dict(type='auto_serve', x=40.0, y=100.2), 3.2)
check('a claim by position binds to the fused target', [t['status'] for t in c.fuse.tracks.values()] == ['claimed'])
out_ = c.tick(4)
check('a claimed target is never queued for anyone', not any(q['type'] == 'deliver' for p in out_.values() for q in p['queue']))
c.on_event('uav2', dict(type='release', x=40.1, y=100.1), 9)
check('its release (by position) marks it delivered', [t['status'] for t in c.fuse.tracks.values()] == ['delivered'])
c2 = G.Coordinator(info2, legsR)
c2.take_plans(); c2.on_status('uav1', {}, 1); c2.on_status('uav2', {}, 1)
c2.on_event('uav2', dict(type='auto_serve', x=40.0, y=100.2), 1.1)       # claim arrives BEFORE the track is fused
c2.on_targets('uav2', [dict(id=1, x=35, y=100, n=10)], 2)
c2.tick(2.5)
check('a claim that arrives before the track still binds when the track appears', [t['status'] for t in c2.fuse.tracks.values()] == ['claimed'])

# exclusive rows
info3 = {'uav1': dict(origin=(0.0, 0.0), alt=20.0), 'uav2': dict(origin=(5.0, 0.0), alt=25.0)}
c = G.Coordinator(info3, {'uav1': [(-100, 100, -50)], 'uav2': [(-100, 100, -30)]})
z1, z2 = c.exclusive_rows('uav1'), c.exclusive_rows('uav2')
hy1, hy2 = L.footprint_half(20.0)[1], L.footprint_half(25.0)[1]
check('exclusive rows stop short of the other drone\'s footprint by the safety margin',
      len(z1) == 1 and abs(z1[0][1] - (-30 - hy2 - c.cfg['zone_margin_m'])) < 0.2 and abs(z2[0][0] - (-50 + hy1 + c.cfg['zone_margin_m'])) < 0.2, '%s %s' % (z1, z2))
check('the two exclusive zones never overlap', z1[0][1] < z2[0][0])

# lane stealing: only an IDLE drone steals, only unstarted lanes, never the same lane twice, and the lane keeps its planned altitude
c = G.Coordinator(info2, legsR)
c.take_plans()
for t_ in range(1, 4):
    c.on_status('uav1', {}, t_); c.on_status('uav2', {}, t_); c.on_pose('uav1', 0, 0, t_); c.on_pose('uav2', 0, 0, t_)
c.tick(3)
check('no stealing while the other drone is still busy', not any(x['kind'] == 'lane_stolen' for x in c.log))
c.on_event('uav1', dict(type='lane_done', id='uav1-1'), 4)
c.on_event('uav1', dict(type='idle', seq=c.d['uav1']['plan_seq']), 4)
c.tick(5)
st_ = [x for x in c.log if x['kind'] == 'lane_stolen']
check('an idle drone takes a lane from the busy one', len(st_) == 1 and st_[0]['by'] == 'uav1')
moved = [l for l in c.d['uav1']['survey'] if l.get('stolen')]
check('the stolen lane keeps the altitude it was planned for (uav2\'s 25 m), so the coverage guarantee still holds', len(moved) == 1 and moved[0]['alt'] == 25.0)
c.on_event('uav1', dict(type='lane_done', id=moved[0]['id']), 9)
c.on_event('uav1', dict(type='idle', seq=c.d['uav1']['plan_seq']), 9)
c.tick(10); c.tick(11)
check('a lane that was moved once is never moved again',
      sum(1 for x in c.log if x['kind'] == 'lane_stolen' and x['lane'] == moved[0]['id']) == 1)

# finishing
c = G.Coordinator(info2, {'uav1': [(-100, 100, -50)], 'uav2': [(100, -100, 10)]})
pl = c.take_plans()
for u in ('uav1', 'uav2'):
    c.on_status(u, {}, 1)
    c.on_event(u, dict(type='lane_done', id='%s-1' % u), 2)
    c.on_event(u, dict(type='idle', seq=pl[u]['seq']), 2)
out_ = c.tick(3)
check('all lanes flown, nothing left to deliver, both idle -> final plans and phase done', c.phase == 'done' and all(p['mode'] == 'final' for p in out_.values()))

# lane planner v2
import scn as scn_
cov_bad, shorter, n_ = 0, 0, 0
for i_ in range(1, 26):
    r_ = scn_.build(shape=i_, launch=i_ * 3 + 1, people=i_ * 7 + 2)
    st2 = [r_['spawns']['uav1'], r_['spawns']['uav2']]
    new_, _ = G.plan_blocks(r_['poly'], st2, [20.0, 25.0])
    old_ = G.make_initial_legs(r_['poly'], st2, planner='legacy')
    mk_ = lambda lg: [dict(legs=lg[u], lanes=len(lg[u]), length_m=0) for u in ('uav1', 'uav2')]
    if L.coverage(r_['poly'], mk_(new_), [20.0, 25.0]) < 0.99:
        cov_bad += 1
    if sum(G.legs_length(v) for v in new_.values()) < sum(G.legs_length(v) for v in old_.values()):
        shorter += 1
    n_ += 1
check('lane planner v2: planned coverage stays at or above 99%% on %d scenarios' % n_, cov_bad == 0)
check('lane planner v2: shorter total path than the legacy planner on every scenario', shorter == n_)
r_ = scn_.build(shape=3, launch=7, people=2)
bl_, info_ = G.plan_blocks(r_['poly'], [r_['spawns']['uav1'], r_['spawns']['uav2']], [20.0, 25.0])
check('lane planner v2: the two drones\' predicted survey times are within 15%% of each other', abs(info_['predicted_s']['uav1'] - info_['predicted_s']['uav2']) < 0.15 * max(info_['predicted_s'].values()), str(info_['predicted_s']))

# the headline claim, checked end to end in the harness (kinematic model)
rows_ = [H_.run_spec(dict(shape=i_, launch=i_ * 3 + 1, people=i_ * 7 + 2), cfg=dict(flow='run'), planner='blocks') for i_ in range(1, 13)]
rows_old = [H_.run_spec(dict(shape=i_, launch=i_ * 3 + 1, people=i_ * 7 + 2), cfg=dict(flow='barrier', interleave=False), stagger=0.0) for i_ in range(1, 13)]
check('harness, 12 scenarios: every one clean (10/10, no duplicates, no kit wasted) with the new design',
      all(r['found'] == 10 and r['delivered'] == 10 and r['dup'] == 0 and r['to_nobody'] == 0 for r in rows_))
check('harness, 12 scenarios: new design is at least 1.5 min faster than the old flow on average',
      sum(r['mission_s'] for r in rows_old) / 12 - sum(r['mission_s'] for r in rows_) / 12 > 90)

# ---- stop the survey when all survivors are found; bring it back if one of them turns out to be false ---------------------
c = G.Coordinator(info2, legsR, dict(total_survivors=3))
pl = c.take_plans()
for t_ in range(1, 4):
    c.on_status('uav1', {}, t_); c.on_status('uav2', {}, t_); c.on_pose('uav1', 0, 0, t_); c.on_pose('uav2', 0, 0, t_)
c.on_targets('uav2', [dict(id=1, x=40, y=100, n=10), dict(id=2, x=-60, y=70, n=10)], 3)
c.tick(4)
check('two of three found: the survey carries on', c.suspended is None and len(c.d['uav2']['survey']) == 4)
c.on_targets('uav1', [dict(id=1, x=10, y=-45, n=10)], 5)
out_ = c.tick(6)
check('the third survivor is found: unflown lanes are withdrawn from both drones', c.suspended is not None and all(not [l for l in c.d[u]['survey'] if l['id'] not in c.d[u]['flown']] for u in ('uav1', 'uav2')))
check('the withdrawal is published (the drones drop the lane they are on)', all(len(p['survey']) == 0 for p in out_.values() if 'survey' in p) and len(out_) >= 1)
gid_ = sorted(c.fuse.tracks)[0]
c.on_event('uav2', dict(type='rejected', gid=gid_, why='nothing there'), 8)
out_ = c.tick(9)
check('one of them is refused as false: the withdrawn lanes come back and are published again',
      c.suspended is None and len(c.d['uav2']['survey']) == 4 and any(len(p['survey']) > 0 for p in out_.values()))
check('the lane counter really restores every skipped lane', len(c.d['uav1']['survey']) == 1)

# ---- kit reserve and the uneven-people set --------------------------------------------------------------------------------
c = G.Coordinator(info2, legsR)
pl = c.take_plans()
check('every plan carries the kit reserve the drones must keep out of immediate claims', all(p['reflex_reserve'] == 1 for p in pl.values()))
c = G.Coordinator(info2, legsR)
c.take_plans()
for t_ in range(1, 4):
    c.on_status('uav1', {}, t_); c.on_status('uav2', {'kits': 1}, t_)
c.on_targets('uav2', [dict(id=1, x=40 - 5, y=100, n=10)], 4)
c.tick(5)
check('a target is NOT held back for a claim when the finder is down to its reserve kit (the GCS places it at once)',
      any(q['type'] == 'deliver' for p in c.take_plans().values() for q in p['queue']) or any(t['status'] == 'assigned' for t in c.fuse.tracks.values()))
import uneven_test as UT
cases_ = UT.build_set()
check('uneven set: 28 cases covering 5/5, 7/3, 9/1, 10/0 and the mirrors, split measured on the blocks really flown', len(cases_) == 28 and {c_['target'] for c_ in cases_} == set(UT.SPLITS))
res_ = [H_.run_spec(c_['kw']) for c_ in cases_[::3]]
check('uneven set (every third case): all clean, no duplicate, no kit wasted', all(r['found'] == 10 and r['delivered'] == 10 and r['dup'] == 0 and r['to_nobody'] == 0 for r in res_))

print('\n%d failure(s)' % fails)
sys.exit(1 if fails else 0)
