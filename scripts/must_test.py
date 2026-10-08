#!/usr/bin/env python3
"""Choose the MUST-TEST scenarios over the three axes (area shape, launch point, people) automatically.

  python3 must_test.py                  # builds the plan, flies every case through the harness, writes the files below
  python3 must_test.py --screen 400     # screen more random scenarios when hunting for worst cases

Design (so a small set still covers what can go wrong):
  levels   SHAPE  compact | elongated east-west | elongated north-south | lumpy (bays and lobes)
           LAUNCH DISTANCE from the area's nearest edge: near 15 m | mid 100 m | far 250 m   (always OUTSIDE the area)
           LAUNCH DIRECTION the area lies north | east | south | west of the launch point
           PEOPLE 10 survivors: uniform | clustered | one-sided (almost all in one drone's lane block)
  cover    a greedy PAIRWISE covering array: every pair of levels from different factors appears in at least one case
           (the usual way to test combinations without the full 144-case product)
  worst    the slowest and the most lopsided scenarios found by screening a few hundred random draws
  tiers    1 = smoke (every single level at least once), 2 = all pairwise cases, 3 = tier 2 + worst cases

Writes: must_test.csv, must_test_batch.sh (tier 1/2/3 Gazebo batches + three fault runs).
Every case is a `gen:` spec, so nothing needs building beforehand: start_swarm.sh makes the map when it is first used.
"""
import argparse
import csv
import itertools
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L
import scn
import make_area
import place_humans
import sim_harness as H

SHAPES = {
    'compact':    lambda s: s['compactness'] >= 0.75 and s['aspect'] <= 1.25,
    'elong_EW':   lambda s: s['aspect'] >= 1.6 and abs(s['axis_deg']) <= 30,
    'elong_NS':   lambda s: s['aspect'] >= 1.6 and abs(s['axis_deg']) >= 60,
    'lumpy':      lambda s: s['compactness'] <= 0.6,
}
SHAPE_PARAMS = {'lumpy': dict(irr=1.3)}      # extra controls that define a level (a lumpy outline needs high irregularity)
DISTS = {'near': 15.0, 'mid': 100.0, 'far': 250.0}
# bearing = direction from the launch point to the area
DIRS = {'area_N': 0.0, 'area_E': 90.0, 'area_S': 180.0, 'area_W': 270.0}
PEOPLE = {'uniform': ('uniform', lambda im: im <= 0.3), 'clustered': ('clustered', lambda im: 0.3 < im < 0.8),
          'one_sided': ('clustered', lambda im: im >= 0.8)}
FACTORS = {'shape': list(SHAPES), 'dist': list(DISTS), 'dir': list(DIRS), 'people': list(PEOPLE)}


def lane_shares(poly, humans):
    plans = L.plan_all(poly, 2, L.LANE_M, L.OVERSHOOT_M, [(0.0, 0.0), (0.0, 0.0)])
    ylane = [(y, i) for i, p in enumerate(plans) for _, _, y in p['legs']]
    sh = [0, 0]
    for h in humans:
        sh[min(ylane, key=lambda t: abs(t[0] - h['y']))[1]] += 1
    return sh


def shape_pool(per_level=4, limit=2500):
    """Shape seeds for each level, found by scanning seeds (the shape seed alone decides the outline)."""
    pool = {k: [] for k in SHAPES}
    for seed in range(1, limit):
        if all(len(v) >= per_level for v in pool.values()):
            break
        for k, f in SHAPES.items():
            if len(pool[k]) >= per_level:
                continue
            try:
                r = scn.build(shape=seed, launch=1, people=1, dist=100.0, bearing=0.0, **SHAPE_PARAMS.get(k, {}))
            except ValueError:
                continue
            if f(scn.shape_stats(r['poly'])):
                pool[k].append(seed)
    for k, v in pool.items():
        if not v:
            raise SystemExit('no shape seed found for level %s in 1..%d' % (k, limit))
    return pool


def people_seed(shape_seed, level, shape_level, start=1, limit=400):
    layout, ok = PEOPLE[level]
    for ps in range(start, start + limit):
        try:
            r = scn.build(shape=shape_seed, launch=1, people=ps, dist=100.0, bearing=0.0, layout=layout, **SHAPE_PARAMS.get(shape_level, {}))
        except ValueError:
            continue
        sh = lane_shares(r['poly'], r['humans'])
        if ok(abs(sh[0] - sh[1]) / 10.0):
            return ps, layout
    raise SystemExit('no people seed gives level %s on shape %d' % (level, shape_seed))


def pairwise(factors):
    names = list(factors)
    combos = list(itertools.product(*[factors[n] for n in names]))
    pairs = lambda c: {((i, c[i]), (j, c[j])) for i in range(len(c)) for j in range(i + 1, len(c))}
    need = set().union(*[pairs(c) for c in combos])
    chosen = []
    while need:
        best = max(combos, key=lambda c: len(pairs(c) & need))
        chosen.append(best)
        need -= pairs(best)
    return names, chosen


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--screen', type=int, default=300, help='random scenarios to screen for worst cases (default 300)')
    ap.add_argument('--worst', type=int, default=3, help='worst cases to add (default 3)')
    ap.add_argument('--out', default='.')
    A = ap.parse_args()

    pool = shape_pool()
    print('shape seeds per level:', {k: v for k, v in pool.items()})
    names, combos = pairwise(FACTORS)
    print('pairwise cover: %d cases for %d factors (full product would be %d)' % (len(combos), len(names), math.prod(len(v) for v in FACTORS.values())))
    used = {k: 0 for k in SHAPES}
    cases = []
    for idx, combo in enumerate(combos, 1):
        lv = dict(zip(names, combo))
        ss = pool[lv['shape']][used[lv['shape']] % len(pool[lv['shape']])]
        used[lv['shape']] += 1
        ps, layout = people_seed(ss, lv['people'], lv['shape'], start=1 + 7 * idx)
        spec = dict(shape=ss, launch=100 + idx, people=ps, dist=DISTS[lv['dist']], bearing=DIRS[lv['dir']], layout=layout, **SHAPE_PARAMS.get(lv['shape'], {}))
        cases.append(dict(kind='pairwise', levels=lv, spec=spec))

    # worst cases: screen random draws over all three axes (distance 10-300 m, any direction)
    rng = random.Random(777)
    screened = []
    for _ in range(A.screen):
        spec = dict(shape=rng.randint(1, 5000), launch=rng.randint(1, 5000), people=rng.randint(1, 5000),
                    layout=rng.choice(['uniform', 'clustered']))
        try:
            r = H.run_spec(spec)
        except ValueError:
            continue
        screened.append((r['mission_s'], r, spec))
    screened.sort(key=lambda t: -t[0])
    for t, r, spec in screened[:A.worst]:
        m = r['meta']
        cases.append(dict(kind='worst', levels=dict(shape='random', dist='%.0f m' % m['dist'], dir='%.0f deg' % m['bearing'], people=m['layout']),
                          spec=dict(spec, dist=m['dist_req'], bearing=m['bearing'])))

    rows = []
    for i, c in enumerate(cases, 1):
        r = H.run_spec(c['spec'])
        sh = lane_shares(r['poly'], r['humans'])
        st = scn.shape_stats(r['poly'])
        c.update(result=r, shares=sh, stats=st)
        rows.append(dict(case='c%02d' % i, kind=c['kind'], shape_level=c['levels']['shape'], dist_level=c['levels']['dist'], dir_level=c['levels']['dir'],
                         people_level=c['levels']['people'], spec=r['meta']['spec'],
                         launch_dist_m=r['meta']['dist'], bearing=r['meta']['bearing'], compactness=round(st['compactness'], 2),
                         aspect=round(st['aspect'], 2), axis_deg=round(st['axis_deg']), split='%d/%d' % tuple(sh),
                         pred_transit_s=round(r['transit_in_s']), pred_survey_min=round(r['barrier_s'] / 60, 1),
                         pred_mission_min=round(r['mission_s'] / 60, 1), pred_reloads=r['reloads'],
                         harness_ok=int(r['found'] == 10 and r['delivered'] == 10 and r['dup'] == 0)))
    out = os.path.expanduser(A.out)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'must_test.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    # tiers: smoke = a small set of cases that together show every single level
    pw = [i for i, c in enumerate(cases) if c['kind'] == 'pairwise']
    need = {(f, v) for f, vs in FACTORS.items() for v in vs}
    smoke = []
    while need and len(smoke) < 8:
        best = max(pw, key=lambda i: len({(f, cases[i]['levels'][f]) for f in FACTORS} & need))
        smoke.append(best)
        need -= {(f, cases[best]['levels'][f]) for f in FACTORS}
    tier = lambda ids: ' '.join('"gen:%s"' % cases[i]['result']['meta']['spec'] for i in ids)
    worst = [i for i, c in enumerate(cases) if c['kind'] == 'worst']
    # three fault runs on the three most different pairwise cases: far/one-sided, near/compact, mid/lumpy
    def pick(pred):
        return next((i for i in pw if pred(cases[i]['levels'])), pw[0])
    faults = [pick(lambda l: l['dist'] == 'far' and l['people'] == 'one_sided'),
              pick(lambda l: l['dist'] == 'near' and l['shape'] == 'compact'),
              pick(lambda l: l['dist'] == 'mid' and l['shape'] == 'lumpy')]
    spec_of = lambda i: 'gen:%s' % cases[i]['result']['meta']['spec']
    with open(os.path.join(out, 'must_test_batch.sh'), 'w') as fh:
        fh.write('#!/bin/bash\n# Gazebo batches for the must-test set. Generated by must_test.py. Each map takes about 10-15 min.\n'
                 '# usage: must_test_batch.sh [1|2|3|faults]\nB=~/rescueswarm_sim/scripts/batch.sh\n'
                 'case "${1:-1}" in\n'
                 '  1) $B %s ;;                              # tier 1: smoke, %d maps\n' % (tier(smoke), len(smoke)) +
                 '  2) $B %s ;;                              # tier 2: every pair of levels, %d maps\n' % (tier(pw), len(pw)) +
                 '  3) $B %s ;;                              # tier 3: tier 2 + worst cases\n' % (tier(pw + worst)) +
                 '  faults)\n'
                 '    S=~/rescueswarm_sim/scripts/start_swarm.sh\n'
                 '    $S rescueswarm_12s.parm 20 mission "%s" uav2:mission@150      # failure during the survey\n' % spec_of(faults[0]) +
                 '    $S rescueswarm_12s.parm 20 mission "%s" uav1:mission@400      # failure during the deliveries\n' % spec_of(faults[1]) +
                 '    $S rescueswarm_12s.parm 20 mission "%s" uav2:mavros@200       # position feed lost\n' % spec_of(faults[2]) +
                 '    ;;\nesac\n')
    os.chmod(os.path.join(out, 'must_test_batch.sh'), 0o755)

    print('\n%-4s %-8s %-9s %-5s %-7s %-10s %6s %7s %5s %6s %8s %7s %6s' % ('case', 'kind', 'shape', 'dist', 'dir', 'people', 'dist_m', 'bear', 'aspct', 'split', 'transit', 'mission', 'reload'))
    for r in rows:
        print('%-4s %-8s %-9s %-5s %-7s %-10s %6.0f %7.0f %5.2f %6s %7ds %6.1fm %6d' % (
            r['case'], r['kind'], r['shape_level'], r['dist_level'], r['dir_level'], r['people_level'], r['launch_dist_m'], r['bearing'],
            r['aspect'], r['split'], r['pred_transit_s'], r['pred_mission_min'], r['pred_reloads']))
    print('\ntier 1 (smoke): %d maps | tier 2: %d maps | tier 3: %d maps | fault runs: 3' % (len(smoke), len(pw), len(pw) + len(worst)))
    print('harness predicts every case completes: %d/%d' % (sum(r['harness_ok'] for r in rows), len(rows)))
    print('wrote must_test.csv and must_test_batch.sh in %s' % out)


if __name__ == '__main__':
    main()
