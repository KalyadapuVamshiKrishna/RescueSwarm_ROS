#!/usr/bin/env python3
"""Uneven-people test set: survivors split unevenly between the two drones' lane blocks (5/5, 7/3, 9/1, 10/0 and mirrors),
across four area shapes. The split is measured on the blocks the planner really flies (plan_blocks), not on a guess.

  python3 uneven_test.py                 # build, fly every case through the harness, print a table, write uneven_test.csv and uneven_batch.sh
"""
import argparse, csv, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L
import scn
import gcs_core as G
import must_test as MT
import sim_harness as H

SPLITS = [(5, 5), (7, 3), (3, 7), (9, 1), (1, 9), (10, 0), (0, 10)]
BEARINGS = [0.0, 90.0, 180.0, 270.0]


def actual_split(poly, humans, spawns):
    legs, _ = G.plan_blocks(poly, [spawns['uav1'], spawns['uav2']], [20.0, 25.0])
    ylane = [(y, u) for u, lg in legs.items() for _, _, y in lg]
    sh = {'uav1': 0, 'uav2': 0}
    for h in humans:
        sh[min(ylane, key=lambda t: abs(t[0] - h['y']))[1]] += 1
    return sh['uav1'], sh['uav2']


def find_case(shape_seed, target, launch, dist, bearing, extra, limit=900):
    for ps in range(1, limit):
        for layout in (('uniform', 'clustered') if target == (5, 5) else ('clustered',)):
            try:
                r = scn.build(shape=shape_seed, launch=launch, people=ps, dist=dist, bearing=bearing, layout=layout, **extra)
            except ValueError:
                continue
            if actual_split(r['poly'], r['humans'], r['spawns']) == target:
                return ps, layout, r
    return None


def build_set():
    pool = MT.shape_pool(per_level=1)
    cases = []
    for si, (level, seeds) in enumerate(pool.items()):
        for ti, target in enumerate(SPLITS):
            extra = MT.SHAPE_PARAMS.get(level, {})
            found = find_case(seeds[0], target, 200 + 10 * si + ti, 100.0, BEARINGS[(si + ti) % 4], extra)
            if found:
                ps, layout, r = found
                cases.append(dict(level=level, target=target, spec=r['meta']['spec'], kw=scn.parse_spec(r['meta']['spec'])))
    return cases


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default='.')
    A = ap.parse_args()
    cases = build_set()
    print('built %d uneven cases' % len(cases))
    rows = []
    for c in cases:
        r = H.run_spec(c['kw'])
        rows.append(dict(shape=c['level'], split='%d/%d' % c['target'], spec=c['spec'], mission_min=round(r['mission_s'] / 60, 2),
                         deliveries='%d/%d' % tuple(r['per_drone'].values()), reloads=r['reloads'],
                         clean=int(r['found'] == 10 and r['delivered'] == 10 and r['dup'] == 0 and r['to_nobody'] == 0)))
    with open(os.path.join(A.out, 'uneven_test.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(A.out, 'uneven_batch.sh'), 'w') as fh:
        fh.write('#!/bin/bash\n# Gazebo batch for the uneven-people cases (about 10 min each)\n~/rescueswarm_sim/scripts/batch.sh %s\n' % ' '.join('"gen:%s"' % r['spec'] for r in rows))
    os.chmod(os.path.join(A.out, 'uneven_batch.sh'), 0o755)
    by = {}
    for r in rows:
        by.setdefault(r['split'], []).append(r['mission_min'])
    print('%-6s %-5s %-8s %-9s' % ('split', 'n', 'mean min', 'worst'))
    for s in ['5/5', '7/3', '3/7', '9/1', '1/9', '10/0', '0/10']:
        if s in by:
            print('%-6s %-5d %-8.2f %-9.2f' % (s, len(by[s]), sum(by[s]) / len(by[s]), max(by[s])))
    print('all clean: %d/%d | reloads in %d cases' % (sum(r['clean'] for r in rows), len(rows), sum(1 for r in rows if r['reloads'])))
    print('wrote uneven_test.csv, uneven_batch.sh')


if __name__ == '__main__':
    main()
