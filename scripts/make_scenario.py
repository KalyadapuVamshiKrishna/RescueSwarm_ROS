#!/usr/bin/env python3
"""Build a complete runnable scenario from THREE independent controls: area shape, launch point, people.
The launch point is always OUTSIDE the area; there are always 10 survivors unless you say otherwise.

  make_scenario.py --shape 3 --launch 7 --people 2 --out ~/rescueswarm_sim/scenarios/s3_l7_p2
  make_scenario.py --spec "shape=3,launch=7,people=2,dist=120,bearing=270,layout=clustered" --out ...
  make_scenario.py --shape 3 --launch 7 --people 5            # change ONLY the people: same area, same launch point

Each seed drives only its own axis (see scn.py). Give dist / bearing explicitly to pin the launch point:
  --dist 120 --bearing 270   = the launch grid is 120 m from the nearest edge, with the area lying to the west of it.

Writes (same files as place_humans.py): scenario.json scenario.kml world.sdf plan_uav*.waypoints area.poly preview.svg
"""
import argparse
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L
import scn
import place_humans


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--spec', default=None, help='all controls as one string: shape=3,launch=7,people=2,dist=120,bearing=270,layout=clustered')
    g = ap.add_argument_group('area shape'); g.add_argument('--shape', type=int); g.add_argument('--area-ha', type=float)
    g.add_argument('--irr', type=float, help='outline irregularity 0-1.3 (default: drawn from the shape seed)')
    g.add_argument('--stretch', type=float, help='max aspect stretch 1-1.9 (default: drawn from the shape seed)')
    g = ap.add_argument_group('launch point (always outside the area)'); g.add_argument('--launch', type=int)
    g.add_argument('--dist', type=float, help='metres from the launch grid to the nearest edge of the area')
    g.add_argument('--dist-min', type=float); g.add_argument('--dist-max', type=float)
    g.add_argument('--bearing', type=float, help='direction from the launch point to the area, degrees clockwise from north')
    g = ap.add_argument_group('people'); g.add_argument('--people', type=int); g.add_argument('--n', type=int)
    g.add_argument('--layout', choices=['uniform', 'clustered']); g.add_argument('--min-spacing', type=float); g.add_argument('--edge-margin', type=float)
    ap.add_argument('--drones', type=int, default=2); ap.add_argument('--lane', type=float, default=L.LANE_M)
    ap.add_argument('--base-world', default=None); ap.add_argument('--out', required=True); ap.add_argument('--name', default=None)
    A = ap.parse_args()

    kw = scn.parse_spec(A.spec) if A.spec else {}
    for k in ('shape', 'launch', 'people', 'n', 'layout', 'min_spacing', 'edge_margin', 'area_ha', 'irr', 'stretch', 'dist', 'dist_min', 'dist_max', 'bearing'):
        v = getattr(A, k)
        if v is not None:
            kw[k] = v
    try:
        r = scn.build(**kw)
    except ValueError as e:
        raise SystemExit('ERROR: ' + str(e))
    poly, humans, spawns, meta = r['poly'], r['humans'], r['spawns'], r['meta']

    out = os.path.expanduser(A.out)
    os.makedirs(out, exist_ok=True)
    name = A.name or os.path.basename(out.rstrip('/'))
    base = place_humans.find_base_world(A.base_world)
    base_text = open(base).read()
    starts = [spawns['uav%d' % (i + 1)] for i in range(A.drones)]
    alts = [L.DEFAULT_ALTS.get('uav%d' % (i + 1), 20.0 + 5 * i) for i in range(A.drones)]
    import gcs_core as G
    legs = G.make_initial_legs(poly, starts, A.lane, planner='blocks', alts=alts) if A.drones == 2 else None
    if legs:
        plans = [dict(legs=legs['uav%d' % (i + 1)], lanes=len(legs['uav%d' % (i + 1)]), length_m=G.legs_length(legs['uav%d' % (i + 1)])) for i in range(2)]
    else:
        plans = L.plan_all(poly, A.drones, A.lane, L.OVERSHOOT_M, starts)
    cov = L.coverage(poly, plans, alts)
    outside = L.outside_fraction(poly, plans)
    ylane = [(y, i) for i, p in enumerate(plans) for _, _, y in p['legs']]
    share = [0] * A.drones
    for h in humans:
        share[min(ylane, key=lambda t: abs(t[0] - h['y']))[1]] += 1
    st = scn.shape_stats(poly)
    area = L.poly_area(poly)

    world, removed = L.make_world(base_text, humans, '(%s)' % meta['spec'], spawns)
    open(os.path.join(out, 'world.sdf'), 'w').write(world)
    L.write_scenario_kml(os.path.join(out, 'scenario.kml'), name, poly, humans, plans, spawns)
    L.write_poly(os.path.join(out, 'area.poly'), poly)
    L.write_area_kml(os.path.join(out, 'area.kml'), name, poly)
    for i, p in enumerate(plans):
        L.write_waypoints(os.path.join(out, 'plan_uav%d.waypoints' % (i + 1)), p, alts[i])
    L.write_svg(os.path.join(out, 'preview.svg'), '%s: %s' % (name, meta['spec']), poly, humans, plans, spawns)
    json.dump({'name': name, 'created': time.strftime('%Y-%m-%d %H:%M:%S'), 'axes': meta,
               'home': {'lat': L.HOME_LAT, 'lon': L.HOME_LON},
               'spawns': {u: list(v) for u, v in spawns.items()},
               'launch': dict(grid_ft=L.LAUNCH_GRID_FT, seed=str(meta['launch']), radius_m=round(L.DRONE_RADIUS_M, 4)),
               'area_m2': round(area, 1), 'polygon': poly, 'humans': humans,
               'plan': {'count': A.drones, 'lane_m': A.lane, 'overshoot_m': L.OVERSHOOT_M, 'alts': {'uav%d' % (i + 1): a for i, a in enumerate(alts)}},
               'checks': {'planned_coverage_pct': round(cov * 100, 2), 'path_outside_area_pct': round(outside * 100, 1),
                          'path_km': [round(p['length_m'] / 1000, 2) for p in plans], 'survivors_per_drone': share,
                          'launch_outside': not L.point_in_poly(0.0, 0.0, poly), 'launch_dist_m': meta['dist'],
                          'compactness': round(st['compactness'], 3), 'aspect': round(st['aspect'], 2), 'axis_deg': round(st['axis_deg'], 1)},
               'humans_params': {'n': meta['n'], 'layout': meta['layout'], 'min_spacing': meta['min_spacing'], 'edge_margin': meta['edge_margin'], 'home_clear': 0}},
              open(os.path.join(out, 'scenario.json'), 'w'), indent=1)

    x0, y0, x1, y1 = L.bounds(poly)
    print('%s  [%s]' % (name, meta['spec']))
    print('  AREA   : %.2f ha, %.0f x %.0f m box, compactness %.2f, aspect %.2f (long axis %+.0f deg from east)'
          % (area / 1e4, x1 - x0, y1 - y0, st['compactness'], st['aspect'], st['axis_deg']))
    print('  LAUNCH : OUTSIDE the area, %.0f m from its nearest edge, area lies %.0f deg (%s); drones at %s'
          % (meta['dist'], meta['bearing'], 'NESW'[int(((meta['bearing'] + 45) % 360) // 90)],
             '  '.join('%s (%.2f, %.2f)' % (u, x, y) for u, (x, y) in spawns.items())))
    print('  PEOPLE : %d survivors (%s), min spacing %.0f m; per drone lane block %s' % (len(humans), meta['layout'], meta['min_spacing'], share))
    for i, p in enumerate(plans):
        print('  uav%d: %d lanes, %.2f km, ~%.1f min flying at %.1f m/s' % (i + 1, p['lanes'], p['length_m'] / 1000, p['length_m'] / L.CRUISE_MS / 60, L.CRUISE_MS))
    print('  planned coverage %.1f%%; path outside the area %.1f%%' % (cov * 100, outside * 100))
    if cov < 0.99:
        print('  WARNING: coverage below 99%')
    print('wrote %s' % out)


if __name__ == '__main__':
    main()
