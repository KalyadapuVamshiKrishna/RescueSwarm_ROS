#!/usr/bin/env python3
"""Place survivors at random inside a KML polygon and build a complete, runnable scenario.

  place_humans.py scenarios/rand_7/area.kml --seed 3
  place_humans.py my_area.kml --n 12 --layout clustered --out scenarios/my_test

Works on the polygon from make_area.py or on any polygon you draw in Google Earth or Mission Planner and
export as KML. A polygon centred far from the simulator's home (Canberra) is recentred automatically.

Writes into the output folder:
  scenario.json          polygon, survivors, plan settings and checks (read by the mission and scoring)
  scenario.kml           polygon + survivors + launch points + planned survey lanes (open in Mission Planner / Google Earth)
  world.sdf              the Gazebo world with these survivors (the base world's humans are replaced)
  plan_uav1.waypoints    Mission Planner waypoint files showing each drone's planned lanes (Flight Plan > Load WP File)
  plan_uav2.waypoints
  area.poly              Mission Planner polygon file
  preview.svg            picture of it all (open in any browser)
"""
import argparse
import json
import math
import os
import random
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L


def find_base_world(arg):
    for p in ([arg] if arg else []) + ['~/rescueswarm_sim/worlds/iris_runway.sdf', '~/ardupilot_gazebo/worlds/iris_runway.sdf']:
        p = os.path.expanduser(p)
        if os.path.exists(p):
            return p
    raise SystemExit('base world not found; pass --base-world PATH')


def place(poly, n, rng, min_spacing, edge_margin, clear, spawns, layout):
    x0, y0, x1, y1 = L.bounds(poly)
    ok = lambda x, y: (L.point_in_poly(x, y, poly) and L.dist_to_boundary(x, y, poly) >= edge_margin
                       and all(math.dist((x, y), s) >= clear for s in spawns.values()))
    centres = []
    if layout == 'clustered':
        while len(centres) < rng.randint(2, 3):
            cx, cy = rng.uniform(x0, x1), rng.uniform(y0, y1)
            if L.point_in_poly(cx, cy, poly):
                centres.append((cx, cy))
    pts = []
    for _ in range(80000):
        if len(pts) == n:
            break
        if centres:
            cx, cy = rng.choice(centres)
            x, y = rng.gauss(cx, 35.0), rng.gauss(cy, 35.0)
        else:
            x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
        if ok(x, y) and all(math.dist((x, y), q) >= min_spacing for q in pts):
            pts.append((round(x, 2), round(y, 2)))
    if len(pts) < n:
        raise SystemExit('only placed %d of %d survivors; lower --n, --min-spacing or --edge-margin' % (len(pts), n))
    return [{'name': 'human_%d' % (i + 1), 'x': x, 'y': y, 'yaw': round(rng.uniform(0, 2 * math.pi), 3)}
            for i, (x, y) in enumerate(pts)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('kml', help='KML file containing the search-area polygon')
    ap.add_argument('--n', type=int, default=10, help='number of survivors (default 10)')
    ap.add_argument('--seed', type=int, default=1, help='seed for the survivor positions (default 1)')
    ap.add_argument('--layout', choices=['uniform', 'clustered'], default='uniform',
                    help='clustered = 2-3 groups, which loads one drone much more than the other')
    ap.add_argument('--min-spacing', type=float, default=10.0, help='minimum distance between survivors, m (default 10)')
    ap.add_argument('--edge-margin', type=float, default=3.0, help='minimum distance from the area edge, m (default 3)')
    ap.add_argument('--home-clear', type=float, default=20.0, help='minimum distance from both launch points, m (default 20)')
    ap.add_argument('--drones', type=int, default=2, help='drones sharing the survey (default 2)')
    ap.add_argument('--lane', type=float, default=L.LANE_M, help='lane spacing, m (default 30)')
    ap.add_argument('--recenter', choices=['auto', 'yes', 'no'], default='auto',
                    help='move a polygon that is far from the simulator home onto it (default auto: if > 3 km away)')
    ap.add_argument('--offset', type=float, default=0.0, help='with recentring: distance of the area centre from launch, m')
    ap.add_argument('--bearing', type=float, default=0.0, help='with recentring: direction of that offset, deg clockwise from north')
    ap.add_argument('--launch-grid-ft', type=float, default=L.LAUNCH_GRID_FT, help='side of the square launch grid, ft (default 12)')
    ap.add_argument('--launch-seed', default=None, help='seed for the launch positions inside the grid (default: the --seed value)')
    ap.add_argument('--fixed-launch', action='store_true', help='keep the base world launch points (0,0) and (5,0) instead of a random draw in the grid')
    ap.add_argument('--base-world', default=None, help='base world SDF (default ~/rescueswarm_sim/worlds/iris_runway.sdf)')
    ap.add_argument('--out', default=None, help='output folder (default: the KML\'s own folder)')
    ap.add_argument('--name', default=None)
    A = ap.parse_args()

    kml = os.path.expanduser(A.kml)
    out = os.path.expanduser(A.out or os.path.dirname(os.path.abspath(kml)))
    os.makedirs(out, exist_ok=True)
    name = A.name or os.path.basename(out.rstrip('/'))

    ring = L.read_kml_ring(kml)
    poly = L.ring_to_enu(ring)
    cx, cy = L.poly_centroid(poly)
    if A.recenter == 'yes' or (A.recenter == 'auto' and math.hypot(cx, cy) > 3000):
        clat = sum(r[0] for r in ring) / len(ring)
        clon = sum(r[1] for r in ring) / len(ring)
        poly = L.ring_to_enu(ring, clat, clon)               # true shape at the polygon's own latitude
        cx, cy = L.poly_centroid(poly)
        ox, oy = A.offset * math.sin(math.radians(A.bearing)), A.offset * math.cos(math.radians(A.bearing))
        poly = [(round(x - cx + ox, 2), round(y - cy + oy, 2)) for x, y in poly]
        print('recentred the polygon onto the simulator home (it was drawn %.0f km away); shape and area kept' % (math.hypot(*L.ll_to_enu(clat, clon)) / 1000))
    if len(poly) < 3 or not L.is_simple(poly):
        raise SystemExit('the polygon crosses itself or has fewer than 3 corners; fix it in the KML')
    area = L.poly_area(poly)

    base = find_base_world(A.base_world)
    base_text = open(base).read()
    spawns, _ = L.read_world(base_text)
    launch = None
    if not A.fixed_launch:
        launch = dict(grid_ft=A.launch_grid_ft, seed=str(A.launch_seed if A.launch_seed is not None else A.seed), radius_m=round(L.DRONE_RADIUS_M, 4))
        spawns = L.random_launch(launch['seed'], A.launch_grid_ft, n=A.drones)
        print('launch positions inside the %.0f ft grid (seed %s): %s' % (A.launch_grid_ft, launch['seed'], '  '.join('%s (%.2f, %.2f)' % (u, x, y) for u, (x, y) in spawns.items())))
    rng = random.Random('humans-%d' % A.seed)
    humans = place(poly, A.n, rng, A.min_spacing, A.edge_margin, A.home_clear, spawns, A.layout)

    starts = [spawns.get('uav%d' % (i + 1), (0.0, 0.0)) for i in range(A.drones)]
    alts = [L.DEFAULT_ALTS.get('uav%d' % (i + 1), 20.0 + 5 * i) for i in range(A.drones)]
    plans = L.plan_all(poly, A.drones, A.lane, L.OVERSHOOT_M, starts)
    cov = L.coverage(poly, plans, alts)
    outside = L.outside_fraction(poly, plans)
    ylane = [(y, i) for i, p in enumerate(plans) for _, _, y in p['legs']]
    share = [0] * A.drones
    for h in humans:
        share[min(ylane, key=lambda t: abs(t[0] - h['y']))[1]] += 1

    world, removed = L.make_world(base_text, humans, '(seed %d, %s, %s)' % (A.seed, A.layout, name), None if A.fixed_launch else spawns)
    open(os.path.join(out, 'world.sdf'), 'w').write(world)
    L.write_scenario_kml(os.path.join(out, 'scenario.kml'), name, poly, humans, plans, spawns)
    L.write_poly(os.path.join(out, 'area.poly'), poly)
    for i, p in enumerate(plans):
        L.write_waypoints(os.path.join(out, 'plan_uav%d.waypoints' % (i + 1)), p, alts[i])
    L.write_svg(os.path.join(out, 'preview.svg'), '%s: %d survivors, %s layout' % (name, len(humans), A.layout), poly, humans, plans, spawns)
    json.dump({'name': name, 'created': time.strftime('%Y-%m-%d %H:%M:%S'), 'humans_seed': A.seed,
               'home': {'lat': L.HOME_LAT, 'lon': L.HOME_LON},
               'spawns': {u: list(v) for u, v in spawns.items()}, 'launch': launch, 'area_m2': round(area, 1),
               'polygon': poly, 'humans': humans,
               'plan': {'count': A.drones, 'lane_m': A.lane, 'overshoot_m': L.OVERSHOOT_M,
                        'alts': {'uav%d' % (i + 1): a for i, a in enumerate(alts)}},
               'checks': {'planned_coverage_pct': round(cov * 100, 2), 'path_outside_area_pct': round(outside * 100, 1),
                          'path_km': [round(p['length_m'] / 1000, 2) for p in plans], 'survivors_per_drone': share},
               'humans_params': {'n': A.n, 'layout': A.layout, 'min_spacing': A.min_spacing,
                                 'edge_margin': A.edge_margin, 'home_clear': A.home_clear}},
              open(os.path.join(out, 'scenario.json'), 'w'), indent=1)

    x0, y0, x1, y1 = L.bounds(poly)
    print('%s: area %.3f ha (%.0f x %.0f m box), %d survivors (%s), replaced %d humans in %s'
          % (name, area / 1e4, x1 - x0, y1 - y0, len(humans), A.layout, removed, os.path.basename(base)))
    for i, p in enumerate(plans):
        print('  uav%d: %d lanes, %.2f km, ~%.1f min flying at %.1f m/s, %d survivors in its lanes'
              % (i + 1, p['lanes'], p['length_m'] / 1000, p['length_m'] / L.CRUISE_MS / 60, L.CRUISE_MS, share[i]))
    print('  planned coverage %.1f%% of the area (usable footprint = %d%% of the camera view); path outside the area %.1f%%'
          % (cov * 100, L.EFF * 100, outside * 100))
    if cov < 0.99:
        print('  WARNING: coverage below 99%%; lower --lane or raise the search altitude')
    w = L.ground_warning(base_text, poly)
    if w:
        print('  ' + w)
    print('wrote %s: scenario.json scenario.kml world.sdf plan_uav*.waypoints area.poly preview.svg' % out)


if __name__ == '__main__':
    main()
