#!/usr/bin/env python3
"""Write Mission Planner waypoint files that mark survivors, detections and release points on the map.

  mp_export.py ~/rescueswarm_sim/scenarios/rand_7        -> survivors.waypoints (+ area.poly)
  mp_export.py ~/rescueswarm_sim/runs/<a run folder>     -> survivors, found_uav1/2, released_uav1/2

Files go to <folder>/mp/. In Mission Planner: Flight Plan tab > Load WP File. Point N in the file is marker N on the map:
survivors.waypoints marker N = human_N; found_uavX marker N = that drone's Nth confirmed detection.
Mission Planner shows one mission at a time, so load one file, look, load the next. Never press "Write WPs".
"""
import csv, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L

D = os.path.expanduser(sys.argv[1]) if len(sys.argv) > 1 else sys.exit(__doc__)
OUT = os.path.join(D, 'mp')
os.makedirs(OUT, exist_ok=True)


def write_points(name, pts):
    hl, hn = L.enu_to_ll(0, 0)
    rows = ['QGC WPL 110', '0\t1\t0\t16\t0\t0\t0\t0\t%.7f\t%.7f\t0\t1' % (hl, hn)]
    for x, y in pts:
        lat, lon = L.enu_to_ll(x, y)
        rows.append('%d\t0\t3\t16\t0\t0\t0\t0\t%.7f\t%.7f\t0\t1' % (len(rows) - 1, lat, lon))
    open(os.path.join(OUT, name), 'w').write('\n'.join(rows) + '\n')
    print('  %-26s %2d markers' % (name, len(pts)))


def rows(fn):
    p = os.path.join(D, fn)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


wp = os.path.join(D, 'world.sdf')
if os.path.exists(os.path.join(D, 'scenario.json')):
    sc = L.load_json(os.path.join(D, 'scenario.json'))
    spawns = {u: tuple(v) for u, v in sc['spawns'].items()}
    humans = [(h['x'], h['y']) for h in sc['humans']]
    poly = [tuple(p) for p in sc['polygon']]
    L.write_poly(os.path.join(OUT, 'area.poly'), poly)
else:
    if not os.path.exists(wp):
        wp = os.path.expanduser('~/ardupilot_gazebo/worlds/iris_runway.sdf')
    spawns, hs = L.read_world(open(wp).read())
    humans = [(h['x'], h['y']) for h in hs]
print('%s:' % D)
write_points('survivors.waypoints', humans)
for u, (ox, oy) in spawns.items():
    det = [(float(r['x']) + ox, float(r['y']) + oy) for r in rows('detections_%s.csv' % u) if r['confirmed'] == '1']
    rel = [(float(r['rel_x']) + ox, float(r['rel_y']) + oy) for r in rows('deliveries_%s.csv' % u)]
    if det:
        write_points('found_%s.waypoints' % u, det)
    if rel:
        write_points('released_%s.waypoints' % u, rel)
print('wrote to %s' % OUT)
