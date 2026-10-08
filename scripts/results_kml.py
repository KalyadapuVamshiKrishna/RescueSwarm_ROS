#!/usr/bin/env python3
"""Write results.kml for a run folder: search area, true survivors, each drone's detections and release points.
Open it in Mission Planner / Google Earth to see at a glance what was found and where the payloads went.
Usage: results_kml.py <run folder>"""
import csv, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L

H = os.path.expanduser('~')
D = sys.argv[1]
wp = f'{D}/world.sdf' if os.path.exists(f'{D}/world.sdf') else f'{H}/ardupilot_gazebo/worlds/iris_runway.sdf'
spawns, humans = L.read_world(open(wp).read())
poly, name = None, os.path.basename(D.rstrip('/'))
if os.path.exists(f'{D}/scenario.json'):
    sc = L.load_json(f'{D}/scenario.json')
    poly = [tuple(p) for p in sc['polygon']]


def rows(fn):
    p = f'{D}/{fn}'
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


det = {u: [('det %s' % r['id'], float(r['x']) + ox, float(r['y']) + oy) for r in rows('detections_%s.csv' % u) if r['confirmed'] == '1']
       for u, (ox, oy) in spawns.items()}
rel = {u: [('%s #%s' % (u, r['id']), float(r['rel_x']) + ox, float(r['rel_y']) + oy) for r in rows('deliveries_%s.csv' % u)]
       for u, (ox, oy) in spawns.items()}
L.write_results_kml(f'{D}/results.kml', name, poly, humans, det, rel, spawns)
print('wrote %s/results.kml (%d survivors, %d detections, %d releases)'
      % (D, len(humans), sum(map(len, det.values())), sum(map(len, rel.values()))))
