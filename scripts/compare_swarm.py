#!/usr/bin/env python3
"""Score a two-drone run in the WORLD frame (each drone's local frame starts at its own spawn point).
Usage: compare_swarm.py [run folder]   (default ~/rescueswarm_sim)
Ground truth comes from <folder>/world.sdf (the exact world that run used), else the default world."""
import csv, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L

H = os.path.expanduser('~')
D = sys.argv[1] if len(sys.argv) > 1 else f'{H}/rescueswarm_sim'
wp = f'{D}/world.sdf'
if not os.path.exists(wp):
    wp = f'{H}/ardupilot_gazebo/worlds/iris_runway.sdf'
ORIG, HUMANS = L.read_world(open(wp).read())
GT = [(h['name'], h['x'], h['y']) for h in HUMANS]
if os.path.exists(f'{D}/scenario.json'):
    sc = L.load_json(f'{D}/scenario.json')
    print('scenario %s: %d survivors, %.1f ha, layout %s' % (sc['name'], len(GT), sc['area_m2'] / 1e4,
          sc.get('humans_params', {}).get('layout', '?')))


def rows(name):
    p = f'{D}/{name}'
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


def nearest(x, y):
    d, n = min((math.hypot(gx - x, gy - y), n) for n, gx, gy in GT)
    return (n, d) if d < 15 else (None, d)


det, fp = {}, []
for u, (ox, oy) in ORIG.items():
    for r in rows(f'detections_{u}.csv'):
        if r['confirmed'] != '1':
            continue
        x, y = float(r['x']) + ox, float(r['y']) + oy
        n, d = nearest(x, y)
        if n:
            det.setdefault(n, []).append((u, d))
        else:
            fp.append((u, round(x, 1), round(y, 1)))
print('== DETECTIONS (world frame)')
print(f"{'survivor':10s} {'found by':12s} {'best err m':>10s}")
errs = []
for n, _, _ in GT:
    hits = det.get(n, [])
    if hits:
        best = min(h[1] for h in hits)
        errs.append(best)
        print(f"{n:10s} {'+'.join(sorted({h[0] for h in hits})):12s} {best:10.2f}")
    else:
        print(f"{n:10s} {'MISSED':12s}")
both = sum(1 for v in det.values() if len({h[0] for h in v}) > 1)
print(f"\nfound {len(det)}/{len(GT)} | seen by both drones: {both} | false positives: {len(fp)} {fp if fp else ''}")
if errs:
    print(f"geolocation (best per survivor): mean {sum(errs)/len(errs):.2f} m, max {max(errs):.2f} m, "
          f"within 1 m: {sum(e <= 1 for e in errs)}/{len(errs)}")
for u in ORIG:
    print(f"  {u}: {sum(1 for v in det.values() if u in {h[0] for h in v})} survivors confirmed")

dl, dfp, derr = {}, [], []
for u, (ox, oy) in ORIG.items():
    for r in rows(f'deliveries_{u}.csv'):
        x, y = float(r['rel_x']) + ox, float(r['rel_y']) + oy
        n, d = nearest(x, y)
        if n:
            dl.setdefault(n, []).append((u, d))
            derr.append(d)
        else:
            dfp.append((u, round(x, 1), round(y, 1)))
if dl or dfp:
    print('\n== DELIVERIES (release point vs true position)')
    for n, _, _ in GT:
        v = dl.get(n, [])
        print(f"{n:10s} " + (', '.join(f'{u} {d:.2f} m' for u, d in v) if v else 'NOT DELIVERED'))
    print(f"\ndelivered {len(dl)}/{len(GT)} | delivered more than once: {sum(1 for v in dl.values() if len(v) > 1)}"
          f" | deliveries to nobody: {len(dfp)}")
    if derr:
        print(f"drop error: mean {sum(derr)/len(derr):.2f} m, max {max(derr):.2f} m, within 1 m: {sum(e <= 1 for e in derr)}/{len(derr)}")
    for u in ORIG:
        print(f"  {u}: {sum(1 for v in dl.values() if u in {h[0] for h in v})} deliveries")
