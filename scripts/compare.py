#!/usr/bin/env python3
import csv, math, os, re, sys
H = os.path.expanduser('~')
world = open(f'{H}/ardupilot_gazebo/worlds/iris_runway.sdf').read()
m = re.search(r'<uri>model://rescueswarm_quad_2</uri>\s*<pose[^>]*>([^<]+)</pose>', world)
sx, sy = 0.0, 0.0   # SITL home = Gazebo world origin
gt  = [(r['name'], float(r['x']) - sx, float(r['y']) - sy)
       for r in csv.DictReader(open(f'{H}/rescueswarm_sim/ground_truth.csv'))]
BOX = float(sys.argv[1]) if len(sys.argv) > 1 else 1e9
gt = [g for g in gt if abs(g[1]) <= BOX and abs(g[2]) <= BOX]
det = [(int(r['id']), float(r['x']), float(r['y']), int(r['hits']))
       for r in csv.DictReader(open(f'{H}/rescueswarm_sim/detections.csv')) if r['confirmed'] == '1']
print(f"{'survivor':10s} {'det':>5s} {'err m':>7s} {'dx':>6s} {'dy':>6s} {'hits':>5s}")
used, errs, dxs, dys = set(), [], [], []
for name, gx, gy in gt:
    c = [(math.hypot(dx-gx, dy-gy), i, dx-gx, dy-gy, h) for i, dx, dy, h in det if i not in used]
    b = min(c, default=None)
    if b and b[0] < 15:
        used.add(b[1]); errs.append(b[0]); dxs.append(b[2]); dys.append(b[3])
        print(f"{name:10s} {b[1]:5d} {b[0]:7.2f} {b[2]:6.2f} {b[3]:6.2f} {b[4]:5d}")
    else:
        print(f"{name:10s} {'MISS':>5s}")
n = len(errs)
if n:
    print(f"\nfound {n}/{len(gt)} | mean err {sum(errs)/n:.2f} m | max {max(errs):.2f} m | "
          f"within 1 m: {sum(e <= 1 for e in errs)}/{n}")
    print(f"mean bias: dx {sum(dxs)/n:+.2f} m (east), dy {sum(dys)/n:+.2f} m (north)")
fp = [i for i, *_ in det if i not in used]
if fp: print(f"unmatched confirmed detections (false positives): {fp}")
