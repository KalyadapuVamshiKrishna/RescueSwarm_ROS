#!/usr/bin/env python3
import csv, math, os
H = os.path.expanduser('~')
gt = [(r['name'], float(r['x']), float(r['y']))
      for r in csv.DictReader(open(f'{H}/rescueswarm_sim/ground_truth.csv'))]
dr = list(csv.DictReader(open(f'{H}/rescueswarm_sim/deliveries.csv')))
print(f"{'survivor':10s} {'tgt':>4s} {'est err':>8s} {'drop err':>9s} {'hold off':>9s} {'spread':>7s}")
hit, errs = set(), []
for d in dr:
    ex, ey, rx, ry = (float(d[k]) for k in ('est_x', 'est_y', 'rel_x', 'rel_y'))
    name, gx, gy = min(gt, key=lambda g: math.hypot(g[1] - rx, g[2] - ry))
    e = math.hypot(rx - gx, ry - gy)
    if e > 15:
        print(f"{'(none)':10s} {d['id']:>4s}  false-positive delivery at ({rx:.1f}, {ry:.1f})"); continue
    hit.add(name); errs.append(e)
    print(f"{name:10s} {d['id']:>4s} {math.hypot(ex-gx, ey-gy):8.2f} {e:9.2f} "
          f"{math.hypot(rx-ex, ry-ey):9.2f} {float(d['spread_m']):7.2f}")
for name, _, _ in gt:
    if name not in hit: print(f"{name:10s}  NOT DELIVERED")
if errs:
    print(f"\ndelivered {len(hit)}/{len(gt)} | drop err mean {sum(errs)/len(errs):.2f} m, "
          f"max {max(errs):.2f} m | within 1 m: {sum(e <= 1 for e in errs)}/{len(errs)}")
