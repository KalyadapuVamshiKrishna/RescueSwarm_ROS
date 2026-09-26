#!/usr/bin/env python3
import csv, math, os
gt  = [(r['name'], float(r['x']), float(r['y'])) for r in csv.DictReader(open(os.path.expanduser('~/rescueswarm_sim/ground_truth.csv')))]
det = [(int(r['id']), float(r['x']), float(r['y']), int(r['hits'])) for r in csv.DictReader(open(os.path.expanduser('~/rescueswarm_sim/detections.csv')))]
print(f"{'ground truth':14s} {'match':10s} {'error(m)':>9s} {'hits':>5s}")
used = set()
for name, gx, gy in gt:
    best = min(((math.hypot(gx-dx,gy-dy), i, hits) for i,dx,dy,hits in det if i not in used), default=None, key=lambda x: x[0])
    if best and best[0] < 15:
        used.add(best[1]); print(f"{name:14s} det#{best[1]:<6d} {best[0]:9.2f} {best[2]:5d}")
    else:
        print(f"{name:14s} {'MISSED':10s} {'-':>9s} {'-':>5s}")
extra = [i for i,_,_,_ in det if i not in used]
if extra: print(f"\n{len(extra)} unmatched detections (false positives / duplicates): {extra}")
