#!/usr/bin/env python3
"""Generate a random-shaped search area of a chosen size (default 10 ha).

  make_area.py --seed 7                       -> ~/rescueswarm_sim/scenarios/rand_7/area.kml (+ .poly, .json)
  make_area.py --seed 7 --irregularity 0.8    -> lumpier outline
  make_area.py --seed 7 --offset 200 --bearing 45   -> centre 200 m north-east of the launch point

The outline is star-shaped (so it can never cross itself), scaled to exactly the requested area,
stretched, rotated and moved. The same seed always gives the same polygon.
Next step: place_humans.py <area.kml>
"""
import argparse
import json
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L


def blob(rng, n, irregularity):
    """Unit-ish star-shaped polygon: radius = 1 + low-frequency harmonics + a little per-vertex noise."""
    amps = [irregularity * 0.55 / k * rng.uniform(0.4, 1.0) for k in range(2, 7)]
    phis = [rng.uniform(0, 2 * math.pi) for _ in amps]
    step = 2 * math.pi / n
    start = rng.uniform(0, 2 * math.pi)
    pts = []
    for i in range(n):
        th = start + i * step + rng.uniform(-0.3, 0.3) * step
        r = 1 + sum(a * math.cos((j + 2) * th + f) for j, (a, f) in enumerate(zip(amps, phis)))
        r *= 1 + rng.uniform(-0.06, 0.06) * irregularity
        r = max(r, 0.35)
        pts.append((r * math.cos(th), r * math.sin(th)))
    return pts


def generate(seed, area_m2, irregularity, stretch, vertices, offset, bearing, max_extent, min_compact):
    rng = random.Random(seed)
    for attempt in range(1, 501):
        n = vertices or rng.randint(12, 20)
        p = blob(rng, n, irregularity)
        e = rng.uniform(1.0, stretch)
        p = [(x * e, y / e) for x, y in p]                           # stretch, area-preserving
        a = rng.uniform(0, math.pi)
        c, s = math.cos(a), math.sin(a)
        p = [(x * c - y * s, x * s + y * c) for x, y in p]           # rotate
        k = math.sqrt(area_m2 / L.poly_area(p))
        p = [(x * k, y * k) for x, y in p]                           # exact area
        cx, cy = L.poly_centroid(p)
        ox = offset * math.sin(math.radians(bearing))                # bearing clockwise from north
        oy = offset * math.cos(math.radians(bearing))
        p = [(round(x - cx + ox, 2), round(y - cy + oy, 2)) for x, y in p]
        x0, y0, x1, y1 = L.bounds(p)
        if max(x1 - x0, y1 - y0) > max_extent:
            continue
        if L.compactness(p) < min_compact or not L.is_simple(p):
            continue
        return p, attempt, e
    raise SystemExit('could not generate a polygon within the limits after 500 tries; '
                     'relax --max-extent / --stretch / --irregularity')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seed', type=int, default=None, help='random seed (default: random, printed)')
    ap.add_argument('--area-ha', type=float, default=10.0, help='area in hectares (default 10)')
    ap.add_argument('--irregularity', type=float, default=0.8, help='0 = near-circle, 1.3 = very lumpy (default 0.8)')
    ap.add_argument('--stretch', type=float, default=1.3, help='max aspect ratio applied (default 1.3)')
    ap.add_argument('--vertices', type=int, default=0, help='vertex count (default: random 12-20)')
    ap.add_argument('--offset', type=float, default=0.0, help='distance of the area centre from the launch point, m')
    ap.add_argument('--bearing', type=float, default=0.0, help='direction of that offset, degrees clockwise from north')
    ap.add_argument('--max-extent', type=float, default=400.0, help='largest bounding-box side allowed, m')
    ap.add_argument('--min-compact', type=float, default=0.45, help='reject spiky shapes below this 4piA/P^2')
    ap.add_argument('--out', default=None, help='output folder (default ~/rescueswarm_sim/scenarios/rand_<seed>)')
    A = ap.parse_args()

    seed = A.seed if A.seed is not None else random.SystemRandom().randint(1, 99999)
    out = os.path.expanduser(A.out or '~/rescueswarm_sim/scenarios/rand_%d' % seed)
    os.makedirs(out, exist_ok=True)
    poly, tries, e = generate(seed, A.area_ha * 1e4, A.irregularity, A.stretch, A.vertices,
                              A.offset, A.bearing, A.max_extent, A.min_compact)
    name = os.path.basename(out.rstrip('/'))
    L.write_area_kml(os.path.join(out, 'area.kml'), name, poly)
    L.write_poly(os.path.join(out, 'area.poly'), poly)
    json.dump({'name': name, 'seed': seed, 'polygon': poly,
               'params': {'area_ha': A.area_ha, 'irregularity': A.irregularity, 'stretch': A.stretch,
                          'offset': A.offset, 'bearing': A.bearing}},
              open(os.path.join(out, 'area.json'), 'w'), indent=1)
    x0, y0, x1, y1 = L.bounds(poly)
    print('seed %d: %d vertices, area %.4f ha, bounding box %.0f x %.0f m, compactness %.2f, aspect %.2f (%d tries)'
          % (seed, len(poly), L.poly_area(poly) / 1e4, x1 - x0, y1 - y0, L.compactness(poly), e, tries))
    print('wrote %s/area.kml  area.poly  area.json' % out)
    print('next: python3 place_humans.py %s/area.kml --seed %d' % (out, seed))


if __name__ == '__main__':
    main()
