"""Split the search area between the drones (pure maths, no ROS).

Local metres (x east, y north). The area is cut by one straight line into two
pieces of EQUAL AREA (proposed: Vamshi 2026-12-17 "use your suggestions"; both
drones are identical, so equal area is equal search work).

Which line: for every cut direction in 5-degree steps, the cut position that
gives equal area is found by bisection. A direction is only usable if the cut
crosses the boundary exactly twice, so each piece is one connected polygon (an
L-shape cut the wrong way would give a piece in two parts; a drone flies one
polygon). Among usable directions the one with the smallest total perimeter
wins: that gives compact pieces (short lines, little transit).

More than two drones (split_n): cut off floor(k/2)/k of the area by the same rule
(any direction, 5-degree steps), then split each side again until there are k
equal pieces.

Which drone gets which piece: the assignment with the shortest total distance
from each drone's launch spot to its piece's centre.
"""
import itertools
import math

import numpy as np


def area(poly):
    p = np.asarray(poly, float)
    x, y = p[:, 0], p[:, 1]
    return 0.5 * abs(float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))))


def perimeter(poly):
    p = np.asarray(poly, float)
    return float(np.linalg.norm(p - np.roll(p, -1, axis=0), axis=1).sum())


def centroid(poly):
    p = np.asarray(poly, float)
    x, y = p[:, 0], p[:, 1]
    x1, y1 = np.roll(x, -1), np.roll(y, -1)
    cr = x * y1 - x1 * y
    a = cr.sum() / 2
    if abs(a) < 1e-9:
        return p.mean(axis=0)
    return np.array([((x + x1) * cr).sum(), ((y + y1) * cr).sum()]) / (6 * a)


def clip_halfplane(poly, n, c, keep_ge):
    """Sutherland-Hodgman: the part of the polygon with n.p >= c (keep_ge) or n.p <= c.
    Exact for one convex cut of a simple polygon whose cut line crosses it twice."""
    p = np.asarray(poly, float)
    sign = 1.0 if keep_ge else -1.0
    d = sign * (p @ n - c)
    out = []
    for i in range(len(p)):
        j = (i + 1) % len(p)
        if d[i] >= 0:
            out.append(p[i])
        if (d[i] >= 0) != (d[j] >= 0):
            t = d[i] / (d[i] - d[j])
            out.append(p[i] + t * (p[j] - p[i]))
    return np.array(out)


def crossings(poly, n, c):
    """How many boundary edges the line n.p = c crosses."""
    d = np.asarray(poly, float) @ n - c
    return int(np.sum((d > 0) != (np.roll(d, -1) > 0)))


def equal_area_cut(poly, n, tol=1e-6, frac=0.5):
    """Offset c with area(n.p >= c) = frac x area (bisection; the area is monotone in c)."""
    p = np.asarray(poly, float)
    proj = p @ n
    lo, hi = float(proj.min()), float(proj.max())
    half = area(p) * frac
    mid = (lo + hi) / 2
    for _ in range(100):
        mid = (lo + hi) / 2
        a = area(clip_halfplane(p, n, mid, True))
        if abs(a - half) < tol * half:
            break
        if a > half:
            lo = mid
        else:
            hi = mid
    return mid


def split_two(poly, step_deg=5, frac=0.5):
    """-> (piece_a, piece_b, info). piece_a has n.p >= c and frac of the area, piece_b the
    rest. Raises ValueError if no direction gives two connected pieces."""
    poly = np.asarray(poly, float)
    best = None
    for a_deg in range(0, 360 if frac != 0.5 else 180, step_deg):
        a = math.radians(a_deg)
        n = np.array([math.cos(a), math.sin(a)])
        c = equal_area_cut(poly, n, frac=frac)
        if crossings(poly, n, c) != 2:
            continue
        pa, pb = clip_halfplane(poly, n, c, True), clip_halfplane(poly, n, c, False)
        if len(pa) < 3 or len(pb) < 3:
            continue
        score = perimeter(pa) + perimeter(pb)
        if best is None or score < best[0]:
            best = (score, pa, pb, {"cut_angle_deg": a_deg, "normal": n, "offset": c})
    if best is None:
        raise ValueError("no straight cut splits this area into two connected pieces")
    return best[1], best[2], best[3]


def split_n(poly, k, step_deg=5):
    """Cut the area into k connected pieces of equal area: cut off floor(k/2)/k of it with
    one straight line (shortest total boundary, as split_two), then split each side again.
    -> (pieces, cut angles in degrees). Raises ValueError if some step has no connected cut."""
    poly = np.asarray(poly, float)
    if k <= 1:
        return [poly], []
    k1 = k // 2
    pa, pb, info = split_two(poly, step_deg, frac=k1 / k)
    a, ca = split_n(pa, k1, step_deg)
    b, cb = split_n(pb, k - k1, step_deg)
    return a + b, [info["cut_angle_deg"]] + ca + cb


def assign_pieces(pieces, drone_xy):
    """pieces: k polygons; drone_xy: the k drones' launch spots, in drone order.
    Returns the piece for each drone, minimising the total distance from each drone to the
    centre of its piece (every order tried up to 7 drones, nearest-free-piece beyond)."""
    cs = [centroid(p) for p in pieces]
    k = len(pieces)
    d = np.array([[float(np.linalg.norm(np.asarray(drone_xy[i], float) - cs[j])) for j in range(k)] for i in range(k)])
    if k <= 7:
        best = min(itertools.permutations(range(k)), key=lambda perm: (sum(d[i, perm[i]] for i in range(k)), perm))
    else:
        free, best = set(range(k)), []
        for i in range(k):
            j = min(free, key=lambda j: d[i, j])
            free.discard(j)
            best.append(j)
    return [pieces[j] for j in best]
