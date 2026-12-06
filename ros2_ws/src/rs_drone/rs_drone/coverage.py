"""Lawnmower search plan over a polygon (pure maths, no ROS).

Everything is in local metres (x east, y north). The camera looks straight down;
its usable ground patch at the search altitude is `swath_w` wide (across the
flight line) and `swath_l` long (along it). See config/mission.yaml `search:`
for where the numbers come from.

Plan:
1. Pick the line direction that needs the fewest lines: the narrowest width of
   the polygon's convex hull is always measured across one of the hull's edges,
   so trying each hull edge direction finds it.
2. Stack the lines across that width, `spacing` apart, centred so the swaths
   cover the polygon from edge to edge.
3. For each line, clip the polygon to that line's swath strip and fly from the
   strip's first to its last point along the line. The camera patch is centred
   on the drone, so at a line end it already sees `swath_l / 2` past the edge;
   turns between lines happen outside the polygon. In a concave polygon
   (L-shape) the line simply crosses the notch; flying outside the polygon is
   allowed (Vamshi 2026-12-06), inside the geofence.
4. Alternate directions (boustrophedon) starting at the end nearest the start point.
"""
import math

import numpy as np


def convex_hull(points):
    """Andrew's monotone chain; returns hull vertices counter-clockwise."""
    pts = sorted(set(map(tuple, np.asarray(points, float))))
    if len(pts) <= 2:
        return np.array(pts)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def best_direction(polygon):
    """Unit vector along which lines run, and the polygon width across them."""
    hull = convex_hull(polygon)
    best = None
    for i in range(len(hull)):
        e = hull[(i + 1) % len(hull)] - hull[i]
        n = np.linalg.norm(e)
        if n < 1e-9:
            continue
        d = e / n
        normal = np.array([-d[1], d[0]])
        proj = hull @ normal
        width = proj.max() - proj.min()
        if best is None or width < best[1] - 1e-9:
            best = (d, width)
    return best


def clip_halfplane(poly, normal, offset, keep_greater):
    """Sutherland-Hodgman: keep the part of poly where normal.p >= offset (or <=)."""
    out = []
    sgn = 1.0 if keep_greater else -1.0
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        fa = sgn * (a @ normal - offset)
        fb = sgn * (b @ normal - offset)
        if fa >= 0:
            out.append(a)
        if (fa >= 0) != (fb >= 0):
            t = fa / (fa - fb)
            out.append(a + t * (b - a))
    return np.array(out) if out else np.zeros((0, 2))


def plan_lines(polygon, swath_w, spacing, start=None):
    """Return a list of (p_start, p_end) line segments in flight order.

    polygon: (N, 2) local metres. swath_w: usable camera patch width across the
    line. spacing: distance between lines (<= swath_w). start: (x, y) the drone
    comes from, to choose where the pattern begins.
    """
    poly = np.asarray(polygon, float)
    if spacing <= 0 or spacing > swath_w:
        raise ValueError(f"spacing {spacing} must be in (0, swath width {swath_w}]")
    d, width = best_direction(poly)
    normal = np.array([-d[1], d[0]])
    proj = poly @ normal
    lo, hi = proj.min(), proj.max()
    # Lines needed so that (n - 1) * spacing + swath_w >= width.
    n = max(1, math.ceil((width - swath_w) / spacing - 1e-9) + 1)
    span = (n - 1) * spacing
    first = (lo + hi) / 2 - span / 2
    lines = []
    for k in range(n):
        off = first + k * spacing
        strip = clip_halfplane(poly, normal, off - swath_w / 2, True)
        if len(strip):
            strip = clip_halfplane(strip, normal, off + swath_w / 2, False)
        if len(strip) == 0:
            continue
        along = strip @ d
        a0, a1 = along.min(), along.max()
        lines.append((off * normal + a0 * d, off * normal + a1 * d))
    if not lines:
        return []
    # Boustrophedon: start at the corner nearest `start`.
    if start is not None:
        s = np.asarray(start, float)
        ends = [lines[0][0], lines[0][1], lines[-1][0], lines[-1][1]]
        i = int(np.argmin([np.linalg.norm(e - s) for e in ends]))
        if i >= 2:
            lines = lines[::-1]
        flip_first = i in (1, 3)
    else:
        flip_first = False
    out = []
    for k, (a, b) in enumerate(lines):
        flip = (k % 2 == 1) != flip_first
        out.append((b, a) if flip else (a, b))
    return out


def path_length(lines, start=None, end=None):
    pts = ([np.asarray(start, float)] if start is not None else [])
    for a, b in lines:
        pts += [a, b]
    if end is not None:
        pts.append(np.asarray(end, float))
    return float(sum(np.linalg.norm(pts[i + 1] - pts[i]) for i in range(len(pts) - 1)))


def points_in_polygon(pts, poly):
    """Even-odd ray test for many points at once. pts (M, 2), poly (N, 2) -> bool (M,)."""
    pts = np.asarray(pts, float)
    poly = np.asarray(poly, float)
    x, y = pts[:, 0], pts[:, 1]
    inside = np.zeros(len(pts), bool)
    for i in range(len(poly)):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % len(poly)]
        crosses = (y1 > y) != (y2 > y)
        with np.errstate(divide="ignore", invalid="ignore"):
            xc = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
        inside ^= crosses & (xc > x)
    return inside


def coverage_fraction(polygon, lines, swath_w, swath_l, step=1.0):
    """Fraction of grid points inside the polygon that the camera patch passes over.

    A point is seen when, somewhere along a flown line, it is within swath_w / 2
    across and inside the patch along (the segment extended by swath_l / 2 at the ends,
    because the patch is centred on the drone).
    """
    poly = np.asarray(polygon, float)
    xmin, ymin = poly.min(axis=0)
    xmax, ymax = poly.max(axis=0)
    xs = np.arange(xmin + step / 2, xmax, step)
    ys = np.arange(ymin + step / 2, ymax, step)
    gx, gy = np.meshgrid(xs, ys)
    pts = np.column_stack([gx.ravel(), gy.ravel()])
    pts = pts[points_in_polygon(pts, poly)]
    seen = np.zeros(len(pts), bool)
    for a, b in lines:
        a, b = np.asarray(a), np.asarray(b)
        L = np.linalg.norm(b - a)
        d = (b - a) / L if L > 0 else np.array([1.0, 0.0])
        nrm = np.array([-d[1], d[0]])
        rel = pts - a
        al = rel @ d
        ac = rel @ nrm
        seen |= (np.abs(ac) <= swath_w / 2 + 1e-9) & (al >= -swath_l / 2) & (al <= L + swath_l / 2)
    return float(seen.mean()) if len(pts) else 1.0, int((~seen).sum())
