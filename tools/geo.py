"""Plane geometry and local <-> geographic conversion for worlds and judges.

Local frame: metres, x = east, y = north (Gazebo's ENU), origin = the mission
origin (config/mission.yaml). Every formula is in docs/learning/phase-3.md.
"""
import math

import numpy as np

# WGS84 ellipsoid (the model GPS, ArduPilot and Gazebo use)
WGS84_A = 6378137.0                 # semi-major axis, m
WGS84_F = 1 / 298.257223563         # flattening
WGS84_E2 = WGS84_F * (2 - WGS84_F)  # first eccentricity squared


def radii(lat_deg):
    """Meridian radius M (north-south) and prime-vertical radius N (east-west), m.
        M = a (1 - e^2) / (1 - e^2 sin^2 phi)^1.5,   N = a / sqrt(1 - e^2 sin^2 phi)
    """
    s2 = math.sin(math.radians(lat_deg)) ** 2
    w = 1 - WGS84_E2 * s2
    return WGS84_A * (1 - WGS84_E2) / w ** 1.5, WGS84_A / math.sqrt(w)


def enu_to_geo(x, y, origin):
    """Local east/north metres -> (lat, lon) degrees. Tangent-plane approximation:
    lat = lat0 + y / M,  lon = lon0 + x / (N cos lat0)  (radians); error < 1 cm within 1 km."""
    M, N = radii(origin["lat_deg"])
    lat = origin["lat_deg"] + math.degrees(y / M)
    lon = origin["lon_deg"] + math.degrees(x / (N * math.cos(math.radians(origin["lat_deg"]))))
    return lat, lon


def geo_to_enu(lat, lon, origin):
    M, N = radii(origin["lat_deg"])
    y = math.radians(lat - origin["lat_deg"]) * M
    x = math.radians(lon - origin["lon_deg"]) * N * math.cos(math.radians(origin["lat_deg"]))
    return x, y


def area(poly):
    """Shoelace formula: A = 1/2 |sum(x_i y_{i+1} - x_{i+1} y_i)|."""
    p = np.asarray(poly, float)
    x, y = p[:, 0], p[:, 1]
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def centroid(poly):
    """Area centroid of a simple polygon."""
    p = np.asarray(poly, float)
    x, y = p[:, 0], p[:, 1]
    cross = x * np.roll(y, -1) - np.roll(x, -1) * y
    a = cross.sum() / 2
    return np.array([((x + np.roll(x, -1)) * cross).sum() / (6 * a), ((y + np.roll(y, -1)) * cross).sum() / (6 * a)])


def contains(poly, pt):
    """Ray casting: count edge crossings of a ray going +x from pt; odd = inside."""
    x, y = pt
    inside = False
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def seg_point_dist(a, b, p):
    """Distance from point p to segment ab (projection clamped to the segment)."""
    a, b, p = (np.asarray(v, float) for v in (a, b, p))
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0)
    return float(np.linalg.norm(p - (a + t * ab)))


def boundary_dist(poly, pt):
    """Distance from a point to the polygon outline."""
    n = len(poly)
    return min(seg_point_dist(poly[i], poly[(i + 1) % n], pt) for i in range(n))


def segments_intersect(a, b, c, d):
    def orient(p, q, r):
        return np.sign((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]))
    return orient(a, b, c) != orient(a, b, d) and orient(c, d, a) != orient(c, d, b)


def polygon_dist(p1, p2):
    """Smallest distance between two polygons; 0 if they touch or overlap."""
    if any(contains(p2, v) for v in p1) or any(contains(p1, v) for v in p2):
        return 0.0
    n1, n2 = len(p1), len(p2)
    for i in range(n1):
        for j in range(n2):
            if segments_intersect(p1[i], p1[(i + 1) % n1], p2[j], p2[(j + 1) % n2]):
                return 0.0
    return min(min(boundary_dist(p2, v) for v in p1), min(boundary_dist(p1, v) for v in p2))


def rotate(points, angle_rad, about=(0.0, 0.0)):
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    p = np.asarray(points, float) - about
    return p @ np.array([[c, s], [-s, c]]) + about


def square(centre, side, yaw_rad):
    h = side / 2
    return rotate([(-h, -h), (h, -h), (h, h), (-h, h)], yaw_rad) + np.asarray(centre)
