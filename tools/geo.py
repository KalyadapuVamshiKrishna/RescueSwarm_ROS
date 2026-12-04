"""Plane geometry and local <-> geographic conversion for worlds and judges.

Local frame: metres, x = east, y = north (Gazebo's ENU), origin = the mission
origin (config/mission.yaml). Formulas: docs/learning/phase-3.md (polygons) and
phase-4.md (lat/lon map).
"""
import math

import numpy as np

# The sim's map between Gazebo metres and latitude/longitude.
#
# SITL makes the simulated GPS position by offsetting its home (= our world
# origin) by the metres Gazebo reports, with ArduPilot's own formula
# (AP_Common/Location.cpp, Location::offset_latlng; AP_Math/definitions.h):
# a sphere of radius 6 378 100 m, longitude scaled by cos(mean latitude).
# Every lat/lon in the sim (KML, truth, judge) must use the same formula,
# or the simulated GPS disagrees with the world by 0.34 % of the distance
# from the origin (measured 2026-12-04: 0.49 m at 144 m north). In real
# flight the KML and the GPS are both true WGS84, so this does not matter
# there. See docs/learning/phase-4.md, "One map for the whole sim".
AP_RADIUS_OF_EARTH = 6378100.0      # m, ArduPilot RADIUS_OF_EARTH


def enu_to_geo(x, y, origin):
    """Local east/north metres -> (lat, lon) degrees, as SITL does it:
        lat = lat0 + y / R,   lon = lon0 + x / (R cos((lat0 + lat) / 2))   (radians)"""
    lat0 = math.radians(origin["lat_deg"])
    lat = lat0 + y / AP_RADIUS_OF_EARTH
    lon = math.radians(origin["lon_deg"]) + x / (AP_RADIUS_OF_EARTH * math.cos((lat0 + lat) / 2))
    return math.degrees(lat), math.degrees(lon)


def geo_to_enu(lat, lon, origin):
    """Inverse of enu_to_geo (ArduPilot Location::get_distance_NE)."""
    lat0, lat1 = math.radians(origin["lat_deg"]), math.radians(lat)
    y = (lat1 - lat0) * AP_RADIUS_OF_EARTH
    x = math.radians(lon - origin["lon_deg"]) * AP_RADIUS_OF_EARTH * math.cos((lat0 + lat1) / 2)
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
