#!/usr/bin/env python3
"""RescueSwarm scenario + survey-planning helpers.

Pure Python (no ROS, no numpy) so the scenario tools run anywhere and the mission imports
exactly the same planner that produced the preview files.

Frames
  world ENU metres: x = east, y = north, origin = the simulator's home (SITL default location).
  Each drone's own local frame (MAVROS) starts at its spawn point; the mission converts.
"""
import json
import math
import os
import re
from xml.sax.saxutils import escape

HOME_LAT, HOME_LON = -35.363262, 149.165237      # SITL home = Gazebo world origin
R_EARTH = 6378137.0
DEFAULT_SPAWNS = {'uav1': (0.0, 0.0), 'uav2': (5.0, 0.0)}
DEFAULT_ALTS = {'uav1': 20.0, 'uav2': 25.0}

# Camera: must match the SDF camera block and ai_node (640x480, 1.5 rad horizontal FOV, nadir)
CAM_W, CAM_H, CAM_HFOV = 640, 480, 1.5
CAM_F = (CAM_W / 2) / math.tan(CAM_HFOV / 2)
EFF = 0.85          # usable fraction of the footprint: blobs cut by the image edge geolocate badly
LANE_M = 30.0       # lane spacing (m)
OVERSHOOT_M = 6.0   # lanes extend this far beyond the polygon's edge (m)
CRUISE_MS = 8.9     # measured average over a 200 m leg (Phase 3, T6)


# ----------------------------------------------------------------------------- coordinates
def enu_to_ll(x, y):
    lat = HOME_LAT + math.degrees(y / R_EARTH)
    lon = HOME_LON + math.degrees(x / (R_EARTH * math.cos(math.radians(HOME_LAT))))
    return lat, lon


def ll_to_enu(lat, lon):
    y = R_EARTH * math.radians(lat - HOME_LAT)
    x = R_EARTH * math.radians(lon - HOME_LON) * math.cos(math.radians(HOME_LAT))
    return x, y


# ----------------------------------------------------------------------------- polygon maths
def poly_area(p):
    return abs(_signed_area(p))


def _signed_area(p):
    return 0.5 * sum(p[i][0] * p[(i + 1) % len(p)][1] - p[(i + 1) % len(p)][0] * p[i][1] for i in range(len(p)))


def poly_perimeter(p):
    return sum(math.dist(p[i], p[(i + 1) % len(p)]) for i in range(len(p)))


def poly_centroid(p):
    a = _signed_area(p)
    cx = cy = 0.0
    for i in range(len(p)):
        x0, y0 = p[i]
        x1, y1 = p[(i + 1) % len(p)]
        c = x0 * y1 - x1 * y0
        cx += (x0 + x1) * c
        cy += (y0 + y1) * c
    return cx / (6 * a), cy / (6 * a)


def bounds(p):
    xs = [q[0] for q in p]
    ys = [q[1] for q in p]
    return min(xs), min(ys), max(xs), max(ys)


def compactness(p):
    """4*pi*A / P^2: 1.0 for a circle, 0.785 for a square, small for spiky shapes."""
    return 4 * math.pi * poly_area(p) / poly_perimeter(p) ** 2


def point_in_poly(x, y, p):
    inside = False
    n = len(p)
    for i in range(n):
        x1, y1 = p[i]
        x2, y2 = p[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def _seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def dist_to_boundary(x, y, p):
    return min(_seg_dist(x, y, *p[i], *p[(i + 1) % len(p)]) for i in range(len(p)))


def _orient(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _segments_cross(a, b, c, d):
    o1, o2, o3, o4 = _orient(a, b, c), _orient(a, b, d), _orient(c, d, a), _orient(c, d, b)
    return (o1 * o2 < 0) and (o3 * o4 < 0)


def is_simple(p):
    """True if no two non-adjacent edges cross (a valid, non-self-intersecting polygon)."""
    n = len(p)
    for i in range(n):
        for j in range(i + 1, n):
            if j == i or (j + 1) % n == i or (i + 1) % n == j:
                continue
            if _segments_cross(p[i], p[(i + 1) % n], p[j], p[(j + 1) % n]):
                return False
    return True


def scan_segments(p, y):
    """x-intervals of the polygon along the horizontal line at y (even-odd, half-open at vertices)."""
    xs = []
    n = len(p)
    for i in range(n):
        x1, y1 = p[i]
        x2, y2 = p[(i + 1) % n]
        if (y1 <= y < y2) or (y2 <= y < y1):
            xs.append(x1 + (y - y1) / (y2 - y1) * (x2 - x1))
    xs.sort()
    return [(xs[k], xs[k + 1]) for k in range(0, len(xs) - 1, 2)]


# ----------------------------------------------------------------------------- survey planning
def footprint_half(alt, eff=EFF):
    """(along-track, across-track) usable half-footprint in metres at altitude alt, nadir camera.
    With the drone heading east, across-track is north-south."""
    return eff * alt * (CAM_H / 2) / CAM_F, eff * alt * (CAM_W / 2) / CAM_F


def plan_lanes(poly, lane_m=LANE_M, overshoot=OVERSHOOT_M, step=2.0):
    """East-west lanes covering the whole polygon, south to north.
    Each lane spans the polygon's full x-extent over its strip, so overhangs and lobes between lane
    lines are still covered. Returns [{'k','y','xa','xb'}]."""
    _, y0, _, y1 = bounds(poly)
    K = max(1, math.ceil((y1 - y0) / lane_m - 1e-9))
    sp = (y1 - y0) / K
    lanes = []
    for k in range(K):
        lo = y0 + k * sp
        n = max(3, int(sp / step) + 1)
        xa, xb = [], []
        for j in range(n):
            for a, b in scan_segments(poly, lo + sp * (j + 0.5) / n):
                xa.append(a)
                xb.append(b)
        if xa:
            lanes.append({'k': k, 'y': lo + sp / 2, 'xa': min(xa) - overshoot, 'xb': max(xb) + overshoot})
    return lanes


def plan_all(poly, count=2, lane_m=LANE_M, overshoot=OVERSHOOT_M, starts=None):
    """Split the lanes between `count` drones by path length (contiguous blocks, south to north).
    Returns one plan per drone: {'legs': [(x0, x1, y), ...] in flight order, 'length_m', 'lanes'}.
    The first lane starts at the end nearer the drone's start; later lanes alternate direction."""
    lanes = plan_lanes(poly, lane_m, overshoot)
    cost = [l['xb'] - l['xa'] for l in lanes]
    total = sum(cost) or 1.0
    groups = [[] for _ in range(count)]
    acc = 0.0
    for l, c in zip(lanes, cost):
        groups[min(count - 1, int((acc + c / 2) / (total / count)))].append(l)
        acc += c
    plans = []
    for i, g in enumerate(groups):
        st = starts[i] if starts and i < len(starts) else (0.0, 0.0)
        legs, forward = [], True
        for k, l in enumerate(g):
            if k == 0:
                forward = math.dist(st, (l['xa'], l['y'])) <= math.dist(st, (l['xb'], l['y']))
            else:
                forward = not forward
            legs.append((l['xa'], l['xb'], l['y']) if forward else (l['xb'], l['xa'], l['y']))
        length = sum(abs(b - a) for a, b, _ in legs)
        length += sum(math.hypot(legs[j][0] - legs[j - 1][1], legs[j][2] - legs[j - 1][2]) for j in range(1, len(legs)))
        plans.append({'legs': legs, 'length_m': length, 'lanes': len(g)})
    return plans


def _path_points(plan, step=2.0):
    pts = []
    legs = plan['legs']
    for j, (x0, x1, y) in enumerate(legs):
        segs = [((x0, y), (x1, y))]
        if j:
            segs.insert(0, ((legs[j - 1][1], legs[j - 1][2]), (x0, y)))
        for (ax, ay), (bx, by) in segs:
            n = max(1, int(math.hypot(bx - ax, by - ay) / step))
            pts += [(ax + (bx - ax) * t / n, ay + (by - ay) * t / n) for t in range(n + 1)]
    return pts


def coverage(poly, plans, alts, step=2.0):
    """Fraction of the polygon's area inside the usable camera footprint along the planned lanes."""
    x0, y0, x1, y1 = bounds(poly)
    cells = []
    gx = x0 + step / 2
    while gx < x1:
        gy = y0 + step / 2
        while gy < y1:
            if point_in_poly(gx, gy, poly):
                cells.append((gx, gy))
            gy += step
        gx += step
    rects = []
    for pl, alt in zip(plans, alts):
        hx, hy = footprint_half(alt)
        for a, b, y in pl['legs']:
            rects.append((min(a, b) - hx, max(a, b) + hx, y - hy, y + hy))
    hit = sum(1 for cx, cy in cells if any(r[0] <= cx <= r[1] and r[2] <= cy <= r[3] for r in rects))
    return hit / len(cells) if cells else 0.0


def outside_fraction(poly, plans):
    """Fraction of the planned survey path (lanes plus transits between them) that lies outside the polygon."""
    tot = out = 0
    for pl in plans:
        for x, y in _path_points(pl):
            tot += 1
            out += 0 if point_in_poly(x, y, poly) else 1
    return out / tot if tot else 0.0


# ----------------------------------------------------------------------------- KML / poly / waypoints
_KML_STYLES = """
  <Style id="area"><LineStyle><color>ff0000ff</color><width>3</width></LineStyle><PolyStyle><color>2600ff00</color></PolyStyle></Style>
  <Style id="outline"><LineStyle><color>ff0000ff</color><width>3</width></LineStyle></Style>
  <Style id="human"><IconStyle><color>ff0000ff</color><scale>0.9</scale><Icon><href>http://maps.google.com/mapfiles/kml/shapes/placemark_circle.png</href></Icon></IconStyle><LabelStyle><scale>0.7</scale></LabelStyle></Style>
  <Style id="home"><IconStyle><color>ff00ffff</color><scale>1.1</scale><Icon><href>http://maps.google.com/mapfiles/kml/shapes/triangle.png</href></Icon></IconStyle><LabelStyle><scale>0.8</scale></LabelStyle></Style>
  <Style id="lane1"><LineStyle><color>ffff8000</color><width>2</width></LineStyle></Style>
  <Style id="lane2"><LineStyle><color>ff00c000</color><width>2</width></LineStyle></Style>
  <Style id="lane3"><LineStyle><color>ff00a5ff</color><width>2</width></LineStyle></Style>
  <Style id="det1"><IconStyle><color>ffff8000</color><scale>0.7</scale><Icon><href>http://maps.google.com/mapfiles/kml/shapes/placemark_square.png</href></Icon></IconStyle><LabelStyle><scale>0.6</scale></LabelStyle></Style>
  <Style id="det2"><IconStyle><color>ff00c000</color><scale>0.7</scale><Icon><href>http://maps.google.com/mapfiles/kml/shapes/placemark_square.png</href></Icon></IconStyle><LabelStyle><scale>0.6</scale></LabelStyle></Style>
  <Style id="rel1"><IconStyle><color>ffff0000</color><scale>0.8</scale><Icon><href>http://maps.google.com/mapfiles/kml/shapes/target.png</href></Icon></IconStyle><LabelStyle><scale>0.6</scale></LabelStyle></Style>
  <Style id="rel2"><IconStyle><color>ff008000</color><scale>0.8</scale><Icon><href>http://maps.google.com/mapfiles/kml/shapes/target.png</href></Icon></IconStyle><LabelStyle><scale>0.6</scale></LabelStyle></Style>
"""


def _lonlat(x, y, alt=0):
    lat, lon = enu_to_ll(x, y)
    return '%.7f,%.7f,%d' % (lon, lat, alt)


def _pm_point(name, x, y, style, desc=''):
    return ('<Placemark><name>%s</name><description>%s</description><styleUrl>#%s</styleUrl>'
            '<Point><coordinates>%s</coordinates></Point></Placemark>\n'
            % (escape(name), escape(desc), style, _lonlat(x, y)))


def _pm_line(name, pts, style, alt=0):
    return ('<Placemark><name>%s</name><styleUrl>#%s</styleUrl><LineString><tessellate>1</tessellate>'
            '<coordinates>%s</coordinates></LineString></Placemark>\n'
            % (escape(name), style, ' '.join(_lonlat(x, y, alt) for x, y in pts)))


def _pm_polygon(name, poly, style, desc=''):
    ring = ' '.join(_lonlat(x, y) for x, y in list(poly) + [poly[0]])
    return ('<Placemark><name>%s</name><description>%s</description><styleUrl>#%s</styleUrl><Polygon><tessellate>1</tessellate>'
            '<outerBoundaryIs><LinearRing><coordinates>%s</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>\n'
            % (escape(name), escape(desc), style, ring))


def _folder(name, body):
    return '<Folder><name>%s</name>\n%s</Folder>\n' % (escape(name), body)


def _kml(name, body):
    return ('<?xml version="1.0" encoding="UTF-8"?>\n<kml xmlns="http://www.opengis.net/kml/2.2">\n<Document>\n'
            '<name>%s</name>\n%s%s</Document>\n</kml>\n' % (escape(name), _KML_STYLES, body))


def _plan_polyline(plan):
    pts = []
    for a, b, y in plan['legs']:
        pts += [(a, y), (b, y)]
    return pts


def write_area_kml(path, name, poly):
    area = poly_area(poly)
    body = _pm_polygon('Search area (%.2f ha)' % (area / 1e4), poly, 'area') + _pm_line('Search area outline', list(poly) + [poly[0]], 'outline')
    open(path, 'w').write(_kml(name, body))


def write_scenario_kml(path, name, poly, humans, plans=None, spawns=None):
    spawns = spawns or DEFAULT_SPAWNS
    area = poly_area(poly)
    body = _pm_polygon('Search area (%.2f ha)' % (area / 1e4), poly, 'area')
    body += _pm_line('Search area outline', list(poly) + [poly[0]], 'outline')
    body += _folder('Launch points', ''.join(_pm_point(u + ' launch', x, y, 'home') for u, (x, y) in spawns.items()))
    body += _folder('Survivors (ground truth)', ''.join(_pm_point(h['name'], h['x'], h['y'], 'human') for h in humans))
    if plans:
        body += _folder('Planned survey', ''.join(
            _pm_line('uav%d survey (%d lanes, %.1f km)' % (i + 1, p['lanes'], p['length_m'] / 1000), _plan_polyline(p),
                     'lane%d' % (i % 3 + 1), 20 + 5 * i) for i, p in enumerate(plans)))
    open(path, 'w').write(_kml(name, body))


def write_results_kml(path, name, poly, humans, detections, releases, spawns=None):
    """detections / releases: {uav: [(label, x, y), ...]} in world coordinates."""
    spawns = spawns or DEFAULT_SPAWNS
    body = ''
    if poly:
        body += _pm_polygon('Search area (%.2f ha)' % (poly_area(poly) / 1e4), poly, 'area')
        body += _pm_line('Search area outline', list(poly) + [poly[0]], 'outline')
    body += _folder('Launch points', ''.join(_pm_point(u + ' launch', x, y, 'home') for u, (x, y) in spawns.items()))
    body += _folder('Survivors (ground truth)', ''.join(_pm_point(h['name'], h['x'], h['y'], 'human') for h in humans))
    for i, (u, pts) in enumerate(sorted(detections.items())):
        body += _folder('%s detections' % u, ''.join(_pm_point(l, x, y, 'det%d' % (i % 2 + 1)) for l, x, y in pts))
    for i, (u, pts) in enumerate(sorted(releases.items())):
        body += _folder('%s release points' % u, ''.join(_pm_point(l, x, y, 'rel%d' % (i % 2 + 1)) for l, x, y in pts))
    open(path, 'w').write(_kml(name, body))


def write_poly(path, poly):
    """Mission Planner polygon file (Flight Plan > Polygon > Load Polygon)."""
    with open(path, 'w') as f:
        f.write('#saved by RescueSwarm scenario tools\n')
        for x, y in poly:
            lat, lon = enu_to_ll(x, y)
            f.write('%.7f %.7f\n' % (lat, lon))


def write_waypoints(path, plan, alt):
    """Mission Planner waypoint file (Flight Plan > Load WP File) showing one drone's survey lanes.
    For viewing; the mission itself flies these lanes in Guided mode."""
    hl, hn = enu_to_ll(0, 0)
    rows = ['QGC WPL 110', '0\t1\t0\t16\t0\t0\t0\t0\t%.7f\t%.7f\t0\t1' % (hl, hn),
            '1\t0\t3\t22\t0\t0\t0\t0\t0\t0\t%.1f\t1' % alt]
    for a, b, y in plan['legs']:
        for x in (a, b):
            lat, lon = enu_to_ll(x, y)
            rows.append('%d\t0\t3\t16\t0\t0\t0\t0\t%.7f\t%.7f\t%.1f\t1' % (len(rows) - 1, lat, lon, alt))
    rows.append('%d\t0\t3\t20\t0\t0\t0\t0\t0\t0\t0\t1' % (len(rows) - 1))
    open(path, 'w').write('\n'.join(rows) + '\n')


def read_kml_ring(path):
    """First closed polygon in a KML file as [(lat, lon), ...]; the closing duplicate vertex is dropped."""
    import xml.etree.ElementTree as ET
    root = ET.parse(path).getroot()
    for el in root.iter():
        if el.tag.split('}')[-1] == 'coordinates':
            pts = []
            for tok in (el.text or '').split():
                v = tok.split(',')
                if len(v) >= 2:
                    pts.append((float(v[1]), float(v[0])))
            if len(pts) >= 4 and abs(pts[0][0] - pts[-1][0]) < 1e-7 and abs(pts[0][1] - pts[-1][1]) < 1e-7:
                return pts[:-1]
    raise ValueError('no closed polygon found in %s' % path)


def ring_to_enu(ring, ref_lat=None, ref_lon=None):
    """(lat, lon) ring -> ENU metres. With no reference: relative to the simulator home (Canberra scale).
    With a reference: relative to it, using the ring's OWN latitude for the east-west scale, so a polygon
    drawn anywhere on Earth keeps its true shape and area."""
    if ref_lat is None:
        return [ll_to_enu(la, lo) for la, lo in ring]
    k = math.cos(math.radians(ref_lat))
    return [(R_EARTH * math.radians(lo - ref_lon) * k, R_EARTH * math.radians(la - ref_lat)) for la, lo in ring]


def read_kml_polygon(path):
    """First polygon in a KML file -> world-ENU (x, y), relative to the simulator home."""
    return ring_to_enu(read_kml_ring(path))


# ----------------------------------------------------------------------------- SVG preview
def write_svg(path, title, poly, humans, plans=None, spawns=None, size=900):
    spawns = spawns or DEFAULT_SPAWNS
    x0, y0, x1, y1 = bounds(list(poly) + [(0.0, 0.0)] + [tuple(v) for v in spawns.values()])
    m = 30.0
    x0, y0, x1, y1 = x0 - m, y0 - m, x1 + m, y1 + m
    sc = (size - 60) / max(x1 - x0, y1 - y0)
    W = (x1 - x0) * sc + 60
    Hh = (y1 - y0) * sc + 100
    tx = lambda x: 30 + (x - x0) * sc
    ty = lambda y: 60 + (y1 - y) * sc
    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" font-family="Arial" font-size="13">' % (W, Hh, W, Hh),
         '<rect width="100%" height="100%" fill="white"/>',
         '<text x="30" y="26" font-size="16" font-weight="bold">%s</text>' % escape(title),
         '<text x="30" y="46" fill="#444">%.2f ha, north up. Survey lanes: uav1 blue, uav2 green. Survivors: red.</text>' % (poly_area(poly) / 1e4)]
    o.append('<path d="M %s Z" fill="#eef5e6" stroke="#c00000" stroke-width="2.5"/>' % ' L '.join('%.1f %.1f' % (tx(x), ty(y)) for x, y in poly))
    cols = ['#1f77b4', '#2ca02c', '#ff7f0e']
    for i, p in enumerate(plans or []):
        pts = _plan_polyline(p)
        o.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="1.4" opacity="0.8"/>' % (' '.join('%.1f,%.1f' % (tx(x), ty(y)) for x, y in pts), cols[i % 3]))
    for h in humans:
        o.append('<circle cx="%.1f" cy="%.1f" r="4.5" fill="#d00000" stroke="white"/><text x="%.1f" y="%.1f" font-size="10" fill="#800000">%s</text>'
                 % (tx(h['x']), ty(h['y']), tx(h['x']) + 6, ty(h['y']) - 5, escape(h['name'].replace('human_', ''))))
    for u, (x, y) in spawns.items():
        o.append('<polygon points="%.1f,%.1f %.1f,%.1f %.1f,%.1f" fill="#ffd700" stroke="black"/>' % (tx(x), ty(y) - 7, tx(x) - 6, ty(y) + 5, tx(x) + 6, ty(y) + 5))
    bx, by = 30, Hh - 24
    o.append('<line x1="%d" y1="%d" x2="%.1f" y2="%d" stroke="black" stroke-width="3"/><text x="%d" y="%d">50 m</text>' % (bx, by, bx + 50 * sc, by, bx, by - 6))
    o.append('<text x="%.1f" y="%d" fill="#444">Yellow triangle: launch points</text>' % (bx + 120, by))
    o.append('</svg>')
    open(path, 'w').write('\n'.join(o))


# ----------------------------------------------------------------------------- launch grid
FT = 0.3048
LAUNCH_GRID_FT = 12.0              # the launch grid handed out by the organisers: 12 ft x 12 ft
# [derived from the Rev 11 airframe] motor-to-motor diagonal 1.000 m -> motors 0.5 m from the centre, plus a 585 mm
# prop (radius 0.2925 m): the drone fits in a circle of this radius around its centre.
DRONE_RADIUS_M = 0.5 + 0.2925
LAUNCH_CLEARANCE_M = 0.30          # [placeholder] gap kept between the prop tips of the two drones
LAUNCH_EDGE_M = 0.0                # [placeholder] prop tips may touch the grid line but not cross it


def random_launch(seed, grid_ft=LAUNCH_GRID_FT, n=2, radius=DRONE_RADIUS_M, clearance=LAUNCH_CLEARANCE_M, edge=LAUNCH_EDGE_M, tries=200000):
    """Random launch positions for n drones inside a square launch grid centred on the origin (the origin is the
    simulator home, so it is also where the search area is measured from). Each drone must fit inside the grid
    (its prop-tip circle of `radius` m, plus `edge`, may not cross the edge) and the drones may not come
    closer than 2*radius + clearance. Same seed, same positions. Returns {'uav1': (x, y), ...} in metres."""
    import random as _r
    rng = _r.Random('launch-%s' % seed)
    half = grid_ft * FT / 2.0 - radius - edge
    if half <= 0:
        raise ValueError('the launch grid is too small for one drone')
    for _ in range(tries):
        pts = [(round(rng.uniform(-half, half), 2), round(rng.uniform(-half, half), 2)) for _ in range(n)]   # round first, then check
        if any(abs(v) > half + 1e-9 for p in pts for v in p):
            continue
        if all(math.dist(a, b) >= 2 * radius + clearance for i, a in enumerate(pts) for b in pts[i + 1:]):
            return {'uav%d' % (i + 1): (x, y) for i, (x, y) in enumerate(pts)}
    raise ValueError('cannot fit %d drones in a %.1f ft grid with these sizes' % (n, grid_ft))


_SPAWN_MODEL = {'uav1': 'rescueswarm_quad', 'uav2': 'rescueswarm_quad_2'}
_COMMENT = re.compile(r'<!--.*?-->', re.S)


def _spawn_re(model):
    return re.compile(r'(<uri>model://%s</uri>\s*<pose[^>]*>)([^<]+)(</pose>)' % re.escape(model))


def spawn_matches(world_text):
    """{uav: [(line number, 'live' | 'commented-out'), ...]} for every drone include with a pose in the world file."""
    spans = [m.span() for m in _COMMENT.finditer(world_text)]
    out = {}
    for u, model in _SPAWN_MODEL.items():
        out[u] = []
        for m in _spawn_re(model).finditer(world_text):
            live = not any(a <= m.start() < b for a, b in spans)
            out[u].append((world_text.count('\n', 0, m.start()) + 1, 'live' if live else 'commented-out'))
    return out


def set_spawns(world_text, spawns):
    """Rewrite the x, y of each drone's include pose in a world file (z and yaw are kept). Only LIVE includes are
    touched: anything inside an XML comment is left alone. Returns (text, number of live includes rewritten)."""
    count = 0
    pieces, pos = [], 0
    for m in _COMMENT.finditer(world_text):
        pieces.append((False, world_text[pos:m.start()]))
        pieces.append((True, m.group(0)))
        pos = m.end()
    pieces.append((False, world_text[pos:]))
    out = []
    for is_comment, seg in pieces:
        if not is_comment:
            for u, model in _SPAWN_MODEL.items():
                if u not in spawns:
                    continue

                def sub(m, xy=spawns[u]):
                    v = m.group(2).split()
                    v[0], v[1] = '%.2f' % xy[0], '%.2f' % xy[1]
                    return m.group(1) + ' '.join(v) + m.group(3)
                seg, k = _spawn_re(model).subn(sub, seg)
                count += k
        out.append(seg)
    return ''.join(out), count


def check_spawn_matches(world_text, spawns):
    """Raise a ValueError that SHOWS what was found if each drone does not have exactly one live include with a pose."""
    found = spawn_matches(world_text)
    bad = []
    for u in spawns:
        if u not in _SPAWN_MODEL:
            continue
        live = [ln for ln, st in found[u] if st == 'live']
        if len(live) != 1:
            bad.append('%s (model://%s): %d live include(s) with a pose %s, %d commented out %s'
                       % (u, _SPAWN_MODEL[u], len(live), live,
                          len(found[u]) - len(live), [ln for ln, st in found[u] if st != 'live']))
    if bad:
        raise ValueError('the base world must have exactly ONE live include with a <pose> per drone, but: ' + '; '.join(bad) +
                         '. Check with:  grep -n "rescueswarm_quad" <world file>')


# ----------------------------------------------------------------------------- launch point OUTSIDE the area
def place_outside(poly, bearing_deg, dist_m, step=1.0, max_r=4000.0):
    """Translate a polygon so that the origin (the launch point) lies OUTSIDE it, `dist_m` metres from its nearest
    boundary point, with the area lying towards `bearing_deg` (compass: 0 = north, clockwise) as seen from the launch point.
    The polygon is first moved to have its centroid at the origin, then pushed out along the bearing until the launch point
    is outside and at least dist_m from the boundary (concave bays are handled: the distance is measured to the real
    boundary), then pulled back in 0.1 m steps to land just on dist_m.
    Returns (polygon, achieved_distance_m, (dx, dy)) where (dx, dy) is the translation from the CENTRED polygon, so anything
    placed in the centred polygon (survivors) moves with it by adding the same vector."""
    cx, cy = poly_centroid(poly)
    base = [(x - cx, y - cy) for x, y in poly]
    ux, uy = math.sin(math.radians(bearing_deg)), math.cos(math.radians(bearing_deg))

    def moved(R):
        return [(x + R * ux, y + R * uy) for x, y in base]

    def ok(R):
        p = moved(R)
        return (not point_in_poly(0.0, 0.0, p)) and dist_to_boundary(0.0, 0.0, p) >= dist_m
    R = 0.0
    while not ok(R):
        R += step
        if R > max_r:
            raise ValueError('cannot place the area %.0f m from the launch point towards %.0f deg' % (dist_m, bearing_deg))
    while R - 0.1 >= 0.0 and ok(R - 0.1):
        R -= 0.1
    dx, dy = R * ux, R * uy
    out = [(round(x + dx, 2), round(y + dy, 2)) for x, y in base]
    if point_in_poly(0.0, 0.0, out):
        raise ValueError('internal: launch point ended up inside the area')
    return out, dist_to_boundary(0.0, 0.0, out), (dx, dy)


# ----------------------------------------------------------------------------- world file
_HUMAN_RE = re.compile(r'[ \t]*<include>(?:(?!</include>).)*?<name>human_\d+</name>(?:(?!</include>).)*?</include>[ \t]*\n?', re.S)


def make_world(base_text, humans, note='', spawns=None):
    """Base world with every existing human_N include removed and the given humans inserted.
    With spawns, the drones' launch positions are rewritten too (both must be found in the base world)."""
    stripped, removed = _HUMAN_RE.subn('', base_text)
    block = '  <!-- SCENARIO: %d static humans %s -->\n' % (len(humans), note)
    for h in humans:
        block += ('  <include>\n    <name>%s</name>\n    <uri>model://human_static</uri>\n'
                  '    <pose>%.2f %.2f 0 0 0 %.3f</pose>\n  </include>\n' % (h['name'], h['x'], h['y'], h.get('yaw', 0.0)))
    i = stripped.rfind('</world>')
    if i < 0:
        raise ValueError('base world has no </world>')
    out = stripped[:i] + block + stripped[i:]
    if spawns:
        check_spawn_matches(out, spawns)
        out, _ = set_spawns(out, spawns)
    return out, removed


def read_world(text):
    """(spawns {'uav1': (x, y), 'uav2': (x, y)}, humans [{'name','x','y'}]) from a world file."""
    spawns = dict(DEFAULT_SPAWNS)
    for u, model in (('uav1', 'rescueswarm_quad'), ('uav2', 'rescueswarm_quad_2')):
        m = re.search(r'<uri>model://%s</uri>\s*<pose[^>]*>([^<]+)</pose>' % model, text)
        if m:
            v = m.group(1).split()
            spawns[u] = (float(v[0]), float(v[1]))
    humans = [{'name': m.group(1), 'x': float(m.group(2).split()[0]), 'y': float(m.group(2).split()[1])}
              for m in re.finditer(r'<name>(human_\d+)</name>.*?<pose>([^<]+)</pose>', text, re.S)]
    return spawns, humans


def ground_warning(text, poly):
    """A finite ground-plane size in the base world that the polygon could stick out of, else ''."""
    sizes = re.findall(r'<plane>.*?<size>\s*([\d.]+)\s+([\d.]+)\s*</size>', text, re.S)
    if not sizes:
        return ''
    half = min(float(s[0]) for s in sizes) / 2
    x0, y0, x1, y1 = bounds(poly)
    reach = max(abs(x0), abs(x1), abs(y0), abs(y1))
    return ('WARNING: the world declares a %s x %s m ground plane (centred on the origin) but the polygon reaches %.0f m from home; '
            'survivors beyond %.0f m would hang in mid-air' % (sizes[0][0], sizes[0][1], reach, half)) if reach > half else ''


def load_json(path):
    with open(path) as f:
        return json.load(f)
