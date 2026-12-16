"""Read the search area from KML, the format the competition gives (no ROS), and check it."""
import xml.etree.ElementTree as ET

import numpy as np

from rs_gcs import split


def parse_kml(text):
    """KML text -> [(lat, lon)] of the first polygon ring, without the closing point."""
    try:
        root = ET.fromstring(text)
    except ET.ParseError as e:
        raise ValueError(f"not a valid KML/XML file: {e}")
    for el in root.iter():
        if el.tag.endswith("coordinates") and el.text and el.text.strip():
            pts = []
            for tok in el.text.split():
                parts = tok.split(",")
                try:
                    lon, lat = float(parts[0]), float(parts[1])
                except (ValueError, IndexError):
                    raise ValueError(f"bad coordinate '{tok}' (KML wants lon,lat[,alt])")
                if not (-90 <= lat <= 90 and -180 <= lon <= 180):
                    raise ValueError(f"coordinate '{tok}' is outside the world (KML order is lon,lat)")
                pts.append((lat, lon))
            if len(pts) > 1 and pts[0] == pts[-1]:
                pts = pts[:-1]
            if len(pts) < 3:
                raise ValueError("the polygon has fewer than 3 points")
            return pts
    raise ValueError("no <coordinates> found: is this a KML polygon?")


def read_kml_polygon(path):
    with open(path, encoding="utf-8") as f:
        return parse_kml(f.read())


def _segments_cross(p1, p2, p3, p4):
    def o(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2, d3, d4 = o(p3, p4, p1), o(p3, p4, p2), o(p1, p2, p3), o(p1, p2, p4)
    return (d1 > 0) != (d2 > 0) and (d3 > 0) != (d4 > 0) and d1 * d2 != 0 and d3 * d4 != 0


def check_area(poly_xy, limits_ha):
    """Refuse an area the drones cannot sensibly search. Returns its area in hectares.
    Raises ValueError with a sentence for the operator."""
    p = np.asarray(poly_xy, float)
    n = len(p)
    for i in range(n):
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue                        # neighbouring edges share a corner
            if _segments_cross(p[i], p[(i + 1) % n], p[j], p[(j + 1) % n]):
                raise ValueError("the polygon crosses itself (edges "
                                 f"{i + 1} and {j + 1}); fix the outline in the KML")
    ha = split.area(p) / 10000
    lo, hi = float(limits_ha[0]), float(limits_ha[1])
    if not lo <= ha <= hi:
        raise ValueError(f"the area is {ha:.2f} ha; this GCS accepts {lo}-{hi} ha "
                         "(coordination.area_limits_ha in config/mission.yaml)")
    return ha
