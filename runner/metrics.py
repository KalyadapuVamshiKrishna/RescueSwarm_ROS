"""Metrics of one run (SIM_SPEC Section 6, "Metrics written to metrics.json"). Sim tool:
it may use ground truth (true poses, true people) because it is the judge.

Search coverage is measured from flight, not from the plan (review 2026-12-18, item 7):
every 0.5 s of true pose, the camera's usable image (minus detector.edge_margin_px) is
projected through the drone's real attitude onto flat ground, and the frame counts only
if the detector would use it (camera at least detector.geotag_min_height_m up, tilt at
most detector.geotag_max_tilt_deg). Coverage = share of the polygon's 1 m cells seen by
at least one such frame of any drone.
"""
import math
import re

import numpy as np
from matplotlib.path import Path as MplPath


def quat_to_matrix(qx, qy, qz, qw):
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])


class Camera:
    """Downward camera, image top towards the nose (drone.yaml camera, proposed mount)."""

    def __init__(self, drone_cfg, mission_cfg):
        cam = drone_cfg["camera"]
        if cam.get("hfov_deg") is not None:
            hfov = math.radians(float(cam["hfov_deg"]))
        else:
            hfov = 2 * math.atan(cam["sensor_px"][0] * cam["pixel_size_um"] * 1e-6 / (2 * cam["focal_length_mm"] * 1e-3))
        self.w, self.h = (int(v) for v in cam["image_px"])
        self.f = self.w / (2 * math.tan(hfov / 2))
        det = mission_cfg["detector"]
        m = float(det["edge_margin_px"])
        self.min_h = float(det["geotag_min_height_m"])
        self.max_tilt = math.radians(float(det["geotag_max_tilt_deg"]))
        cx, cy = self.w / 2, self.h / 2
        # Body frame (x nose, y left, z up): pixel (u right, v down) looks along
        # (-(v - cy) / f, -(u - cx) / f, -1): image top = forward, image right = right (-y).
        corners = [(m, m), (self.w - m, m), (self.w - m, self.h - m), (m, self.h - m)]
        self.rays = np.array([[-(v - cy) / self.f, -(u - cx) / self.f, -1.0] for u, v in corners])

    def footprint(self, pos, quat, ground_z):
        """Ground quadrilateral (4 x 2) seen by a usable frame, or None."""
        R = quat_to_matrix(*quat)
        if math.acos(max(-1.0, min(1.0, R[2, 2]))) > self.max_tilt or pos[2] - ground_z < self.min_h:
            return None
        d = self.rays @ R.T
        if np.any(d[:, 2] > -1e-6):
            return None
        t = (ground_z - pos[2]) / d[:, 2]
        return np.asarray(pos[:2]) + d[:, :2] * t[:, None]


def coverage(polygon, poses, camera, ground_z, cell_m=1.0):
    """poses: {drone: [(t, x, y, z, qx, qy, qz, qw), ...]}. Returns (percent, seen mask, grid info)."""
    poly = np.asarray(polygon, float)
    lo, hi = poly.min(axis=0), poly.max(axis=0)
    xs = np.arange(lo[0] + cell_m / 2, hi[0], cell_m)
    ys = np.arange(lo[1] + cell_m / 2, hi[1], cell_m)
    gx, gy = np.meshgrid(xs, ys)
    pts = np.column_stack([gx.ravel(), gy.ravel()])
    inside = MplPath(poly).contains_points(pts).reshape(gx.shape)
    seen = np.zeros_like(inside)
    for rows in poses.values():
        for r in rows:
            q = camera.footprint(np.array(r[1:4]), r[4:8], ground_z)
            if q is None:
                continue
            qlo, qhi = q.min(axis=0), q.max(axis=0)
            i0, i1 = np.searchsorted(xs, qlo[0]), np.searchsorted(xs, qhi[0])
            j0, j1 = np.searchsorted(ys, qlo[1]), np.searchsorted(ys, qhi[1])
            if i1 <= i0 or j1 <= j0:
                continue
            sx, sy = np.meshgrid(xs[i0:i1], ys[j0:j1])
            # inside a convex quad: same side of all four edges
            ok = np.ones(sx.shape, bool)
            sign = None
            for k in range(4):
                a, b = q[k], q[(k + 1) % 4]
                cross = (b[0] - a[0]) * (sy - a[1]) - (b[1] - a[1]) * (sx - a[0])
                s = np.sign(cross)
                if sign is None:
                    sign = np.sign(np.sum(s)) or 1.0
                ok &= s * sign >= 0
            seen[j0:j1, i0:i1] |= ok
    n_in = int(inside.sum())
    pct = 100.0 * float((seen & inside).sum()) / n_in if n_in else float("nan")
    return pct, seen & inside, inside


NEW_PERSON = re.compile(r"new person (\d+) at \(([-\d.]+), ([-\d.]+)\)")


def detection_times(events, people, match_m):
    """For each true person, the GCS time of the first 'new person' report within match_m."""
    first = {}
    for t, text in events:
        m = NEW_PERSON.search(text)
        if not m:
            continue
        x, y = float(m.group(2)), float(m.group(3))
        for p in people:
            if p["id"] not in first and math.hypot(p["x"] - x, p["y"] - y) <= match_m:
                first[p["id"]] = float(t)
    return first


def recall_precision(gcs_people, people, match_m):
    """GCS person list vs truth: (people found, false entries, recall, precision)."""
    found, false = set(), []
    for gid, g in (gcs_people or {}).items():
        d, pid = min((math.hypot(p["x"] - g["xy"][0], p["y"] - g["xy"][1]), p["id"]) for p in people)
        if d <= match_m:
            found.add(pid)
        else:
            false.append(gid)
    n = len(gcs_people or {})
    return found, false, len(found) / len(people), ((n - len(false)) / n if n else float("nan"))
