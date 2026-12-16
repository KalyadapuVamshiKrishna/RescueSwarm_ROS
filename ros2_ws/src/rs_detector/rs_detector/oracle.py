"""Oracle detector (SIM ONLY): "detects" people by projecting their true
positions into the camera, so mission logic can be tested without YOLO.

It is the one part of rs_detector allowed to read ground truth (truth.json and
the drone's true Gazebo pose). What it hands on is only what a real detector
would output: pixel positions with a confidence. Geotagging then uses the
drone's own estimate (MAVROS), exactly as with YOLO.

Settings (mission.yaml `detector`, overridden by the scenario's `detector`):
  miss_rate         chance a visible person is not reported, per person per frame
  false_pos_per_ha  phantom people, drawn once per run over the search area
                    (Poisson count, uniform positions; the same for both drones,
                    like a rock that looks like a person)
  geo_noise_m       std dev of the reported ground point, per axis, per frame
  edge_margin_px    a point this close to the image border is not reported
"""
import math

import numpy as np

from .geotag import Camera


def polygon_area(poly):
    x, y = poly[:, 0], poly[:, 1]
    return 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def inside(poly, x, y):
    c, n = False, len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            c = not c
    return c


class Oracle:
    def __init__(self, truth, cfg, drone_index):
        self.cfg = cfg
        self.points = [np.array([p["x"], p["y"], 0.0]) for p in truth["people"]]
        # Box size: the person's footprint circle (sim.yaml people_models radius per pose)
        # projected into the image; phantoms get the standing size.
        radii = truth["footprint_radius_m"]
        self.radius = [float(radii[p["pose"]]) for p in truth["people"]]
        poly = np.asarray(truth["area"]["polygon"], float)
        # Phantoms: seeded by the scenario only, so both drones see the same ones.
        rng = np.random.Generator(np.random.PCG64(int(truth["seed"]) + 7919))
        n_fp = int(rng.poisson(float(cfg["false_pos_per_ha"]) * polygon_area(poly) / 10000))
        lo, hi = poly.min(axis=0), poly.max(axis=0)
        while n_fp > 0:
            x, y = rng.uniform(lo, hi)
            if inside(poly, x, y):
                self.points.append(np.array([x, y, 0.0]))
                self.radius.append(float(radii["standing"]))
                n_fp -= 1
        self.n_people = len(truth["people"])
        # Per-frame misses and noise: a per-drone stream.
        self.rng = np.random.Generator(np.random.PCG64(int(truth["seed"]) * 100 + drone_index))

    def detect(self, cam: Camera, C, R_wo, width, height):
        """True camera pose -> [(u, v, confidence, box_w, box_h)] for this frame."""
        m = float(self.cfg["edge_margin_px"])
        out = []
        ring = [(math.cos(a), math.sin(a)) for a in np.arange(16) * 2 * math.pi / 16]
        for P, r in zip(self.points, self.radius):
            if self.rng.random() < float(self.cfg["miss_rate"]):
                continue
            Q = P.copy()
            s = float(self.cfg["geo_noise_m"])
            if s > 0:
                Q[:2] += self.rng.normal(0.0, s, 2)
            uv = cam.project(Q, C, R_wo)
            if uv and m <= uv[0] <= width - m and m <= uv[1] <= height - m:
                pts = [cam.project(Q + np.array([r * c, r * s_, 0.0]), C, R_wo) for c, s_ in ring]
                pts = np.array([p for p in pts if p])
                bw, bh = (pts.max(axis=0) - pts.min(axis=0)) if len(pts) else (0.0, 0.0)
                out.append((uv[0], uv[1], 1.0, float(bw), float(bh)))
        return out
