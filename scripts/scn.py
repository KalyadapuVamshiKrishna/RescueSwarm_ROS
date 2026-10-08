#!/usr/bin/env python3
"""Scenario builder with THREE independent, controllable axes (pure Python; used by make_scenario.py, the harness, the test selector).

  AREA SHAPE   --shape SEED   [irr=, stretch=, area_ha=, max_extent=]   the outline of the search area (default 10 ha)
  LAUNCH POINT --launch SEED  [dist=, dist_min=, dist_max=, bearing=]   always OUTSIDE the area: how far from its nearest edge
                                                                        and in which direction, plus the drones' spots in the 12 ft grid
  PEOPLE       --people SEED  [n=10, layout=, min_spacing=, edge_margin=]   where the survivors are

Each seed drives only its own axis. Survivors are placed in the area's own frame and move rigidly with it, so
  * a new LAUNCH seed moves the same area + same survivors to a different place relative to the launch point,
  * a new PEOPLE seed keeps the same area and launch point and re-draws only the survivors,
  * a new SHAPE seed gives a new outline (survivors are re-drawn inside it from the same people stream), same launch distance and bearing.
Anything you give explicitly (dist=120, bearing=270) overrides what the seed would draw.
Frames: world ENU metres, origin = launch grid centre = simulator home.
"""
import math
import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_lib as L
import make_area
import place_humans

DEFAULTS = dict(shape=1, launch=1, people=1, n=10, area_ha=10.0, irr=None, stretch=None, max_extent=450.0,
                layout='uniform', min_spacing=10.0, edge_margin=3.0, dist=None, dist_min=10.0, dist_max=300.0, bearing=None)
INT = ('n',)
FLOAT = ('area_ha', 'irr', 'stretch', 'max_extent', 'min_spacing', 'edge_margin', 'dist', 'dist_min', 'dist_max', 'bearing')
MIN_LAUNCH_DIST = 4.0      # the 12 ft grid reaches 2.6 m from its centre: the whole grid must be outside the area


def parse_spec(spec):
    """'shape=3,launch=7,people=2,dist=120,bearing=270,layout=clustered' -> dict (unknown keys are an error)."""
    out = {}
    for tok in [t for t in spec.replace(' ', '').split(',') if t]:
        if '=' not in tok:
            raise ValueError("bad spec item '%s' (expected key=value)" % tok)
        k, v = tok.split('=', 1)
        if k in ('shape', 'launch', 'people'):
            out[k] = int(v)
        elif k in INT:
            out[k] = int(v)
        elif k in FLOAT:
            out[k] = float(v)
        elif k == 'layout':
            out[k] = v
        else:
            raise ValueError("unknown spec key '%s' (known: shape launch people n layout area_ha irr stretch max_extent min_spacing edge_margin dist dist_min dist_max bearing)" % k)
    return out


def spec_string(p, keys=None):
    """Short, exact spec. By default only the three seeds; pass keys to include explicit controls."""
    keys = keys or ['shape', 'launch', 'people']
    return ','.join('%s=%s' % (k, (round(p[k], 2) if isinstance(p[k], float) else p[k])) for k in keys if p.get(k) is not None)


def build(**kw):
    """-> dict(poly, humans, spawns, meta). Raises ValueError if the combination cannot be built."""
    p = dict(DEFAULTS, **{k: v for k, v in kw.items() if v is not None})
    # ---- AREA SHAPE (shape seed only) -------------------------------------------------------------
    rs = random.Random('shape-params-%d' % p['shape'])
    irr = p['irr'] if p['irr'] is not None else round(rs.uniform(0.3, 1.3), 2)
    stretch = p['stretch'] if p['stretch'] is not None else round(rs.uniform(1.0, 1.9), 2)
    try:
        base, _, _ = make_area.generate(p['shape'], p['area_ha'] * 1e4, irr, stretch, 0, 0.0, 0.0, p['max_extent'], 0.45)
    except SystemExit as e:
        raise ValueError('shape %d: %s' % (p['shape'], e))
    # ---- PEOPLE (people seed only), in the area's own centred frame ---------------------------------
    try:
        humans = place_humans.place(base, p['n'], random.Random('people-%d' % p['people']), p['min_spacing'], p['edge_margin'],
                                    0.0, {}, p['layout'])
    except SystemExit as e:
        raise ValueError('people %d: %s' % (p['people'], e))
    # ---- LAUNCH POINT (launch seed only): distance and bearing, outside the area; plus the 12 ft grid ------
    rl = random.Random('launch-axis-%d' % p['launch'])
    dist = p['dist'] if p['dist'] is not None else round(rl.uniform(p['dist_min'], p['dist_max']), 1)
    bearing = p['bearing'] if p['bearing'] is not None else round(rl.uniform(0.0, 360.0), 1)
    if dist < MIN_LAUNCH_DIST:
        raise ValueError('launch distance %.1f m is inside the launch grid footprint (minimum %.1f m)' % (dist, MIN_LAUNCH_DIST))
    poly, got, (dx, dy) = L.place_outside(base, bearing, dist)
    humans = [dict(h, x=round(h['x'] + dx, 2), y=round(h['y'] + dy, 2)) for h in humans]
    spawns = L.random_launch(p['launch'])
    meta = dict(shape=p['shape'], launch=p['launch'], people=p['people'], n=p['n'], layout=p['layout'], area_ha=p['area_ha'],
                irr=irr, stretch=stretch, dist_req=round(dist, 1), dist=round(got, 1), bearing=round(bearing % 360, 1),
                min_spacing=p['min_spacing'], edge_margin=p['edge_margin'])
    given = {k for k, v in kw.items() if v is not None}                      # only what you pinned explicitly goes in the spec
    pinned = [k for k in ('dist', 'bearing', 'layout', 'irr', 'stretch', 'n', 'min_spacing', 'edge_margin', 'area_ha', 'dist_min', 'dist_max')
              if k in given and p[k] != DEFAULTS.get(k)]
    meta['spec'] = spec_string(p, ['shape', 'launch', 'people'] + pinned)
    return dict(poly=poly, humans=humans, spawns=spawns, meta=meta)


def shape_stats(poly):
    """compactness, principal-axis aspect, and the long axis' angle from east (deg, -90..90)."""
    cx, cy = L.poly_centroid(poly)
    sxx = sum((x - cx) ** 2 for x, y in poly); syy = sum((y - cy) ** 2 for x, y in poly); sxy = sum((x - cx) * (y - cy) for x, y in poly)
    tr, det = sxx + syy, sxx * syy - sxy ** 2
    r = math.sqrt(max(0.0, tr * tr / 4 - det))
    l1, l2 = tr / 2 + r, max(1e-9, tr / 2 - r)
    ang = math.degrees(0.5 * math.atan2(2 * sxy, sxx - syy))
    return dict(compactness=L.compactness(poly), aspect=math.sqrt(l1 / l2), axis_deg=ang)
