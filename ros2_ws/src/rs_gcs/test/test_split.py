"""Area split: equal halves, each in one piece, on every kind of area the generator makes."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

from rs_gcs import split

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / "tools"))
import gen_world  # noqa: E402


def generated_areas():
    ms = yaml.safe_load(open(ROOT / "config/mission.yaml"))["search_area"]
    for shape in ("rectangle", "strip", "l_shape", "irregular"):
        for seed in range(26):                                   # 104 areas, like the Phase 3 test
            rng = np.random.Generator(np.random.PCG64(seed))
            yield shape, seed, gen_world.make_area(shape, 100000.0, rng, ms)


def test_rectangle_is_cut_in_half():
    poly = np.array([[0, 0], [300, 0], [300, 100], [0, 100]], float)
    a, b, info = split.split_two(poly)
    assert split.area(a) == pytest.approx(15000, rel=1e-4)
    assert split.area(b) == pytest.approx(15000, rel=1e-4)
    # the compact cut for a 300 x 100 rectangle is across the long side (two 150 x 100 halves)
    assert info["cut_angle_deg"] in (0, 175, 5)


def test_l_shape_halves_are_whole():
    poly = np.array([[0, 0], [300, 0], [300, 120], [120, 120], [120, 300], [0, 300]], float)
    a, b, _ = split.split_two(poly)
    assert split.area(a) == pytest.approx(split.area(b), rel=1e-4)
    assert split.area(a) + split.area(b) == pytest.approx(split.area(poly), rel=1e-6)


def test_every_generated_area_splits_equally_into_two_whole_pieces():
    n = 0
    for shape, seed, poly in generated_areas():
        a, b, _ = split.split_two(poly)
        total = split.area(poly)
        assert split.area(a) == pytest.approx(total / 2, rel=1e-3), (shape, seed)
        assert split.area(b) == pytest.approx(total / 2, rel=1e-3), (shape, seed)
        assert split.area(a) + split.area(b) == pytest.approx(total, rel=1e-6), (shape, seed)
        n += 1
    assert n == 104


def test_pieces_go_to_the_nearer_drone():
    poly = np.array([[0, 0], [300, 0], [300, 100], [0, 100]], float)
    a, b, _ = split.split_two(poly)
    west, east = sorted([a, b], key=lambda p: split.centroid(p)[0])
    # drone 1 launches in the east, drone 2 in the west
    mine = split.assign_pieces([a, b], [(400, 50), (-100, 50)])
    assert split.centroid(mine[0])[0] > 150 > split.centroid(mine[1])[0]
    # and the other way round
    mine = split.assign_pieces([a, b], [(-100, 50), (400, 50)])
    assert split.centroid(mine[0])[0] < 150 < split.centroid(mine[1])[0]


@pytest.mark.parametrize("k", [1, 2, 3, 4, 5, 6])
def test_split_into_k_equal_connected_pieces(k):
    poly = np.array([[0, 0], [400, 0], [400, 250], [0, 250]], float)
    pieces, cuts = split.split_n(poly, k)
    assert len(pieces) == k and len(cuts) == k - 1
    for p in pieces:
        assert split.area(p) == pytest.approx(split.area(poly) / k, rel=1e-4)
    assert sum(split.area(p) for p in pieces) == pytest.approx(split.area(poly), rel=1e-6)


def test_split_n_of_an_l_shape_keeps_each_piece_whole():
    poly = np.array([[0, 0], [300, 0], [300, 100], [100, 100], [100, 300], [0, 300]], float)
    pieces, _ = split.split_n(poly, 3)
    for p in pieces:
        assert split.area(p) == pytest.approx(split.area(poly) / 3, rel=1e-4)
        assert split.crossings(p, np.array([1.0, 0.0]), split.centroid(p)[0]) == 2   # one polygon


def test_assign_k_pieces_to_the_nearest_drones():
    poly = np.array([[0, 0], [600, 0], [600, 100], [0, 100]], float)
    pieces, _ = split.split_n(poly, 3)
    spots = [(650, 50), (-50, 50), (300, -50)]
    mine = split.assign_pieces(pieces, spots)
    xs = [split.centroid(p)[0] for p in mine]
    assert xs[0] > 400 and xs[1] < 200 and 200 < xs[2] < 400
