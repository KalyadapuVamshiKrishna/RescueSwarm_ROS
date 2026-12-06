"""Search planner: full coverage, line count, start corner (pure maths)."""
import math

import numpy as np
import pytest

from rs_drone import coverage as cv

SW, SL, SP = 30.0, 17.0, 24.0   # test swath and spacing, any plausible values


def rect(w, h, ang=0.0):
    c, s = math.cos(ang), math.sin(ang)
    pts = np.array([[-w / 2, -h / 2], [w / 2, -h / 2], [w / 2, h / 2], [-w / 2, h / 2]])
    return pts @ np.array([[c, s], [-s, c]])


def test_lines_run_along_the_long_side():
    lines = cv.plan_lines(rect(300, 100, 0.3), SW, SP)
    # 100 m wide: n = ceil((100 - 30) / 24) + 1 = 4 lines
    assert len(lines) == 4
    d = lines[0][1] - lines[0][0]
    assert abs(math.atan2(d[1], d[0]) % math.pi - 0.3) < 1e-6


@pytest.mark.parametrize("poly", [
    rect(300, 100, 0.3),
    np.array([[0, 0], [300, 0], [300, 120], [120, 120], [120, 300], [0, 300]], float),  # L-shape
    np.array([[0, 0], [200, -40], [320, 90], [150, 260], [-60, 180]], float),
])
def test_full_coverage(poly):
    lines = cv.plan_lines(poly, SW, SP, start=(-100, -100))
    frac, missed = cv.coverage_fraction(poly, lines, SW, SL, step=1.0)
    assert missed == 0 and frac == 1.0


def test_starts_at_the_corner_nearest_the_start_point():
    poly = rect(300, 100)
    start = np.array([200.0, 80.0])
    lines = cv.plan_lines(poly, SW, SP, start=start)
    ends = [p for ln in cv.plan_lines(poly, SW, SP) for p in ln]
    nearest = min(np.linalg.norm(e - start) for e in ends)
    assert np.linalg.norm(lines[0][0] - start) == pytest.approx(nearest)


def test_bad_spacing_is_refused():
    with pytest.raises(ValueError):
        cv.plan_lines(rect(100, 100), SW, SW + 1)


def test_points_in_polygon():
    sq = rect(2, 2)
    got = cv.points_in_polygon([[0, 0], [2, 0], [0.9, -0.9]], sq)
    assert got.tolist() == [True, False, True]
