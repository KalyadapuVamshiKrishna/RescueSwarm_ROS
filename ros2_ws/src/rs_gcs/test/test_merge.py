"""Detection merge: repeats are not double counted; the same person from both drones is one."""
import numpy as np
import pytest

from rs_gcs.merge import TargetBook


def test_repeated_reports_do_not_add_people():
    b = TargetBook(2.5)
    for _ in range(10):                         # the drone resends every 2 s
        gid, _ = b.update("drone1", 4, (10.0, 10.0), 0.7, 40)
    assert len(b.targets) == 1 and gid == 0


def test_same_person_seen_by_both_drones_is_one_target():
    b = TargetBook(2.5)
    g1, _ = b.update("drone1", 0, (10.0, 10.0), 0.7, 60)
    g2, _ = b.update("drone2", 7, (10.4, 9.8), 0.7, 20)
    assert g1 == g2 and len(b.targets) == 1
    # position is the frames-weighted mean: 60 frames at 10.0 and 20 at 10.4 -> 10.1
    assert b.get(g1).xy[0] == pytest.approx(10.1)
    assert b.get(g1).frames == 80


def test_people_further_apart_than_the_radius_stay_separate():
    b = TargetBook(2.5)
    b.update("drone1", 0, (0.0, 0.0), 0.7, 30)
    b.update("drone2", 0, (3.0, 0.0), 0.7, 30)
    assert len(b.targets) == 2


def test_a_refined_position_keeps_its_id():
    b = TargetBook(2.5)
    g, _ = b.update("drone1", 0, (0.0, 0.0), 0.7, 10)
    g2, _ = b.update("drone1", 0, (1.0, 0.0), 0.7, 40)
    assert g == g2 and b.get(g).xy[0] == pytest.approx(1.0)


def test_two_ids_that_drift_together_merge_and_the_caller_is_told():
    b = TargetBook(2.5)
    g_a, _ = b.update("drone1", 0, (0.0, 0.0), 0.7, 30)
    g_b, _ = b.update("drone2", 0, (4.0, 0.0), 0.7, 30)         # apart: two targets
    assert g_a != g_b
    g, merges = b.update("drone2", 0, (1.5, 0.0), 0.7, 30)      # drone 2 refines it next to drone 1's
    assert merges == [(max(g_a, g_b), min(g_a, g_b))]
    assert g == min(g_a, g_b) and len(b.targets) == 1


def test_size_ignores_unknown_values():
    b = TargetBook(2.5)
    b.update("drone1", 0, (0.0, 0.0), 0.0, 30)                   # 0 = unknown
    b.update("drone2", 0, (0.2, 0.0), 2.2, 30)
    assert b.get(0).size_m == pytest.approx(2.2)
