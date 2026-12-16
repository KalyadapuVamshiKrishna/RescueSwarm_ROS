"""Dedupe: repeat sightings become one target; confirmation needs frames."""
import numpy as np
import pytest

from rs_drone.targets import TargetList


def test_repeat_sightings_merge_into_one_target():
    rng = np.random.default_rng(1)
    tl = TargetList(radius=2.5, min_frames=5)
    people = np.array([[0.0, 0.0], [10.0, 0.0], [10.0, 3.0]])   # last two 3 m apart: still separate
    for f in range(40):
        for p in people:
            tl.add(p + rng.normal(0, 0.05, 2), t=f)
    assert len(tl.targets) == 3
    for p in people:
        assert min(np.linalg.norm(t.xy - p) for t in tl.targets) < 0.05


def test_confirmation_counts_frames_not_detections():
    tl = TargetList(radius=2.5, min_frames=3)
    for _ in range(5):
        tl.add([1.0, 1.0], t=0.0)        # five detections, one frame
    assert tl.confirmed() == []
    tl.add([1.0, 1.0], t=0.1)
    tl.add([1.0, 1.0], t=0.2)
    assert len(tl.confirmed()) == 1


def test_two_targets_that_drift_together_merge():
    tl = TargetList(radius=2.0, min_frames=1)
    tl.add([0.0, 0.0], 0)
    tl.add([3.0, 0.0], 1)                # separate (3 m)
    for k in range(10):
        tl.add([1.5, 0.0], 2 + k)        # joins one, pulls it to within 2 m of the other
    assert len(tl.targets) == 1


def test_served_targets_drop_out_of_unserved():
    tl = TargetList(radius=2.5, min_frames=1)
    a = tl.add([0, 0], 0)
    tl.add([50, 0], 0)
    a.served = True
    assert [t.xy.tolist() for t in tl.unserved()] == [[50.0, 0.0]]


def test_bad_settings_are_refused():
    with pytest.raises(ValueError):
        TargetList(radius=0, min_frames=1)


def test_size_is_the_mean_of_known_sizes():
    tl = TargetList(radius=2.5, min_frames=1)
    tl.add([0, 0], 0, 2.2)
    tl.add([0.1, 0], 1, 2.4)
    tg = tl.add([0, 0.1], 2)          # size unknown: not averaged in
    assert tg.size_m == pytest.approx(2.3)
