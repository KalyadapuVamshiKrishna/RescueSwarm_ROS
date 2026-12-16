"""Delivery sharing: early finisher starts at once, work is balanced, reload is counted."""
import numpy as np

from rs_gcs.allocate import Costs, DroneView, allocate

COSTS = Costs(speed_ms=10.0, handling_s=45.0, reload_s=120.0, takeoff_s=20.0, kits_total=6)


def view(name, xy, kits=6, pinned=None, home=None):
    return DroneView(name, np.array(xy, float), np.array(home or xy, float), kits, pinned)


def test_one_ready_drone_gets_everything_nearest_first():
    t = {0: (100.0, 0.0), 1: (20.0, 0.0), 2: (60.0, 0.0)}
    out = allocate([view("drone1", (0, 0))], t, COSTS)
    assert out["drone1"] == [1, 2, 0]


def test_two_ready_drones_split_evenly():
    t = {i: (50.0 + 10 * i, 0.0) for i in range(4)} | {i + 4: (-50.0 - 10 * i, 0.0) for i in range(4)}
    out = allocate([view("drone1", (30, 0)), view("drone2", (-30, 0))], t, COSTS)
    assert len(out["drone1"]) == len(out["drone2"]) == 4
    assert all(t[g][0] > 0 for g in out["drone1"])                 # each takes the people on its side


def test_the_busy_drone_keeps_the_person_it_is_serving():
    t = {0: (10.0, 0.0), 1: (12.0, 0.0), 2: (-80.0, 0.0)}
    out = allocate([view("drone1", (0, 0), pinned=0), view("drone2", (-70, 0))], t, COSTS)
    assert out["drone1"][0] == 0 and 2 in out["drone2"]


def test_unequal_start_gives_the_faster_drone_more():
    # drone2 is far from everything: it should get fewer people
    t = {i: (20.0 * i, 0.0) for i in range(1, 7)}
    out = allocate([view("drone1", (0, 0)), view("drone2", (800, 800))], t, COSTS)
    assert len(out["drone1"]) > len(out["drone2"])


def test_a_drone_without_kits_pays_for_the_reload():
    t = {0: (30.0, 0.0), 1: (-30.0, 0.0)}
    out = allocate([view("drone1", (0, 0), kits=0), view("drone2", (0, 0), kits=6)], t, COSTS)
    assert len(out["drone2"]) >= 1 and len(out["drone1"]) <= 1


def test_nobody_ready_means_nothing_assigned():
    assert allocate([], {0: (1.0, 1.0)}, COSTS) == {}


def test_failed_attempt_goes_to_the_other_drone_if_it_can():
    t = {0: (10.0, 0.0)}
    out = allocate([view("drone1", (0, 0)), view("drone2", (40, 0))], t, COSTS, forbidden={0: {"drone1"}})
    assert out == {"drone1": [], "drone2": [0]}
    out = allocate([view("drone1", (0, 0))], t, COSTS, forbidden={0: {"drone1"}})   # nobody else: retry here
    assert out == {"drone1": [0]}
