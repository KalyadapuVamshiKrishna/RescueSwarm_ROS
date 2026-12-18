"""The coordinator as a whole, with fake drones (no ROS, no simulator)."""
from pathlib import Path

import numpy as np
import pytest
import yaml

from rs_gcs import split
from rs_gcs.coordinator import COMMAND_ABORT, COMMAND_NONE, COMMAND_RECALL, Coordinator

ROOT = Path(__file__).resolve().parents[4]
MISSION = yaml.safe_load(open(ROOT / "config/mission.yaml"))
DRONE = yaml.safe_load(open(ROOT / "config/drone.yaml"))
AREA = np.array([[0, 0], [316, 0], [316, 316], [0, 316]], float)
HOME1, HOME2 = (-30.0, 100.0), (-28.0, 102.0)          # launch grid, west of the area


def make(drones=("drone1", "drone2")):
    c = Coordinator(MISSION, DRONE, list(drones), AREA)
    return c


def status(c, name, now, xy=None, task="waiting", kits=6, done=False, cur=-1, armed=False):
    home = {"drone1": HOME1, "drone2": HOME2}[name]
    c.on_status(name, home if xy is None else xy, task, kits, done, cur, armed, now)


def boot(c, now=0.0):
    status(c, "drone1", now)
    status(c, "drone2", now)


def by_drone(outs):
    return {o.drone: o for o in outs}


def test_nothing_is_sent_before_start():
    c = make()
    boot(c)
    assert c.step(1.0) == []


def test_start_splits_the_area_and_staggers_the_altitudes():
    c = make()
    boot(c)
    c.on_operator("start", 1.0)
    out = by_drone(c.step(1.0))
    assert set(out) == {"drone1", "drone2"}
    a1, a2 = out["drone1"], out["drone2"]
    assert a1.command == a2.command == COMMAND_NONE
    assert split.area(a1.area) == pytest.approx(split.area(a2.area), rel=1e-3)
    assert split.area(a1.area) + split.area(a2.area) == pytest.approx(split.area(AREA), rel=1e-6)
    assert a2.alt_m - a1.alt_m == MISSION["coordination"]["search_altitude_stagger_m"]
    assert a1.alt_m == MISSION["search"]["altitude_m"]
    assert a1.deliveries == [] and a2.deliveries == []          # nobody has finished searching


def test_start_waits_until_it_knows_where_both_drones_are():
    c = make()
    status(c, "drone1", 0.0)
    c.on_operator("start", 1.0)
    assert c.step(1.0) == []
    status(c, "drone2", 2.0)
    assert len(c.step(2.0)) == 2


def test_unchanged_assignments_are_repeated_every_resend_s_with_the_same_seq():
    c = make()
    boot(c)
    c.on_operator("start", 1.0)
    first = by_drone(c.step(1.0))
    assert c.step(2.0) == []
    again = by_drone(c.step(1.0 + MISSION["coordination"]["resend_s"] + 0.1))
    assert again["drone1"].seq == first["drone1"].seq


def test_the_early_finisher_starts_delivering_at_once_including_the_others_people():
    c = make()
    boot(c)
    c.on_operator("start", 1.0)
    c.step(1.0)
    # drone2 is still searching and has found two people; drone1 has finished its search
    c.on_target("drone2", 0, (200.0, 100.0), 0.7, 60, 10.0)
    c.on_target("drone2", 1, (250.0, 200.0), 2.2, 60, 10.0)
    c.on_target("drone1", 0, (50.0, 150.0), 0.7, 60, 10.0)
    status(c, "drone1", 11.0, xy=(10.0, 100.0), task="standby", done=True, armed=True)
    status(c, "drone2", 11.0, xy=(200.0, 150.0), task="search", armed=True)
    out = by_drone(c.step(11.0))
    got = sorted(g for g, _, _ in out["drone1"].deliveries)
    assert got == [0, 1, 2]                                    # all three, drone2 is not ready
    assert "drone2" not in out or out["drone2"].deliveries == []


def test_work_moves_to_the_second_drone_when_it_finishes():
    c = make()
    boot(c)
    c.on_operator("start", 1.0)
    c.step(1.0)
    for i in range(6):
        c.on_target("drone1", i, (60.0 + 10 * i, 150.0), 0.7, 60, 10.0)
    status(c, "drone1", 11.0, xy=(10.0, 100.0), task="standby", done=True, armed=True)
    status(c, "drone2", 11.0, xy=(250.0, 150.0), task="search", armed=True)
    out = by_drone(c.step(11.0))
    assert len(out["drone1"].deliveries) == 6
    status(c, "drone2", 30.0, xy=(250.0, 150.0), task="standby", done=True, armed=True)
    out = by_drone(c.step(30.0))
    n1, n2 = len(out["drone1"].deliveries), len(out["drone2"].deliveries)
    assert n1 + n2 == 6 and n2 >= 1                             # the second drone took a share


def test_a_person_seen_by_both_drones_is_delivered_once():
    c = make()
    boot(c)
    c.on_operator("start", 1.0)
    c.step(1.0)
    c.on_target("drone1", 0, (158.0, 150.0), 0.7, 40, 10.0)
    c.on_target("drone2", 3, (158.6, 150.2), 0.7, 40, 10.0)
    assert len(c.tstate) == 1


def test_served_people_leave_the_lists_and_the_mission_completes():
    c = make()
    boot(c)
    c.on_operator("start", 1.0)
    c.step(1.0)
    c.on_target("drone1", 0, (60.0, 150.0), 0.7, 60, 10.0)
    status(c, "drone1", 11.0, xy=(10.0, 100.0), task="standby", done=True, armed=True)
    status(c, "drone2", 11.0, xy=(250.0, 150.0), task="standby", done=True, armed=True)
    out = by_drone(c.step(11.0))
    assert sum(len(o.deliveries) for o in out.values()) == 1
    c.on_delivery("drone1", 0, True, 20.0)
    status(c, "drone1", 21.0, xy=(60.0, 150.0), task="standby", done=True, armed=True)
    status(c, "drone2", 21.0, xy=(250.0, 150.0), task="standby", done=True, armed=True)
    assert all(o.command == COMMAND_NONE for o in c.step(21.0))
    outs = c.step(25.0)                                          # quiet for longer than QUIET_S
    assert c.phase == "recalled"
    assert {o.drone: o.command for o in outs} == {"drone1": COMMAND_RECALL, "drone2": COMMAND_RECALL}


def test_it_does_not_recall_while_a_drone_is_still_searching():
    c = make()
    boot(c)
    c.on_operator("start", 1.0)
    c.step(1.0)
    status(c, "drone1", 11.0, xy=(10.0, 100.0), task="standby", done=True, armed=True)
    status(c, "drone2", 11.0, xy=(250.0, 150.0), task="search", armed=True)
    for t in (11.0, 20.0, 40.0):
        c.step(t)
    assert c.phase == "running"


def test_a_failed_delivery_is_retried_by_the_other_drone_then_given_up():
    c = make()
    boot(c)
    c.on_operator("start", 1.0)
    c.step(1.0)
    c.on_target("drone1", 0, (60.0, 150.0), 0.7, 60, 10.0)
    status(c, "drone1", 11.0, xy=(10.0, 100.0), task="standby", done=True, armed=True)
    status(c, "drone2", 11.0, xy=(250.0, 150.0), task="standby", done=True, armed=True)
    c.step(11.0)
    c.on_delivery("drone1", 0, False, 20.0)                     # no visual lock
    out = by_drone(c.step(21.0))
    assert [g for g, _, _ in out["drone2"].deliveries] == [0]   # the other drone tries
    assert out["drone1"].deliveries == []
    c.on_delivery("drone2", 0, False, 40.0)                     # second failure: give up
    c.step(41.0)
    assert c.tstate[0]["status"] == "abandoned"
    assert all(len(v) == 0 for v in c.alloc.values())


def test_abort_holds_both_drones_and_a_later_recall_brings_them_home():
    c = make()
    boot(c)
    c.on_operator("start", 1.0)
    c.step(1.0)
    c.on_target("drone1", 0, (60.0, 150.0), 0.7, 60, 10.0)
    status(c, "drone1", 11.0, xy=(10.0, 100.0), task="standby", done=True, armed=True)
    c.on_operator("abort", 12.0)
    out = by_drone(c.step(12.0))
    assert {o.command for o in out.values()} == {COMMAND_ABORT} and all(o.deliveries == [] for o in out.values())
    c.on_operator("recall", 30.0)
    out = by_drone(c.step(30.0))
    assert {o.command for o in out.values()} == {COMMAND_RECALL}
    assert out["drone1"].seq > 1


def test_start_after_abort_is_ignored():
    c = make()
    boot(c)
    c.on_operator("abort", 1.0)
    c.on_operator("start", 2.0)
    assert c.phase == "aborted"


def test_one_drone_gets_the_whole_area():
    c = make(("drone1",))
    status(c, "drone1", 0.0)
    c.on_operator("start", 1.0)
    out = c.step(1.0)
    assert len(out) == 1 and split.area(out[0].area) == pytest.approx(split.area(AREA))


def test_the_map_can_be_loaded_after_the_coordinator_exists():
    c = Coordinator(MISSION, DRONE, ["drone1", "drone2"], None)
    boot(c)
    c.on_operator("start", 1.0)
    assert c.step(1.0) == [] and c.phase == "idle"             # no map: START is refused, not stuck
    c.set_area(AREA)
    assert c.on_operator("start", 2.0) is True
    assert len(c.step(2.0)) == 2


def test_the_map_cannot_change_once_the_mission_started():
    c = make()
    boot(c)
    c.on_operator("start", 1.0)
    with pytest.raises(ValueError, match="before START"):
        c.set_area(AREA)


def test_a_degenerate_map_is_refused():
    c = Coordinator(MISSION, DRONE, ["drone1", "drone2"], None)
    with pytest.raises(ValueError):
        c.set_area([[0, 0], [1, 1]])


def test_operator_commands_say_whether_they_were_accepted():
    c = make()
    assert c.on_operator("recall", 1.0) is True
    assert c.on_operator("start", 2.0) is False                # too late
    assert c.on_operator("abort", 3.0) is False


def test_four_drones_get_four_equal_areas_on_four_layers():
    homes = {"drone1": (-30, 0), "drone2": (-30, 4), "drone3": (-26, 0), "drone4": (-26, 4)}
    c = Coordinator(MISSION, DRONE, list(homes), AREA)
    for n, h in homes.items():
        c.on_status(n, h, "standby", 6, False, -1, False, 0.0)
    c.on_operator("start", 0.0)
    out = by_drone(c.step(0.0))
    assert set(out) == set(homes)
    for a in out.values():
        assert split.area(a.area) == pytest.approx(split.area(AREA) / 4, rel=1e-3)
    alts = sorted(a.alt_m for a in out.values())
    stag = MISSION["coordination"]["search_altitude_stagger_m"]
    assert alts == [MISSION["search"]["altitude_m"] + i * stag for i in range(4)]


def test_a_fleet_above_the_altitude_ceiling_is_refused():
    m = {**MISSION, "coordination": {**MISSION["coordination"], "max_altitude_m": 70}}
    Coordinator(m, DRONE, ["drone1", "drone2"], AREA)                 # 50 / 65 m: fine
    with pytest.raises(ValueError):
        Coordinator(m, DRONE, ["drone1", "drone2", "drone3"], AREA)    # 80 m: too high

