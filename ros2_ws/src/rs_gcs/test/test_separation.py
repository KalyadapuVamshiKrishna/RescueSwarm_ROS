"""Step 6: keeping the two drones apart (launch pad, delivery spacing, distance monitor)."""
from pathlib import Path

import numpy as np
import yaml

from rs_gcs.coordinator import Coordinator

ROOT = Path(__file__).resolve().parents[4]
MISSION = yaml.safe_load(open(ROOT / "config/mission.yaml"))
DRONE = yaml.safe_load(open(ROOT / "config/drone.yaml"))
CO = MISSION["coordination"]
AREA = np.array([[0, 0], [316, 0], [316, 316], [0, 316]], float)
HOME = {"drone1": (-1.0, -1.0), "drone2": (1.0, 1.0)}          # opposite corners of the grid


def st(c, name, now, xy=None, h=0.0, armed=False, pad=False, task="standby", done=False, cur=-1, kits=6):
    c.on_status(name, HOME[name] if xy is None else xy, task, kits, done, cur, armed, now, height=h, pad_request=pad)


def started():
    c = Coordinator(MISSION, DRONE, ["drone1", "drone2"], AREA)
    st(c, "drone1", 0)
    st(c, "drone2", 0)
    c.on_operator("start", 0)
    c.step(0)
    return c


def clear(c, now):
    return {a.drone: a.pad_clear for a in c.step(now)} | {n: c.pad_grant == n for n in c.drones}


def test_take_offs_are_one_at_a_time():
    c = started()
    st(c, "drone1", 1, pad=True)
    st(c, "drone2", 1, pad=True)
    g = clear(c, 1)
    assert g["drone1"] and not g["drone2"]                      # first drone first
    st(c, "drone1", 5, h=30, armed=True, pad=True)               # climbing over the pad
    assert not clear(c, 5)["drone2"]
    st(c, "drone1", 10, xy=(15, 0), h=50, armed=True)            # out, but inside the zone
    assert not clear(c, 10)["drone2"]
    st(c, "drone1", 15, xy=(CO["pad_zone_radius_m"] + 1, 0), h=50, armed=True)
    g = clear(c, 15)
    assert g["drone2"] and not g["drone1"]


def test_landing_waits_for_the_other_to_leave_the_pad():
    c = started()
    st(c, "drone1", 1, xy=(100, 0), h=50, armed=True)
    st(c, "drone2", 1, xy=(5, 5), h=40, armed=True)              # drone2 near the pad, not asking
    st(c, "drone1", 2, xy=(100, 0), h=50, armed=True, pad=True, task="return")
    assert not clear(c, 2)["drone1"]
    st(c, "drone2", 3, xy=(80, 80), h=65, armed=True)
    assert clear(c, 3)["drone1"]


def test_the_pad_is_freed_after_landing_and_goes_to_the_next():
    c = started()
    st(c, "drone1", 1, xy=(100, 0), h=50, armed=True, pad=True, task="return")
    st(c, "drone2", 1, xy=(-100, 0), h=65, armed=True, pad=True, task="return")
    assert clear(c, 1)["drone1"]                                 # list order breaks the tie
    st(c, "drone1", 20, h=10, armed=True, pad=True, task="return")
    st(c, "drone2", 20, xy=(-100, 0), h=65, armed=True, pad=True, task="return")
    assert not clear(c, 20)["drone2"]
    st(c, "drone1", 30, h=0, armed=False)                        # landed and disarmed
    st(c, "drone2", 30, xy=(-100, 0), h=65, armed=True, pad=True, task="return")
    assert clear(c, 31)["drone2"]


def test_a_drone_on_the_ground_does_not_block_a_landing():
    c = started()
    st(c, "drone2", 1, pad=True)                                 # on the ground, wants to take off
    st(c, "drone1", 1, xy=(100, 0), h=50, armed=True, pad=True, task="return")
    assert clear(c, 1)["drone1"]                                 # landing first


def test_people_close_to_the_other_drones_target_wait():
    c = started()
    c.on_target("drone1", 0, (100, 100), 1.0, 5, 1)
    c.on_target("drone1", 1, (105, 100), 1.0, 5, 1)              # 5 m apart
    c.on_target("drone1", 2, (200, 200), 1.0, 5, 1)
    st(c, "drone1", 2, xy=(100, 100), h=10, armed=True, done=True, cur=0, task="deliver", kits=1)
    st(c, "drone2", 2, xy=(150, 100), h=65, armed=True, done=True, task="standby")
    c.step(2)
    assert 1 not in c.alloc["drone2"]                            # too close to drone1's person
    st(c, "drone1", 30, xy=(100, 100), h=50, armed=True, done=True, task="standby", kits=0)
    c.on_delivery("drone1", 0, True, 30)
    st(c, "drone1", 31, xy=(300, 300), h=50, armed=True, done=True, task="standby", kits=0)
    c.step(31)
    assert 1 in c.alloc["drone2"]


def test_the_monitor_keeps_the_smallest_distance_and_logs_a_breach():
    c = started()
    st(c, "drone1", 1, xy=(0, 0), h=50, armed=True)
    st(c, "drone2", 1, xy=(30, 0), h=65, armed=True)
    c.step(1)
    assert abs(c.separation_now() - np.hypot(30, 15)) < 1e-6
    st(c, "drone2", 2, xy=(3, 0), h=55, armed=True)
    c.step(2)
    c.step(3)
    assert c.summary()["min_separation_m"] == round(np.hypot(3, 5), 2)
    assert sum("SEPARATION" in t for _, t in c.events) == 1      # once per breach
    st(c, "drone2", 4, h=1.0, armed=True)                        # on the ground: not airborne
    assert c.separation_now() is None


def test_a_drone_under_autopilot_control_holds_the_pad():
    """Battery failsafe RTL (task "override"): it lands without asking, so nobody else is
    cleared for the pad until it is down."""
    c = started()
    st(c, "drone1", 1, xy=(150, 0), h=50, armed=True, task="override")
    c.info["drone1"].mode = "RTL"
    st(c, "drone2", 1, pad=True)                                  # on the ground, wants to take off
    assert not clear(c, 1)["drone2"]
    assert any("launch pad held for drone1" in t for _, t in c.events)
    st(c, "drone1", 60, h=0, armed=False, task="override")        # landed
    st(c, "drone2", 60, pad=True)
    assert clear(c, 60)["drone2"]


def test_rtl_mode_alone_holds_the_pad_unless_it_is_the_cleared_drone():
    c = started()
    c.on_status("drone1", (150, 0), "return", 6, True, -1, True, 1, height=50, mode="RTL")
    st(c, "drone2", 1, pad=True)
    assert not clear(c, 1)["drone2"]
    c = started()                                                  # our own LAND after a clearance is fine
    c.on_status("drone1", (150, 0), "return", 6, True, -1, True, 1, height=50, pad_request=True, mode="GUIDED")
    assert clear(c, 1)["drone1"]
    c.on_status("drone1", (0, 0), "return", 6, True, -1, True, 20, height=8, pad_request=True, mode="LAND")
    st(c, "drone2", 20, pad=True)
    assert c._pad_blockers() == [] and clear(c, 20)["drone1"]


def test_a_drone_out_of_contact_in_the_air_holds_the_pad_until_it_is_back():
    c = started()
    st(c, "drone1", 1, xy=(150, 0), h=50, armed=True, task="search")
    st(c, "drone2", 1, pad=True)
    clear(c, 1)                                                    # drone2 cleared at once
    c = started()
    st(c, "drone1", 1, xy=(150, 0), h=50, armed=True, task="search")
    st(c, "drone2", 1)
    c.step(1)
    st(c, "drone2", 1 + CO["status_timeout_s"] + 1, pad=True)      # drone1 silent since t=1
    assert not clear(c, 1 + CO["status_timeout_s"] + 1)["drone2"]
    assert any("drone1: link lost" in t for _, t in c.events)
    t = 2 * CO["status_timeout_s"] + 5
    st(c, "drone1", t, xy=(150, 0), h=50, armed=True, task="search")
    st(c, "drone2", t, pad=True)
    assert clear(c, t)["drone2"]
    assert any("drone1: link back" in t for _, t in c.events)


def test_an_unused_clearance_is_withdrawn_when_the_pad_becomes_held():
    c = started()
    st(c, "drone1", 1, xy=(150, 0), h=50, armed=True, task="search")
    st(c, "drone2", 1, pad=True)
    assert clear(c, 1)["drone2"]                                   # cleared, still on the ground
    st(c, "drone1", 2, xy=(150, 0), h=50, armed=True, task="override")
    st(c, "drone2", 2, pad=True)
    assert not clear(c, 2)["drone2"]
    assert any("withdrawn" in t for _, t in c.events)


def test_a_drone_under_autopilot_control_gets_no_deliveries():
    c = started()
    st(c, "drone1", 1, xy=(100, 100), h=50, armed=True, task="override", done=True)
    st(c, "drone2", 1, xy=(200, 200), h=65, armed=True, task="standby", done=True)
    c.on_target("drone2", 0, (110, 110), 0.7, 10, 1)
    c.step(2)
    assert c.alloc["drone1"] == [] and len(c.alloc["drone2"]) == 1
