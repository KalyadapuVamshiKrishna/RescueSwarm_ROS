"""Mission node under the GCS (Phase 6): what it does with assignments and commands.
No simulator: the node is built without MAVROS, and messages are fed to its callbacks."""
import math
import os
from pathlib import Path

import numpy as np
import pytest
import rclpy
import yaml

from rs_detector.geotag import enu_to_geo, geo_to_enu
from rs_drone.mission import AssignedTarget, GcsLost, Interrupted, Mission, TakenOver
from rs_interfaces.msg import Assignment, DeliveryTarget, Detection, DetectionArray

ROOT = Path(__file__).resolve().parents[4]
ORIGIN = (47.0, 8.0)


@pytest.fixture(scope="module")
def ros():
    os.environ["RS_PROJECT_ROOT"] = str(ROOT)
    rclpy.init(args=["--ros-args", "-p", "gcs:=true", "-p", "drone:=drone1"])
    yield
    rclpy.try_shutdown()


@pytest.fixture
def node(ros):
    n = Mission()
    n.origin = ORIGIN
    yield n
    n.destroy_node()


def assignment(drone="drone1", seq=1, command=0, deliveries=(), alt=0.0, area=()):
    m = Assignment()
    m.drone, m.seq, m.command, m.search_alt_m = drone, seq, command, float(alt)
    m.area_lat = [a[0] for a in area]
    m.area_lon = [a[1] for a in area]
    for tid, (x, y), size in deliveries:
        d = DeliveryTarget()
        d.id, d.size_m = tid, float(size)
        d.lat, d.lon = enu_to_geo(x, y, *ORIGIN)
        m.deliveries.append(d)
    return m


def test_assignment_is_converted_to_local_metres(node):
    node.on_assignment(assignment(deliveries=[(7, (12.0, -30.0), 0.7), (9, (50.0, 5.0), 2.2)]))
    assert set(node.assigned) == {7, 9}
    assert np.allclose(node.assigned[7].xy, [12.0, -30.0], atol=0.01)
    assert node.assigned[9].size_m == pytest.approx(2.2)
    assert len(node.pending_deliveries()) == 2


def test_other_drones_and_old_assignments_are_ignored(node):
    node.on_assignment(assignment(seq=5, deliveries=[(1, (0.0, 0.0), 0.7)]))
    node.on_assignment(assignment(drone="drone2", seq=9, deliveries=[(2, (1.0, 1.0), 0.7)]))
    node.on_assignment(assignment(seq=4, deliveries=[(3, (2.0, 2.0), 0.7)]))     # older than 5
    assert set(node.assigned) == {1}
    assert node.assignment.seq == 5


def test_newer_assignment_moves_open_targets_but_not_served_ones(node):
    node.on_assignment(assignment(seq=1, deliveries=[(1, (0.0, 0.0), 0.7), (2, (10.0, 10.0), 0.7)]))
    node.assigned[2].served = True
    node.on_assignment(assignment(seq=2, deliveries=[(1, (3.0, 4.0), 0.7), (2, (99.0, 99.0), 0.7)]))
    assert np.allclose(node.assigned[1].xy, [3.0, 4.0], atol=0.01)
    assert np.allclose(node.assigned[2].xy, [10.0, 10.0], atol=0.01)
    assert [t.id for t in node.pending_deliveries()] == [1]


def test_abort_and_recall_interrupt_once(node):
    node.check_command()                                   # nothing assigned: no error
    node.on_assignment(assignment(seq=1, command=Assignment.COMMAND_ABORT))
    with pytest.raises(Interrupted) as e:
        node.check_command()
    assert e.value.command == Assignment.COMMAND_ABORT
    node.cmd_seen = Assignment.COMMAND_ABORT               # handled: it must not fire again
    node.check_command()
    node.on_assignment(assignment(seq=2, command=Assignment.COMMAND_RECALL))
    with pytest.raises(Interrupted):
        node.check_command()


def test_commands_are_ignored_outside_gcs_mode(ros):
    n = Mission()
    n.gcs = False
    n.command = Assignment.COMMAND_RECALL
    n.check_command()
    n.destroy_node()


def test_search_spacing_follows_the_altitude(node):
    node.use_altitude(50.0)
    # (1920 - 2 x 20) / fx x 50 with fx = 960 / tan(32.5 deg) (HFOV 65 deg)
    fx = 960 / math.tan(math.radians(32.5))
    assert node.swath_w == pytest.approx(1880 / fx * 50, rel=1e-6)
    assert node.spacing == pytest.approx(0.8 * node.swath_w, rel=1e-6)
    w50 = node.swath_w
    node.use_altitude(55.0)
    assert node.swath_w == pytest.approx(w50 * 1.1, rel=1e-6)
    with pytest.raises(ValueError):
        node.use_altitude(10.0)                            # below the rules' minimum


def test_visual_lock_follows_a_sighting_near_the_assigned_target(node):
    tg = AssignedTarget(3, (20.0, 20.0), 0.7)
    node.target_setpoint = tg
    node.recent, node.last_lock_t = [], None

    def frame(xy, t):
        m = DetectionArray()
        m.header.stamp.sec = t
        d = Detection()
        d.lat, d.lon = enu_to_geo(*xy, *ORIGIN)
        m.detections.append(d)
        return m

    node.on_detections(frame((60.0, 60.0), 1))             # someone else, far away
    assert node.last_lock_t is None
    node.on_detections(frame((20.3, 19.8), 2))             # the person being served
    assert node.last_lock_t is not None and len(node.recent) == 1


def test_people_the_gcs_takes_away_are_dropped_unless_in_progress(node):
    node.on_assignment(assignment(seq=1, deliveries=[(1, (0.0, 0.0), 0.7), (2, (5.0, 5.0), 0.7),
                                                      (3, (9.0, 9.0), 0.7)]))
    node.assigned[3].served = True
    node.target_setpoint = node.assigned[2]                       # being served now
    node.on_assignment(assignment(seq=2, deliveries=[]))
    assert set(node.assigned) == {2, 3}                           # 1 went to the other drone


def flying(node, mode="GUIDED"):
    node.flying_guided = True
    node.state.connected, node.state.armed, node.state.mode = True, True, mode


def test_gcs_lost_only_while_flying_and_repeats_keep_the_link_alive(node):
    node.on_assignment(assignment(seq=3))
    node.check_command()                                   # on the ground: never "lost"
    node.last_gcs_t = node.now() - node.gcs_lost_s - 1
    node.check_command()                                   # still on the ground
    flying(node)
    with pytest.raises(GcsLost):
        node.check_command()
    node.on_assignment(assignment(seq=3))                  # an unchanged repeat (same seq) is a sign of life
    node.check_command()
    assert node.assignment.seq == 3
    node.last_gcs_t = node.now() - node.gcs_lost_s - 1
    node.holding_for_gcs = True                            # already holding: no second alarm
    node.check_command()


def test_the_autopilot_taking_over_stops_the_mission(node):
    flying(node)
    node.check_command()
    node.state.mode = "RTL"                                # battery failsafe or the pilot
    with pytest.raises(TakenOver) as e:
        node.check_command()
    assert e.value.mode == "RTL"
    node.flying_guided = False                             # our own LAND (go_home_and_land) is not a takeover
    node.state.mode = "LAND"
    node.check_command()


def test_standalone_mode_never_waits_for_a_gcs(ros):
    n = Mission()
    n.gcs = False
    n.flying_guided = True
    n.state.connected, n.state.armed, n.state.mode = True, True, "GUIDED"
    n.last_gcs_t = n.now() - 1000
    n.check_command()
    n.destroy_node()


def test_note_can_mix_severities(node):
    # rclpy raises if one call line logs with two severities; note() must not
    node.note("info first")
    node.note("then a warning", "warn")
    node.note("and an error", "error")
    node.note("info again")
    assert [r["msg"] for r in node.log_rows[-4:]] == ["info first", "then a warning", "and an error", "info again"]
