"""The GCS node's wiring: ROS message in -> coordinator -> ROS message out.

The coordinator has its own tests; these check the thin layer around it, where a field
that is not copied (pad_clear, 2026-12-17) breaks a live run while every logic test passes.
"""
import math
import os
from pathlib import Path

import pytest
import rclpy
from std_msgs.msg import String

from rs_detector.geotag import enu_to_geo
from rs_gcs.gcs_node import GcsNode
from rs_interfaces.msg import DeliveryReport, DroneStatus, OperatorCmd, TargetReport

ROOT = Path(__file__).resolve().parents[4]
AREA = [(0, 0), (316, 0), (316, 316), (0, 316)]


@pytest.fixture(scope="module")
def ros():
    os.environ["RS_PROJECT_ROOT"] = str(ROOT)
    rclpy.init(args=["--ros-args", "-p", "sim_faults:=true"])
    yield
    rclpy.try_shutdown()


@pytest.fixture
def node(ros):
    n = GcsNode()
    n.sent = []
    n.pub.publish = n.sent.append              # capture instead of sending
    n.co.set_area(AREA)
    yield n
    n.destroy_node()


def status(node, drone, xy=(-1.0, -1.0), h=0.0, armed=False, task="standby", mode="GUIDED", pad=False,
           done=False, target=-1, battery_v=22.5):
    m = DroneStatus()
    m.drone, m.task, m.mode, m.armed = drone, task, mode, armed
    m.lat, m.lon = enu_to_geo(xy[0], xy[1], *node.o)
    m.height_agl_m, m.pad_request, m.search_done, m.current_target = float(h), pad, done, target
    m.kits_left, m.battery_v, m.battery_pct, m.heading_deg = 6, battery_v, -1.0, 0.0
    return m


def sent_to(node, drone):
    return [m for m in node.sent if m.drone == drone]


def test_status_fields_reach_the_coordinator(node):
    node.on_status(status(node, "drone1", xy=(10.0, 20.0), h=42.0, armed=True, task="override", mode="RTL", pad=True))
    i = node.co.info["drone1"]
    assert i.mode == "RTL" and i.task == "override" and i.armed and i.pad_request
    assert i.height == pytest.approx(42.0)
    assert math.dist(i.xy, (10.0, 20.0)) < 0.05
    s = node.state()["drones"]["drone1"]
    assert s["mode"] == "RTL" and s["online"]


def test_assignment_message_carries_area_layer_and_pad_clearance(node):
    for d in ("drone1", "drone2"):
        node.on_status(status(node, d))
    node.co.on_operator("start", node.now())
    node.tick()
    m = sent_to(node, "drone1")[-1]
    assert len(m.area_lat) >= 3 and len(m.area_lat) == len(m.area_lon)
    assert m.search_alt_m == pytest.approx(node.co.alt["drone1"])
    assert not m.pad_clear
    node.on_status(status(node, "drone1", pad=True))
    node.on_status(status(node, "drone2"))
    node.tick()
    assert sent_to(node, "drone1")[-1].pad_clear            # the field the 2026-12-17 run lost


def test_target_and_delivery_reports_are_converted(node):
    m = TargetReport()
    m.drone, m.id, m.size_m, m.frames = "drone2", 4, 0.7, 30
    m.lat, m.lon = enu_to_geo(100.0, 50.0, *node.o)
    node.on_target(m)
    (gid,) = node.co.tstate
    assert math.dist(node.co.book.get(gid).xy, (100.0, 50.0)) < 0.05
    r = DeliveryReport()
    r.drone, r.target_id, r.state = "drone2", gid, DeliveryReport.STATE_SERVED
    node.on_delivery(r)
    assert node.co.tstate[gid]["status"] == "served"


def test_sim_fault_hook_cuts_one_drone_both_ways(node):
    for d in ("drone1", "drone2"):
        node.on_status(status(node, d))
    node.co.on_operator("start", node.now())
    node.on_link_fault(String(data="drone1 3600"))
    node.sent.clear()
    node.tick()
    assert sent_to(node, "drone1") == [] and sent_to(node, "drone2")
    node.on_status(status(node, "drone1", task="search"))       # dropped: the link is down
    assert node.co.info["drone1"].task == "standby"
    node.muted["drone1"] = node.now() - 1                      # link back
    node.on_status(status(node, "drone1", task="search"))
    assert node.co.info["drone1"].task == "search"


def test_operator_cli_repeats_count_once_on_the_topic(node):
    for _ in range(3):                                         # operator_cli sends each command 3 times
        node.on_operator(OperatorCmd(cmd=OperatorCmd.CMD_START))
    assert node.co.phase == "running"
    assert [t for _, t in node.co.events if "operator" in t] == ["operator: START"]
    node.on_operator(OperatorCmd(cmd=OperatorCmd.CMD_RECALL))  # a different command goes through at once
    assert node.co.phase == "recalled"
