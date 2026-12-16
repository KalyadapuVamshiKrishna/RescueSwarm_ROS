"""The GCS node's page interface, without a simulator: map upload, commands, state."""
import json
import os
from pathlib import Path

import pytest
import rclpy

from rs_detector.geotag import enu_to_geo
from rs_gcs.gcs_node import GcsNode
from rs_interfaces.msg import DroneStatus, TargetReport

ROOT = Path(__file__).resolve().parents[4]
O = (None, None)


def kml_for(poly_xy, origin):
    pts = [enu_to_geo(x, y, *origin) for x, y in poly_xy]
    pts.append(pts[0])
    c = " ".join(f"{lon:.8f},{lat:.8f},0" for lat, lon in pts)
    return (f'<?xml version="1.0"?><kml xmlns="http://www.opengis.net/kml/2.2"><Document><Placemark><Polygon>'
            f"<outerBoundaryIs><LinearRing><coordinates>{c}</coordinates></LinearRing></outerBoundaryIs>"
            f"</Polygon></Placemark></Document></kml>")


@pytest.fixture(scope="module")
def ros():
    os.environ["RS_PROJECT_ROOT"] = str(ROOT)
    rclpy.init()
    yield
    rclpy.try_shutdown()


@pytest.fixture
def node(ros):
    n = GcsNode()
    yield n
    n.destroy_node()


def status(name, x, y, task="waiting", armed=False, done=False):
    m = DroneStatus()
    m.drone, m.task, m.armed, m.search_done, m.current_target = name, task, armed, done, -1
    m.lat, m.lon = enu_to_geo(x, y, *O_REF)
    m.height_agl_m, m.heading_deg, m.battery_v, m.battery_pct, m.kits_left = 0.0, 90.0, 24.5, 88.0, 6
    return m


import yaml  # noqa: E402
_m = yaml.safe_load(open(ROOT / "config/mission.yaml"))["origin"]
O_REF = (_m["lat_deg"], _m["lon_deg"])
SQUARE = [(0, 0), (316, 0), (316, 316), (0, 316)]


def test_state_before_anything_is_loaded(node):
    s = node.state()
    assert s["phase"] == "idle" and s["area"] is None and set(s["drones"]) == {"drone1", "drone2"}
    assert not any(d["online"] for d in s["drones"].values())
    json.dumps(s)                                      # must be serialisable for /state.json


def test_map_upload_then_start(node):
    with pytest.raises(ValueError, match="load the map"):
        node.command("start")
    r = node.set_area_kml(kml_for(SQUARE, O_REF))
    assert r["area_ha"] == pytest.approx(9.9856, rel=1e-3)
    assert node.state()["area_ha"] == pytest.approx(9.9856, rel=1e-3)
    node.on_status(status("drone1", -30, 100))
    node.on_status(status("drone2", -28, 102))
    s = node.state()
    assert all(d["online"] for d in s["drones"].values())
    assert s["drones"]["drone1"]["heading_deg"] == pytest.approx(90.0)
    assert s["drones"]["drone1"]["battery_v"] == pytest.approx(24.5)
    assert node.command("start")["phase"] == "running"
    with pytest.raises(ValueError, match="before START"):
        node.set_area_kml(kml_for(SQUARE, O_REF))
    with pytest.raises(ValueError, match="not possible"):
        node.command("start")
    assert node.command("abort")["phase"] == "aborted"
    assert node.command("recall")["phase"] == "recalled"


def test_a_bad_map_is_refused_with_a_reason(node):
    with pytest.raises(ValueError, match="crosses itself"):
        node.set_area_kml(kml_for([(0, 0), (316, 316), (316, 0), (0, 316)], O_REF))
    with pytest.raises(ValueError, match="accepts"):
        node.set_area_kml(kml_for([(0, 0), (20, 0), (20, 20), (0, 20)], O_REF))
    assert node.state()["area"] is None


def test_people_and_trails_reach_the_page(node):
    node.set_area_kml(kml_for(SQUARE, O_REF))
    node.on_status(status("drone1", -30, 100))
    node.on_status(status("drone1", -20, 100))
    t = TargetReport()
    t.drone, t.id, t.size_m, t.frames = "drone1", 0, 0.7, 40
    t.lat, t.lon = enu_to_geo(100.0, 120.0, *O_REF)
    node.on_target(t)
    s = node.state()
    assert [p["id"] for p in s["people"]] == [0] and s["people"][0]["status"] == "open"
    assert len(s["drones"]["drone1"]["trail"]) == 2
