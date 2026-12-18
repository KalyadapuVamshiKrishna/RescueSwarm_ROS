"""Batch runner pieces that need no simulator: port blocks, run list, coverage geometry."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "runner"))
from batch import expand  # noqa: E402
from metrics import Camera, coverage, detection_times, recall_precision  # noqa: E402
from rs_bringup.project import in_block  # noqa: E402

SIM = yaml.safe_load(open(ROOT / "config/sim.yaml"))
MISSION = yaml.safe_load(open(ROOT / "config/mission.yaml"))
DRONE = yaml.safe_load(open(ROOT / "config/drone.yaml"))


def test_port_blocks_never_overlap():
    per = SIM["batch"]["instances_per_block"]
    used = {}
    for block in range(0, SIM["batch"]["max_parallel"] + 2):
        for name, d in SIM["drones"].items():
            s = in_block(d, block, per)
            for k in ("mavlink_tcp_port", "gcs_tcp_port", "gazebo_json_port"):
                assert s[k] not in used, (block, name, k, used.get(s[k]))
                used[s[k]] = (block, name, k)
            # ArduPilot SITL's own rule: port = base + 10 x instance
            assert s["mavlink_tcp_port"] == 5760 + 10 * s["sitl_instance"]
            assert s["gazebo_json_port"] == 9002 + 10 * s["sitl_instance"]
    assert in_block(SIM["drones"]["drone1"], 0, per) == SIM["drones"]["drone1"]


def test_batch_expands_to_unique_runs():
    batch = {"id": "t", "scenarios": ["config/scenarios/base_rect.yaml", "config/scenarios/base_strip.yaml"],
             "seeds": [1, 2], "detector_variants": {"a": {}, "b": {"miss_rate": 0.1}}}
    runs = expand(batch)
    assert len(runs) == 8 and len({r[0] for r in runs}) == 8
    rid, sc, v = runs[1]
    assert rid == "base_rect-s1-b" and sc["seed"] == 1 and sc["detector"]["miss_rate"] == 0.1
    assert sc["detector"]["mode"] == "oracle"                 # the scenario's own settings are kept


def test_camera_footprint_matches_the_planner_swath():
    cam = Camera(DRONE, MISSION)
    alt = MISSION["search"]["altitude_m"]
    yaw = math.pi / 2                                          # nose north
    fp = cam.footprint(np.array([0, 0, alt]), (0, 0, math.sin(yaw / 2), math.cos(yaw / 2)), 0.0)
    width = (cam.w - 2 * MISSION["detector"]["edge_margin_px"]) / cam.f * alt
    assert np.ptp(fp[:, 0]) == pytest.approx(width, rel=1e-6)     # across the track = image width
    assert fp[0, 1] > 0 and fp[0, 0] < 0                          # image top-left = ahead-left


def test_tilted_or_low_frames_do_not_count():
    cam = Camera(DRONE, MISSION)
    a = math.radians(MISSION["detector"]["geotag_max_tilt_deg"] + 5)
    assert cam.footprint(np.array([0, 0, 50.0]), (math.sin(a / 2), 0, 0, math.cos(a / 2)), 0.0) is None
    assert cam.footprint(np.array([0, 0, MISSION["detector"]["geotag_min_height_m"] - 0.5]), (0, 0, 0, 1), 0.0) is None


def test_coverage_sees_a_gap_between_two_passes():
    cam = Camera(DRONE, MISSION)
    q = (0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    passes = {"d": [(0, x, y, 50.0, *q) for x in (-40.0, 40.0) for y in np.arange(-50, 51, 5.0)]}
    pct, _, _ = coverage([[-60, -40], [60, -40], [60, 40], [-60, 40]], passes, cam, 0.0)
    assert 80 < pct < 100                                          # two 62 m swaths 80 m apart leave a strip


def test_detection_times_and_recall_precision():
    people = [{"id": "p0", "x": 0.0, "y": 0.0}, {"id": "p1", "x": 50.0, "y": 0.0}]
    events = [(10.0, "new person 0 at (0.3, 0.1) from drone1"), (20.0, "new person 1 at (80.0, 0.0) from drone2"),
              (30.0, "new person 2 at (49.6, 0.2) from drone2")]
    assert detection_times(events, people, 1.0) == {"p0": 10.0, "p1": 30.0}
    found, false, rec, prec = recall_precision({"0": {"xy": [0.3, 0.1]}, "1": {"xy": [80.0, 0.0]},
                                                "2": {"xy": [49.6, 0.2]}}, people, 1.0)
    assert found == {"p0", "p1"} and false == ["1"] and rec == 1.0 and prec == pytest.approx(2 / 3)
