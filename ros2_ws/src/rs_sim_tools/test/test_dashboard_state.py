"""Dashboard state aggregation and JSON building (no ROS, no HTTP)."""
import json

import pytest

from rs_sim_tools.dashboard_state import DashboardState, param_rows, search_geometry, status_word

MISSION = {
    "rules": {"time_cap_s": 1800, "time_target_s": 300, "delivery_accuracy_m": 1.0},
    "search": {"altitude_m": 30, "line_overlap": 0.2, "dedupe_radius_m": 2.5, "min_frames_per_target": 2},
    "detector": {"edge_margin_px": 20},
}
DRONE = {
    "camera": {"hfov_deg": None, "sensor_px": [4056, 3040], "pixel_size_um": 1.55, "focal_length_mm": 6.0,
               "image_px": [1920, 1080]},
    "airframe": {"landing_gear_height_m": 0.25},
    "mass": {"rest_box_height_m": 0.10},
}
SQUARE = [[0, 0], [100, 0], [100, 100], [0, 100]]
GRID = [[-30, -30], [-26, -30], [-26, -26], [-30, -26]]

YAML = """\
search:
  # Spacing comment. proposed: 20 %
  line_overlap: 0.20
  altitude_m: 30              # given: search altitude
  nothing: 1
delivery:
  drop_height_m: 5.0          # provisional
reload:
  battery_swap: null          # TO CONFIRM - swapped?
"""


def state(**kw):
    return DashboardState("drone1", MISSION, DRONE, polygon=SQUARE, launch=GRID, **kw)


def test_status_words_from_comments():
    assert status_word(YAML, "search.line_overlap") == "proposed"      # comment block above
    assert status_word(YAML, "search.altitude_m") == "given"           # own line wins
    assert status_word(YAML, "delivery.drop_height_m") == "provisional"
    assert status_word(YAML, "reload.battery_swap") == "TO CONFIRM"
    assert status_word(YAML, "search.missing") == ""


def test_param_rows_skip_missing_keys():
    rows = param_rows({"mission": {"search": {"altitude_m": 30}}, "drone": {}},
                      {"mission": YAML, "drone": ""})
    assert rows == [{"label": "Search altitude (m)", "key": "mission.yaml search.altitude_m", "value": 30,
                     "status": "given"}]


def test_search_geometry_matches_mission_yaml_comment():
    w, _, spacing = search_geometry(MISSION, DRONE)
    assert w == pytest.approx(30.8, abs=0.05) and spacing == pytest.approx(24.6, abs=0.05)


def test_lines_planned_from_the_launch_grid_and_agl():
    s = state()
    s.on_state("STABILIZE", False)
    s.on_pose(-28, -28, 0.3)          # standing on the grid: ground = 0.3 - body height 0.3
    assert len(s.lines) == 4           # 100 m wide, 30.8 m swath, 24.6 m spacing
    s.on_home(0.3)
    s.on_pose(-28, -28, 10.3)
    assert s.agl() == pytest.approx(10.3)


def test_agl_falls_back_to_truth_mid_flight():
    s = state()
    s.on_state("GUIDED", True)         # first seen already armed: no ground reference
    s.on_pose(5, 5, 30.0)
    assert s.agl() is None
    s.on_truth(5, 5, 29.9)
    assert s.agl() == 29.9


def test_events_task_mode_arm_kit_judge():
    s = state()
    s.set_time(10)
    s.on_state("GUIDED", False)
    s.on_state("GUIDED", True)
    s.on_status({"task": "search", "detail": "line 1/4"})
    s.on_status({"task": "search", "detail": "line 1/4"})          # no change, no event
    s.on_kit_event({"type": "release", "kit": 0, "t": 11.0})
    s.on_kit_event({"type": "landed", "kit": 0, "xyz": [1.0, 2.0, 0.03], "t": 13.0})
    s.on_judge({"people_served": 1, "people_total": 10, "kits_landed": 1, "kits_wasted": 0, "mission_time_s": None,
                "kits": [{"kit": 0, "xyz": [1.0, 2.0, 0.03], "verdict": "served", "dist_m": 0.4, "nearest": "p0"}]})
    kinds = [e["kind"] for e in s.events]
    assert kinds == ["mode", "armed", "task", "kit", "kit", "judge"]
    assert s.t_first_arm == 10
    snap = s.snapshot()
    assert snap["map"]["kits"] == [{"kit": 0, "x": 1.0, "y": 2.0, "verdict": "served", "dist_m": 0.4, "nearest": "p0"}]


def test_targets_dedupe_like_the_drone():
    s = state()
    s.on_detections(1.0, [(50.0, 50.0)])
    s.on_detections(1.1, [(50.2, 50.1), (80.0, 80.0)])
    snap = s.snapshot()["map"]["targets"]
    assert [(t["frames"], t["confirmed"]) for t in snap] == [(2, True), (1, False)]
    assert s.events[-1]["kind"] == "target"


def test_series_window_and_mission_time():
    s = state(history_s=60)
    s.on_state("GUIDED", False)
    s.on_pose(-28, -28, 0.3)
    s.set_time(100)
    s.on_state("GUIDED", True)
    for t in range(100, 200, 10):
        s.set_time(t)
        s.on_velocity(3.0, 4.0, 0.0)
        s.tick()
    snap = s.snapshot()
    assert snap["series"]["t"][0] >= 190 - 60 and snap["series"]["speed"][-1] == 5.0
    assert snap["mission"]["elapsed_s"] == 90
    s.on_judge({"mission_start_t": 100, "mission_end_t": 150, "mission_time_s": 50})
    assert s.snapshot()["mission"]["elapsed_s"] == 90     # disarmed for a reload: still running
    s.on_status({"task": "done"})
    assert s.snapshot()["mission"]["elapsed_s"] == 50


def test_snapshot_is_json_before_any_data():
    s = DashboardState("drone1", MISSION, DRONE)
    text = json.dumps(s.snapshot())
    assert '"polygon": null' in text


def test_path_is_thinned():
    s = state()
    for i in range(20):
        s.on_pose(i * 0.1, 0, 30)       # 2 m in 0.1 m steps -> a point per metre
    assert len(s.path) == 2
