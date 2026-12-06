"""The mission reads the area from the same KML the world generator writes."""
import json
import os
from pathlib import Path

import pytest

from rs_detector.geotag import geo_to_enu
from rs_drone.mission import read_kml_polygon

ROOT = Path(os.environ.get("RS_PROJECT_ROOT", Path(__file__).resolve().parents[4]))
WORLD = ROOT / "generated/worlds/base_rect"


@pytest.mark.skipif(not (WORLD / "area.kml").exists(), reason="run tools/gen_world.py first")
def test_kml_polygon_matches_truth_within_a_millimetre():
    truth = json.load(open(WORLD / "truth.json"))
    o = truth["origin"]
    pts = [geo_to_enu(lat, lon, o["lat_deg"], o["lon_deg"]) for lat, lon in read_kml_polygon(WORLD / "area.kml")]
    assert len(pts) == len(truth["area"]["polygon"])
    for (x, y), (tx, ty) in zip(pts, truth["area"]["polygon"]):
        assert abs(x - tx) < 1e-3 and abs(y - ty) < 1e-3
