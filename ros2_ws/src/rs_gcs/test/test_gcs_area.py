"""Reading and checking the search area the operator uploads."""
import pytest

from rs_gcs.kml import check_area, parse_kml

LIMITS = [0.5, 100]
KML = """<?xml version="1.0"?><kml xmlns="http://www.opengis.net/kml/2.2"><Document><Placemark><Polygon>
<outerBoundaryIs><LinearRing><coordinates>{c}</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark></Document></kml>"""


def test_ring_is_read_and_closing_point_dropped():
    pts = parse_kml(KML.format(c="8.0,47.0,0 8.001,47.0,0 8.001,47.001,0 8.0,47.0,0"))
    assert pts == [(47.0, 8.0), (47.0, 8.001), (47.001, 8.001)]


@pytest.mark.parametrize("text,msg", [
    ("not xml", "not a valid"),
    ("<kml><Document/></kml>", "no <coordinates>"),
    (KML.format(c="8.0,47.0 8.1,47.0"), "fewer than 3"),
    (KML.format(c="8.0,47.0 abc,47.0 8.1,47.1"), "bad coordinate"),
    (KML.format(c="47.0,8.0 47.0,8.1 47.1,8.1"), "outside the world"),      # lat,lon swapped (lat 8.0 ok, lon 47 ok?)
])
def test_bad_files_give_a_sentence(text, msg):
    if "outside" in msg:   # 47.0,8.0 read as lon,lat is still on Earth; use a value that is not
        text = KML.format(c="8.0,147.0 8.1,147.0 8.1,147.1")
    with pytest.raises(ValueError, match=msg):
        parse_kml(text)


def test_a_normal_area_passes_and_reports_hectares():
    assert check_area([[0, 0], [316, 0], [316, 316], [0, 316]], LIMITS) == pytest.approx(9.9856, rel=1e-3)


def test_a_self_crossing_outline_is_refused():
    with pytest.raises(ValueError, match="crosses itself"):
        check_area([[0, 0], [100, 100], [100, 0], [0, 100]], LIMITS)


def test_concave_outline_is_fine():
    check_area([[0, 0], [300, 0], [300, 120], [120, 120], [120, 300], [0, 300]], LIMITS)


@pytest.mark.parametrize("side", [10, 5000])
def test_areas_outside_the_limits_are_refused(side):
    with pytest.raises(ValueError, match="accepts"):
        check_area([[0, 0], [side, 0], [side, side], [0, side]], LIMITS)
