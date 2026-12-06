"""Judge scoring: served / extra / wasted, first kit per person counts."""
from rs_sim_tools.judge import score

PEOPLE = [{"id": "a", "x": 0.0, "y": 0.0}, {"id": "b", "x": 10.0, "y": 0.0}]


def kit(k, x, y):
    return {"drone": "drone1", "kit": k, "xyz": [x, y, 0.03], "t": float(k)}


def test_served_extra_wasted():
    per_person, rows = score(PEOPLE, [kit(0, 0.4, 0.3), kit(1, 0.1, 0.0), kit(2, 5.0, 0.0)], 1.0)
    assert [r["verdict"] for r in rows] == ["served", "extra", "wasted"]
    assert per_person[0]["error_m"] == 0.5          # first kit counts, not the closer second one
    assert per_person[1]["error_m"] is None


def test_exactly_at_the_limit_counts():
    per_person, rows = score(PEOPLE, [kit(0, 10.0, 1.0)], 1.0)
    assert rows[0]["verdict"] == "served" and per_person[1]["error_m"] == 1.0
