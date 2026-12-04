#!/usr/bin/env python3
"""Phase 3 acceptance test (SIM_SPEC Section 5, Phase 3 "Done when").

For the base scenarios in config/scenarios/ plus extra seeds of every shape
(config/tests/phase3.yaml), generate each world twice and check:
  * same seed -> identical world.sdf, area.kml, truth.json (sha256)
  * area = 10 ha +- 1 %
  * all 10 people inside the polygon, whole footprint inside
  * launch grid outside the polygon, gap within [min, max]
  * area.kml read back gives the same polygon (< 1 cm)
  * top-down image saved
and that each base world loads in Gazebo (headless) without errors.

    source env.sh && python tools/phase3_acceptance.py
Output: results/phase3/acceptance_<time>/ (summary.json, report.txt, maps/)
"""
import copy
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gen_world  # noqa: E402
import geo  # noqa: E402
from drone_model import ROOT  # noqa: E402


def read_kml(path, origin):
    txt = Path(path).read_text()
    coords = re.search(r"<coordinates>(.*?)</coordinates>", txt, re.S).group(1).split()
    pts = [tuple(map(float, c.split(",")))[:2] for c in coords]  # lon, lat
    ring = [geo.geo_to_enu(lat, lon, origin) for lon, lat in pts]
    return np.array(ring[:-1])  # drop the closing point


def check_world(sc, tmp, mission, sim):
    out1, truth, h1 = gen_world.generate_from(sc, tmp / "a")
    _, _, h2 = gen_world.generate_from(sc, tmp / "b")
    poly = np.array(truth["area"]["polygon"])
    ms, ml = mission["search_area"], mission["launch"]
    la = sc.get("launch", {})
    dmin, dmax = la.get("min_dist_m", ml["min_dist_m"]), la.get("max_dist_m", ml["max_dist_m"])
    area_ha = geo.area(poly) / 10000
    target = sc["area"].get("area_ha", ms["area_ha"])
    people = truth["people"]
    inside = [geo.contains(poly, (p["x"], p["y"])) and
              geo.boundary_dist(poly, (p["x"], p["y"])) >= truth["footprint_radius_m"][p["pose"]] for p in people]
    corners = np.array(truth["launch"]["corners"])
    gap = geo.polygon_dist(corners, poly)
    kml_poly = read_kml(out1 / "area.kml", mission["origin"])
    kml_err = float(np.max(np.linalg.norm(kml_poly - poly, axis=1)))
    r = {
        "id": sc["id"], "shape": sc["area"]["shape"], "seed": sc["seed"],
        "area_ha": round(area_ha, 5), "people": len(people), "people_inside": int(sum(inside)),
        "poses": {k: sum(p["pose"] == k for p in people) for k in ("standing", "sitting", "lying")},
        "launch_gap_m": round(gap, 2), "kml_max_error_m": round(kml_err, 4), "sha256": h1[:16],
        "checks": {
            "same seed gives identical world": h1 == h2,
            f"area {target} ha +- {ms['area_tolerance_pct']} %": abs(area_ha - target) <= target * ms["area_tolerance_pct"] / 100,
            f"{mission['survivors']['count']} people, all inside": len(people) == mission["survivors"]["count"] and all(inside),
            "launch grid outside, gap in range": not any(geo.contains(poly, c) for c in corners) and dmin - 0.01 <= gap <= dmax + 0.01,
            "KML matches polygon (< 1 cm)": kml_err < 0.01,
            "top-down image saved": (out1 / "topdown.png").stat().st_size > 0,
        }}
    r["checks"] = {k: bool(v) for k, v in r["checks"].items()}  # numpy bools are not JSON
    return r, out1


def gazebo_loads(world, seconds, log_path):
    """Run gz sim headless for a few seconds; any 'Error'/'Unable to find' line fails."""
    env = dict(os.environ, GZ_SIM_RESOURCE_PATH=str(ROOT / "generated" / "models"), RS_PROJECT_ROOT=str(ROOT))
    with open(log_path, "w") as fh:
        p = subprocess.Popen(["gz", "sim", "-s", "-r", "-v", "3", str(world)], stdout=fh, stderr=subprocess.STDOUT,
                             env=env, start_new_session=True)
        time.sleep(seconds)
        os.killpg(p.pid, 15)
        p.wait(15)
    errors = [l.strip() for l in open(log_path, errors="replace") if re.search(r"Error|Unable to find|Failed", l)]
    return not errors, errors[:5]


def main():
    if "RS_PROJECT_ROOT" not in os.environ:
        sys.exit("Run `source env.sh` first.")
    cfg = yaml.safe_load(open(ROOT / "config/tests/phase3.yaml"))
    mission = yaml.safe_load(open(ROOT / "config/mission.yaml"))
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    out = ROOT / "results" / "phase3" / time.strftime("acceptance_%Y%m%d_%H%M%S")
    (out / "maps").mkdir(parents=True)
    tmp = out / "tmp"
    rep = open(out / "report.txt", "w")

    def log(m):
        print(m, flush=True)
        rep.write(m + "\n")

    base = [yaml.safe_load(open(f)) for f in sorted((ROOT / "config/scenarios").glob(cfg["base_glob"]))]
    extra = []
    for b in base:  # extra seeds of every base shape
        for s in range(cfg["extra_seeds_per_shape"]):
            e = copy.deepcopy(b)
            e["seed"] = cfg["extra_seed_start"] + s
            e["id"] = f"{b['id']}_seed{e['seed']}"
            extra.append(e)
    results = []
    for sc in base + extra:
        r, wdir = check_world(sc, tmp, mission, sim)
        results.append(r)
        shutil.copy(wdir / "topdown.png", out / "maps" / f"{sc['id']}.png")
        bad = [k for k, v in r["checks"].items() if not v]
        log(f"{r['id']:28s} {r['shape']:9s} seed {r['seed']:4d}: {r['area_ha']:.4f} ha, "
            f"{r['people_inside']}/{r['people']} inside {r['poses']}, launch gap {r['launch_gap_m']:6.1f} m, "
            f"KML err {r['kml_max_error_m'] * 1000:.1f} mm  {'OK' if not bad else 'FAIL: ' + ', '.join(bad)}")

    # Gazebo load test on the base worlds (generated into generated/worlds/)
    gz_ok = {}
    for sc in base:
        wdir, _, _ = gen_world.generate_from(sc)
        ok, errs = gazebo_loads(wdir / "world.sdf", cfg["gazebo_load_s"], out / f"gz_{sc['id']}.log")
        gz_ok[sc["id"]] = ok
        log(f"gazebo loads {sc['id']}: {'OK' if ok else 'FAIL ' + str(errs)}")

    shutil.rmtree(tmp)
    names = list(results[0]["checks"])
    checks = {f"{n} ({len(results)} worlds)": bool(all(r["checks"][n] for r in results)) for n in names}
    checks[f"base worlds load in Gazebo headless ({len(gz_ok)})"] = all(gz_ok.values())
    summary = {"passed": all(checks.values()), "checks": checks, "worlds": results, "gazebo": gz_ok}
    json.dump(summary, open(out / "summary.json", "w"), indent=2)
    log(f"\n{'criterion':60} result")
    for k, v in checks.items():
        log(f"{k:60} {'PASS' if v else 'FAIL'}")
    log(f"RESULT: {'PASS' if summary['passed'] else 'FAIL'}  ({out})")
    rep.close()
    sys.exit(0 if summary["passed"] else 1)


if __name__ == "__main__":
    main()
