#!/usr/bin/env python3
"""Scenario YAML -> Gazebo world + area KML + ground truth (SIM_SPEC Phase 3).

    python tools/gen_world.py config/scenarios/base_lshape.yaml

Writes generated/worlds/<id>/:
  world.sdf    flat ground, area outline, launch grid, 10 people (Gazebo)
  area.kml     the search polygon in the competition's input format (KML)
  truth.json   polygon, launch grid, people: ground truth for the judge and
               sim tools only (drone code must never read it)
  topdown.png  map of the generated world

Every random choice comes from numpy's PCG64 generator seeded with the
scenario seed, drawn in a fixed order, so the same seed gives the same world.
Defaults come from config/mission.yaml; the scenario may override them.
"""
import argparse
import hashlib
import json
import math
import os
import shutil
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import geo  # noqa: E402
from drone_model import ROOT  # noqa: E402

OUT = ROOT / "generated" / "worlds"
MODELS = ROOT / "generated" / "models"


# --- search-area shapes (local metres, then scaled to the exact area) -------
def shape_polygon(shape, rng, ms):
    if shape in ("rectangle", "strip"):
        aspect = rng.uniform(*ms["rectangle_aspect" if shape == "rectangle" else "strip_aspect"])
        w, h = math.sqrt(aspect), 1 / math.sqrt(aspect)           # area 1, long side along x
        poly = [(-w / 2, -h / 2), (w / 2, -h / 2), (w / 2, h / 2), (-w / 2, h / 2)]
    elif shape == "l_shape":
        f = rng.uniform(*ms["l_shape_arm_fraction"])               # arm width / box side (box side 1)
        poly = [(0, 0), (1, 0), (1, f), (f, f), (f, 1), (0, 1)]
    elif shape == "irregular":
        n = int(rng.integers(ms["irregular_vertices"][0], ms["irregular_vertices"][1] + 1))
        # star-shaped: one vertex per equal angular sector, jittered angle and radius
        base = np.arange(n) * 2 * math.pi / n
        ang = base + rng.uniform(0.15, 0.85, n) * 2 * math.pi / n
        rad = 1 + rng.uniform(-1, 1, n) * ms["irregular_radius_jitter"]
        poly = list(zip(rad * np.cos(ang), rad * np.sin(ang)))
    else:
        raise ValueError(f"unknown shape {shape!r} (mission.yaml search_area.shapes)")
    return np.asarray(poly, float)


def make_area(shape, area_m2, rng, ms):
    poly = shape_polygon(shape, rng, ms)
    poly = poly - geo.centroid(poly)                               # centre on the origin
    poly = geo.rotate(poly, rng.uniform(0, 2 * math.pi))          # random heading
    return poly * math.sqrt(area_m2 / geo.area(poly))              # area scales with length^2


# --- launch grid -------------------------------------------------------------
def place_launch(poly, side, dmin, dmax, rng):
    """Random bearing and random gap d in [dmin, dmax] between grid and area edge.
    Walk out along the bearing from the area centre until the gap equals d
    (bisection: the gap grows as the grid moves out past the area)."""
    bearing = rng.uniform(0, 2 * math.pi)
    d = rng.uniform(dmin, dmax)
    yaw = rng.uniform(0, math.pi / 2)
    u = np.array([math.cos(bearing), math.sin(bearing)])
    far = max(np.linalg.norm(poly, axis=1)) + dmax + side * 2     # surely outside and farther than needed
    lo, hi = 0.0, far
    gap = lambda t: geo.polygon_dist(geo.square(t * u, side, yaw), poly)  # noqa: E731
    for _ in range(60):
        mid = (lo + hi) / 2
        if gap(mid) < d:
            lo = mid
        else:
            hi = mid
    centre = hi * u
    return {"centre": centre, "yaw": yaw, "corners": geo.square(centre, side, yaw),
            "gap_m": gap(hi), "target_gap_m": d, "bearing_deg": math.degrees(bearing)}


# --- people ------------------------------------------------------------------
def place_people(poly, count, poses, radii, margin, rng, max_tries=100000):
    lo, hi = poly.min(axis=0), poly.max(axis=0)
    people = []
    for i in range(count):
        pose = poses[i % len(poses)] if i < len(poses) else str(rng.choice(poses))
        for _ in range(max_tries):
            p = rng.uniform(lo, hi)
            if geo.contains(poly, p) and geo.boundary_dist(poly, p) >= radii[pose] + margin:
                break
        else:
            raise RuntimeError("could not place a person inside the area")
        people.append({"id": f"person_{i:02d}", "pose": pose, "x": float(p[0]), "y": float(p[1]),
                       "yaw": float(rng.uniform(0, 2 * math.pi))})
    return people


# --- person models: Fuel copy without plugins / nested includes -------------
def person_model(pose, spec, fuel_cache):
    """Copy the Fuel model into generated/models/rs_person_<pose>/, drop its
    plugins and <include>s (SubT extras), make every URI relative."""
    import re
    src = fuel_cache / "fuel.gazebosim.org" / spec["owner"].lower() / "models" / spec["name"].lower() / str(spec["version"])
    if not (src / "model.sdf").exists():
        sys.exit(f"missing {src}: run `bash tools/fetch_assets.sh`")
    dst = MODELS / f"rs_person_{pose}"
    # Built in a temporary folder, then swapped in only if it differs from what is there:
    # another run's Gazebo may be reading these files right now (runner/batch.py).
    tmp = MODELS / f".rs_person_{pose}.tmp{os.getpid()}"
    if tmp.exists():
        shutil.rmtree(tmp)
    shutil.copytree(src, tmp, ignore=shutil.ignore_patterns("thumbnails"))
    sdf = (src / "model.sdf").read_text()
    sdf = re.sub(r"<plugin.*?</plugin>", "", sdf, flags=re.S)
    sdf = re.sub(r"<include>.*?</include>", "", sdf, flags=re.S)
    prefix = f"https://fuel.gazebosim.org/1.0/{spec['owner'].lower()}/models/{spec['name'].lower()}/{spec['version']}/files/"
    sdf = sdf.replace(prefix, "")
    sdf = re.sub(r'<model name="[^"]*">', f'<model name="rs_person_{pose}">', sdf, count=1)
    sdf = re.sub(r"<static>\s*false\s*</static>", "<static>true</static>", sdf)
    if "<static>" not in sdf:
        sdf = sdf.replace(f'<model name="rs_person_{pose}">', f'<model name="rs_person_{pose}">\n    <static>true</static>', 1)
    if "link_pose" in spec:  # e.g. lay a standing mesh down (config/sim.yaml people_models)
        if re.search(r"<link[^>]*>\s*<pose>", sdf):
            raise ValueError(f"{spec['name']}: link already has a pose; combine by hand")
        sdf = re.sub(r"(<link[^>]*>)", r"\1\n            <pose>" + " ".join(str(v) for v in spec["link_pose"]) + "</pose>",
                     sdf, count=1)
    (tmp / "model.sdf").write_text(sdf)
    (tmp / "model.config").write_text(f"""<?xml version="1.0"?>
<model><name>rs_person_{pose}</name><version>1.0</version><sdf version="1.6">model.sdf</sdf>
<description>{spec['owner']}/{spec['name']} v{spec['version']} ({spec['licence']}), copied by gen_world.py</description></model>
""")
    if dst.exists() and _same_tree(tmp, dst):
        shutil.rmtree(tmp)                     # unchanged: leave the files a Gazebo may be reading
    else:
        old = MODELS / f".rs_person_{pose}.old{os.getpid()}"
        if dst.exists():
            os.replace(dst, old)
        os.replace(tmp, dst)
        if old.exists():
            shutil.rmtree(old)
    return f"rs_person_{pose}"


def _same_tree(a, b):
    """True if folders a and b hold the same files with the same bytes."""
    fa = sorted(p.relative_to(a) for p in Path(a).rglob("*") if p.is_file())
    fb = sorted(p.relative_to(b) for p in Path(b).rglob("*") if p.is_file())
    return fa == fb and all((Path(a) / f).read_bytes() == (Path(b) / f).read_bytes() for f in fa)


# --- outputs -----------------------------------------------------------------
def flat_strip(name, a, b, width, z, rgba):
    a, b = np.asarray(a), np.asarray(b)
    mid, d = (a + b) / 2, b - a
    return f"""      <visual name="{name}">
        <pose>{mid[0]:.4f} {mid[1]:.4f} {z} 0 0 {math.atan2(d[1], d[0]):.6f}</pose>
        <geometry><box><size>{np.linalg.norm(d):.4f} {width} 0.002</size></box></geometry>
        <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
      </visual>"""


def world_sdf(sc_id, origin, poly, launch, people, models, ground_half, show_outline):
    marks = []
    if show_outline:
        n = len(poly)
        marks += [flat_strip(f"area_edge_{i}", poly[i], poly[(i + 1) % n], 0.3, 0.003, "1 1 0 1") for i in range(n)]
    c = launch["corners"]
    marks += [flat_strip(f"grid_edge_{i}", c[i], c[(i + 1) % 4], 0.1, 0.003, "1 1 1 1") for i in range(4)]
    persons = "\n".join(f"""    <include>
      <uri>model://{models[p['pose']]}</uri>
      <name>{p['id']}</name>
      <pose>{p['x']:.4f} {p['y']:.4f} 0 0 0 {p['yaw']:.6f}</pose>
    </include>""" for p in people)
    return f"""<?xml version="1.0"?>
<!-- GENERATED by tools/gen_world.py from config/scenarios/{sc_id}.yaml. Do not edit. -->
<sdf version="1.9">
  <world name="{sc_id}">
    <physics name="1ms" type="ignore">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <spherical_coordinates>
      <!-- Used only by Gazebo's own NavSat sensors (none); ArduPilot makes the GPS from
           --home + metres with its spherical formula (tools/geo.py). -->
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{origin['lat_deg']}</latitude_deg>
      <longitude_deg>{origin['lon_deg']}</longitude_deg>
      <elevation>{origin['alt_m']}</elevation>
      <heading_deg>0</heading_deg>
    </spherical_coordinates>
    <scene><ambient>1 1 1</ambient><background>0.8 0.8 0.8</background><sky/></scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 100 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>{2 * ground_half:.0f} {2 * ground_half:.0f}</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>{2 * ground_half:.0f} {2 * ground_half:.0f}</size></plane></geometry>
          <material><ambient>0.45 0.55 0.4 1</ambient><diffuse>0.45 0.55 0.4 1</diffuse></material></visual>
      </link>
    </model>
    <model name="markings">
      <static>true</static>
      <link name="link">
{chr(10).join(marks)}
      </link>
    </model>
{persons}
  </world>
</sdf>
"""


def drone_spawns(truth, names, footprint_radius_m, inset_m):
    """Where each drone stands on the launch grid (local ENU metres).
    One drone stands in the middle. Two stand at opposite corners of the grid
    (names[0] at the grid's -u,-v corner, names[1] at +u,+v; u, v = the grid's own
    axes), pulled in so the drone's footprint circle (footprint_radius_m, any yaw)
    stays inset_m inside the edges (mission.yaml launch.corner_inset_m)."""
    la = truth["launch"]
    side, yaw = la["side_m"], la["yaw_rad"]
    c = np.asarray(la["centre"])
    n = len(names)
    if n == 1:
        return {names[0]: c.tolist()}
    if n != 2:
        raise ValueError("launch layout is defined for 1 or 2 drones")
    off = side / 2 - inset_m - footprint_radius_m
    if off <= 0:
        raise ValueError("drone footprint does not fit inside the launch grid")
    u = np.array([math.cos(yaw), math.sin(yaw)])
    v = np.array([-math.sin(yaw), math.cos(yaw)])
    return {names[0]: (c - off * u - off * v).tolist(), names[1]: (c + off * u + off * v).tolist()}


def add_drones(world_sdf_text, placements):
    """Insert <include>s for generated drone models before </world>.
    placements: [(model_name, x, y, z, yaw_rad)]."""
    inc = "\n".join(f"""    <include>
      <uri>model://{m}</uri>
      <name>{m}</name>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.6f}</pose>
    </include>""" for m, x, y, z, yaw in placements)
    if world_sdf_text.count("</world>") != 1:
        raise ValueError("expected one </world> in the world file")
    return world_sdf_text.replace("  </world>", inc + "\n  </world>")


def kml(sc_id, poly, origin):
    pts = [geo.enu_to_geo(x, y, origin) for x, y in poly] + [geo.enu_to_geo(*poly[0], origin)]  # closed ring
    coords = " ".join(f"{lon:.8f},{lat:.8f},0" for lat, lon in pts)
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2">
  <Document>
    <name>{sc_id}</name>
    <Placemark>
      <name>search_area</name>
      <Polygon><outerBoundaryIs><LinearRing><coordinates>{coords}</coordinates></LinearRing></outerBoundaryIs></Polygon>
    </Placemark>
  </Document>
</kml>
"""


def topdown(path, sc_id, poly, launch, people, radii, area_ha):
    fig, ax = plt.subplots(figsize=(7, 7.6))
    ring = np.vstack([poly, poly[:1]])
    ax.fill(ring[:, 0], ring[:, 1], color="#cfe3c4", zorder=1)
    ax.plot(ring[:, 0], ring[:, 1], color="#4a7a3a", lw=1.5, label=f"search area {area_ha:.3f} ha", zorder=2)
    g = np.vstack([launch["corners"], launch["corners"][:1]])
    ax.fill(g[:, 0], g[:, 1], color="#333333", zorder=3)
    ax.annotate(f"launch grid\n{launch['gap_m']:.0f} m from area", launch["centre"], xytext=(8, 8),
                textcoords="offset points", fontsize=9)
    marker = {"standing": "^", "sitting": "s", "lying": "o"}
    for pose in marker:
        pts = [(p["x"], p["y"]) for p in people if p["pose"] == pose]
        if pts:
            ax.scatter(*zip(*pts), marker=marker[pose], s=40, color="#c0392b", zorder=4, label=f"{pose} ({len(pts)})")
    ax.set(aspect="equal", xlabel="east (m)", ylabel="north (m)", title=f"{sc_id}: top-down")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=4, frameon=False, fontsize=9)
    ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def generate(scenario_path, out_root=OUT):
    return generate_from(yaml.safe_load(open(scenario_path)), out_root)


def generate_from(sc, out_root=OUT):
    """Build one world from a scenario dict. Returns (folder, truth, sha256 of the outputs)."""
    mission = yaml.safe_load(open(ROOT / "config/mission.yaml"))
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    ms, ml, mv = mission["search_area"], mission["launch"], mission["survivors"]
    pm = sim["people_models"]
    rng = np.random.Generator(np.random.PCG64(int(sc["seed"])))

    area_ha = float(sc.get("area", {}).get("area_ha", ms["area_ha"]))
    shape = sc["area"]["shape"]
    poly = make_area(shape, area_ha * 10000, rng, ms)
    la = sc.get("launch", {})
    if la.get("placement", "random_outside") != "random_outside":
        raise ValueError("only launch.placement: random_outside is implemented")
    launch = place_launch(poly, ml["grid_side_m"], la.get("min_dist_m", ml["min_dist_m"]),
                          la.get("max_dist_m", ml["max_dist_m"]), rng)
    sv = sc.get("survivors", {})
    poses = sv.get("poses", mv["poses"])
    radii = {p: float(pm[p]["footprint_radius_m"]) for p in poses}
    people = place_people(poly, int(sv.get("count", mv["count"])), poses, radii, mv["edge_margin_m"], rng)
    origin = mission["origin"]

    out = out_root / sc["id"]
    out.mkdir(parents=True, exist_ok=True)
    models = {p: person_model(p, pm[p], ROOT / pm["fuel_cache"]) for p in poses}
    ground_half = float(np.abs(np.vstack([poly, launch["corners"]])).max()) + 100
    (out / "world.sdf").write_text(world_sdf(sc["id"], origin, poly, launch, people, models, ground_half,
                                             sc.get("visual", {}).get("area_outline", True)))
    (out / "area.kml").write_text(kml(sc["id"], poly, origin))
    for p in people:
        p["lat"], p["lon"] = geo.enu_to_geo(p["x"], p["y"], origin)
    truth = {"scenario": sc["id"], "seed": sc["seed"], "origin": origin, "frame": "ENU metres from origin",
             "area": {"shape": shape, "polygon": poly.round(4).tolist(), "area_m2": round(geo.area(poly), 3)},
             "launch": {"centre": launch["centre"].round(4).tolist(), "yaw_rad": round(launch["yaw"], 6),
                        "corners": launch["corners"].round(4).tolist(), "gap_m": round(launch["gap_m"], 3),
                        "bearing_deg": round(launch["bearing_deg"], 3), "side_m": ml["grid_side_m"]},
             "people": [{k: (round(v, 8) if isinstance(v, float) else v) for k, v in p.items()} for p in people],
             "footprint_radius_m": radii}
    (out / "truth.json").write_text(json.dumps(truth, indent=1))
    topdown(out / "topdown.png", sc["id"], poly, launch, people, radii, geo.area(poly) / 10000)
    digest = hashlib.sha256(b"".join((out / f).read_bytes() for f in ("world.sdf", "area.kml", "truth.json"))).hexdigest()
    return out, truth, digest


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", nargs="+", help="config/scenarios/<id>.yaml")
    args = ap.parse_args()
    for s in args.scenario:
        out, truth, digest = generate(Path(s))
        print(f"{truth['scenario']}: {truth['area']['shape']}, {truth['area']['area_m2'] / 10000:.4f} ha, "
              f"launch {truth['launch']['gap_m']:.1f} m out, {len(truth['people'])} people -> "
              f"{out.relative_to(ROOT)} (sha256 {digest[:12]})")


if __name__ == "__main__":
    main()
