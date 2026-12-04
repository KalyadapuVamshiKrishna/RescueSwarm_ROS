#!/usr/bin/env python3
"""Render the person models (standing, sitting, lying) to check they load with
meshes and textures, and to check footprint_radius_m in config/sim.yaml.

Builds a small world: the three models 4 m apart on a 1 m grid, each with
its footprint circle drawn on the ground, a camera straight down and one
from the side. Gazebo (headless rendering) saves frames from both cameras.

    source env.sh && python tools/render_people.py
Output: results/phase3/people_render_<time>/{top.png,side.png,world.sdf,gz.log}
"""
import math
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gen_world  # noqa: E402
from drone_model import ROOT  # noqa: E402

POSES = ["standing", "sitting", "lying"]
SPACING_M = 4.0      # between models (picture layout only)
TOP_CAM_ALT_M = 12.0
SIDE_CAM_DIST_M = 12.0
HFOV_RAD = 1.2


def camera(name, pose, path):
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        <sensor name="cam" type="camera">
          <update_rate>2</update_rate>
          <camera>
            <horizontal_fov>{HFOV_RAD}</horizontal_fov>
            <image><width>1600</width><height>900</height></image>
            <clip><near>0.1</near><far>100</far></clip>
            <save enabled="true"><path>{path}</path></save>
          </camera>
          <always_on>1</always_on>
        </sensor>
      </link>
    </model>"""


def main():
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    pm = sim["people_models"]
    out = ROOT / "results" / "phase3" / time.strftime("people_render_%Y%m%d_%H%M%S")
    out.mkdir(parents=True)
    models = {p: gen_world.person_model(p, pm[p], ROOT / pm["fuel_cache"]) for p in POSES}
    xs = {p: (i - 1) * SPACING_M for i, p in enumerate(POSES)}
    marks = []
    for k in range(-8, 9):  # 1 m grid
        marks.append(gen_world.flat_strip(f"gx{k}", (k, -5), (k, 5), 0.02, 0.002, "1 1 1 1"))
        if -5 <= k <= 5:
            marks.append(gen_world.flat_strip(f"gy{k}", (-8, k), (8, k), 0.02, 0.002, "1 1 1 1"))
    for p in POSES:  # footprint circle, 36 segments
        r, n = float(pm[p]["footprint_radius_m"]), 36
        pts = [(xs[p] + r * math.cos(2 * math.pi * i / n), r * math.sin(2 * math.pi * i / n)) for i in range(n + 1)]
        marks += [gen_world.flat_strip(f"fp_{p}_{i}", pts[i], pts[i + 1], 0.04, 0.004, "1 0.8 0 1") for i in range(n)]
    people = "\n".join(f"""    <include><uri>model://{models[p]}</uri><name>{p}</name>
      <pose>{xs[p]} 0 0 0 0 0</pose></include>""" for p in POSES)
    world = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="people_render">
    <physics name="1ms" type="ignore"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>0.8 0.8 0.8</ambient><background>0.7 0.8 0.9</background></scene>
    <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 50 0 0 0</pose>
      <diffuse>1 1 1 1</diffuse><direction>-0.3 0.2 -0.9</direction></light>
    <model name="ground"><static>true</static><link name="link">
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        <material><ambient>0.45 0.55 0.4 1</ambient><diffuse>0.45 0.55 0.4 1</diffuse></material></visual>
    </link></model>
    <model name="marks"><static>true</static><link name="link">
{chr(10).join(marks)}
    </link></model>
{people}
{camera("top_cam", f"0 0 {TOP_CAM_ALT_M} 0 {math.pi / 2} 0", out / "top")}
{camera("side_cam", f"0 {-SIDE_CAM_DIST_M} 1.0 0 0 {math.pi / 2}", out / "side")}
  </world>
</sdf>
"""
    (out / "world.sdf").write_text(world)
    env = dict(os.environ, GZ_SIM_RESOURCE_PATH=str(ROOT / "generated" / "models"), RS_PROJECT_ROOT=str(ROOT))
    with open(out / "gz.log", "w") as fh:
        p = subprocess.Popen(["gz", "sim", "-s", "-r", "-v", "3", "--headless-rendering", str(out / "world.sdf")],
                             stdout=fh, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        # Gazebo only renders a camera while something subscribes to its image
        # topic, so ask each camera for one frame (that also triggers the save).
        for cam in ("top_cam", "side_cam"):
            topic = f"/world/people_render/model/{cam}/link/link/sensor/cam/image"
            subprocess.run(["timeout", "60", "gz", "topic", "-e", "-n", "1", "-t", topic],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env)
        end = time.time() + 30
        while time.time() < end and not (any((out / "top").glob("*.png")) and any((out / "side").glob("*.png"))):
            time.sleep(1)
        os.killpg(p.pid, 15)
        p.wait(15)
    for cam in ("top", "side"):
        frames = sorted((out / cam).glob("*.png"))
        if not frames:
            sys.exit(f"no {cam} frame rendered; see {out / 'gz.log'}")
        shutil.copy(frames[-1], out / f"{cam}.png")
        shutil.rmtree(out / cam)
    print(f"rendered {out / 'top.png'} and {out / 'side.png'}")


if __name__ == "__main__":
    main()
