# Phase 5: One drone, full mission

Status: **closed 2026-12-17** (with two items deferred: geofence, and the 10 m drop untested).
Search, kits, judge, mission node, reload and the live dashboard work. Final full mission:
**10/10 people served within 1 m**, 0 kits wasted, reload without input; see "Final acceptance run".

## What we built

| File | What it does |
|---|---|
| `config/mission.yaml` → `search`, `delivery`, `kit`, `reload`, `geofence` | Phase 5 mission numbers |
| `config/drone.yaml` → `payload` | Where the kit pod sits; which servo opens which kit |
| `ros2_ws/src/rs_drone/rs_drone/coverage.py` | Lawnmower search lines over any polygon |
| `ros2_ws/src/rs_drone/rs_drone/targets.py` | Many detections → one target per person |
| `ros2_ws/src/rs_drone/rs_drone/mission.py` | The mission node: search, deliver, reload, land |
| `ros2_ws/src/rs_interfaces/msg/DroneStatus.msg` | `/drone1/status`: task, kits left, lines, targets |
| `tools/gen_model.py` | Kit model + 6 detachable joints under the drone |
| `ros2_ws/src/rs_sim_tools/` | Sim only: `kit_manager` (latch + reload stand-in), `judge` |
| `tools/phase5_acceptance.py` | Runs the whole mission and checks it against truth |

    source env.sh
    cd ros2_ws && colcon build --symlink-install && cd ..
    python tools/phase5_acceptance.py --search-only      # search part, ~12 min
    python tools/phase5_acceptance.py                    # full mission (needs drop height + reload time)

## Decisions (Vamshi, 2026-12-06)
- **Search altitude 30 m** (the rules' minimum, inside the detector's 15-40 m training range).
- **Kit delivery: drop from a low hover**, latch opens, kit free-falls. Drop height: not known yet.
- **Kit mass 200 g** (6 per drone = 1.2 kg).
- **Flying outside the search polygon is allowed**, inside a geofence of any shape. Margin: not known yet.
- Reload time, landing gear: not known yet.

## New concepts, in plain words

### Lawnmower search ("boustrophedon")
The drone flies parallel lines over the area, like mowing a lawn, turning at the
ends. Two numbers decide everything:
- **How wide a strip the camera sees**, minus the edge margin where the detector
  ignores half-visible people: `(1920 − 2 × 20 px) / 1832.4 px × 30 m = 30.8 m`.
- **Overlap between strips**: 20 % (proposed), so lines are `30.8 × 0.8 = 24.6 m` apart.
  Overlap covers wind drift and the drone not being exactly on the line.

**Which way should the lines run?** Fewest lines = fewest turns. The planner
measures the area's width in every direction that matters (one per edge of its
outline) and stacks the lines across the narrowest one, so each line runs along the area's length.

**The nose must point along the line.** The camera image is 1920 wide and 1080
tall, and its wide side is across the drone. Flying sideways would shrink the strip
from 30.8 m to 17 m and leave gaps. The drone keeps one heading for the whole search
and flies every second line backwards, so it never has to turn round 180°.

Checked on 104 generated areas (4 shapes × 26 seeds): **100 % covered**, 4-16 lines,
3.9-6.4 km of flying per search. At 10 m/s that's 7-11 minutes for one drone,
longer than the 5-minute team target. That's why Phase 6 splits the area between two drones.

### Dedupe: one person, one target
A person stays in view for about 1.8 s per pass (17 m of image at 10 m/s): ~50
frames, so ~50 geotags a few cm apart, and again from the next line. Rule
(`targets.py`): a detection within 2.5 m (proposed) of a known target joins it,
otherwise it starts a new one. The target's position is the mean of all its detections.
A target needs 5 frames (proposed) before a kit is spent on it.

Limitation: two people closer than 2.5 m become one target. Must-test case M5
(people < 3 m apart) is there to catch this.

### Kits in Gazebo: detachable joints
Each kit is its own Gazebo model, held under the drone by a **detachable joint**
(a fixed joint that a message can break, and another message can re-make). The 6 kits'
1.2 kg is part of the 8.8 kg AUW, taken out of the "rest of aircraft" box. So dropping
kits really makes the drone lighter.

How a kit is released, as on the real drone:
1. `rs_drone` sends `MAV_CMD_DO_SET_SERVO` (servo 9 + kit number, 1900 µs) through MAVROS.
2. The autopilot moves that servo output. On the real drone it opens a latch.
3. In the sim, `kit_manager` sees the output change on `/drone1/mavros/rc/out`
   and breaks the kit's joint. Gravity does the rest.

`kit_manager` and `judge` are **sim-only** (they read Gazebo's true positions).
The drone code never talks to them.

See it yourself (with the sim running):

    ros2 topic echo /drone1/mavros/rc/out --field channels     # index 8 = SERVO9
    ros2 topic echo /sim/kit_events                            # release / landed / reload

### The judge
For every kit that has stopped moving, the judge measures the horizontal distance to the
nearest true person. Within 1 m (the rules) = served. The first kit to serve a person counts;
more kits for the same person are "extra", and kits far from everyone are "wasted". Mission time
= first arming to the last landing (SIM_SPEC metrics). Output: `judge.json`.

First live test: two kits dropped from 30 m over people landed 0.09 m and 0.29 m away.
One landed on a standing person's head (1.9 m up), which is fine: it's within 1 m.

### Visual alignment before release
The target's position comes from the search, but the drone doesn't release on that alone.
At the drop height it keeps re-centring on where the camera sees the person *now*
(mean of the last ~0.5 s of detections of that target). It releases only when:
- the person was seen in the last 0.5 s (a "visual lock"), and
- the drone has been within 0.3 m of them for 1 s (proposed values).

After 20 s without that, it gives up on this target and reports it. It never releases blind.

## Results so far

Search only (`python tools/phase5_acceptance.py --search-only`, base_rect, perfect oracle):

| Check | Target | Measured | Pass |
|---|---|---|---|
| All search lines flown | 12/12 | 12/12 | yes |
| Every person found (confirmed target within 1 m) | 10/10 | 10/10, max 0.13 m, mean 0.035 m | yes |
| Each person counted once | 0 duplicates | 0 | yes |
| No false targets | 0 | 0 | yes |
| (info) search time / distance | | 527 s, 4.67 km (plan 4.61 km) | |
| (info) all 10 found | | 452 s after takeoff | |

Evidence: `results/phase5/search_20261206_173623/` (mission_map.png, summary.json, mission_drone1.json).

### Where to aim the kit (what the drop tests showed)
Drop height 5 m and reload 120 s are provisional values from Vamshi. Results of drop tests in an
empty Gazebo world (kits dropped from 4.8 m, distance where the kit came to rest):
- **Aimed at the person's centre:** standing people 0.7-2.7 m, sitting 0.2-1.5 m (the kit hits the
  head or shoulders and is thrown sideways), lying people 0.0-0.1 m.
- **Aimed 0.5 m beside the person** (Vamshi: "beside the person"): on open ground the kit
  rests exactly where it was dropped. It only goes wrong when it hits an arm or leg.
- **Soft kit** (Vamshi: the kit is soft): Gazebo has only rigid bodies, so the kit is a
  "bean bag" of 5 small boxes joined by floppy hinges. In 72 drops 0.5 m beside the person
  in every direction, 2 landed more than 1 m away; with the rigid box it was 9.
- Changing friction or bounce does nothing: Gazebo's physics engine (DART) takes the lower
  friction of the two surfaces and ignores those settings here.

The drone takes the 0.5 m offset on the side it approaches from (`delivery.aim_offset_m`).
Because the 5 m drop puts the camera at 4.95 m, the detector's minimum height for
geotagging was lowered from 5 m to 2 m.

### Full mission runs (base_rect, perfect oracle)

| Run | Aim | Kit | Served | Wasted | Mission time |
|---|---|---|---|---|---|
| 1 | person's centre | rigid | 6/10 | 4 | 1253 s |
| 2 | 0.5 m beside | rigid | 9/10 | 1 | 1252 s |
| 3 | 0.5 m beside | soft | 9/10 (mean 0.53 m) | 1 | 1253 s |

In all three runs: search 528 s, all 10 people found once (position error ≤ 1 cm by delivery
time), reload after 6 kits with no input, mission time logged. Mission time is 21 min:
under the 30 min cap, far over the 5 min target (one drone; Phase 6 adds the second).
The miss in runs 2 and 3 is the same lying person: the drone always comes from the same
side, and 0.5 m from a lying person's centre is on their arm or head.

Evidence: `results/phase5/acceptance_20261206_175258/`, `..._193926/`, `..._201530/`.

### Final acceptance run (2026-12-17): real weights, 50 m search, lying people aimed at the torso

Changes since run 3: drone mass 6.054 kg (measured 4.854 kg + 6 x 0.2 kg kits), search altitude
50 m (Vamshi), lying people aimed at the torso (Vamshi: "lying: aim at torso"; the detector reports
the box size in `Detection.size_m`, and a target of at least `delivery.lying_min_size_m` = 1.6 m
is "lying"). Drop height was still 5 m in this run.

| Check | Target | Measured | Pass |
|---|---|---|---|
| All search lines flown | 8/8 | 8/8 | yes |
| Every person found, once, no false targets | 10/10 | 10/10, max 1.4 cm | yes |
| All 10 served within 1 m | 10/10 | 10/10, max 0.815 m, mean 0.468 m | yes |
| No kit wasted | 0 | 0 | yes |
| Reload without operator input | yes | yes (1 reload) | yes |
| (info) mission time, sim clock | cap 1800 s, target 300 s | 1352 s | cap met, target not |
| (info) search | | 379 s, all found 302 s after takeoff | |

Four people were lying (person_02, 03, 07, 08) and all four were served (errors 0.11 - 0.81 m).
The largest error of the run, 0.815 m, was a lying person: the margin to the 1 m rule is thin.

Evidence: `results/phase5/acceptance_20261217_001847/` (report.txt, judge.json, mission_map.png).
Phase 2 re-check on the new mass and frame (920.727 mm diagonal): PASS, hover 37.9 % vs 37.8 %,
overshoot 0.154 m (`results/phase2/acceptance_20261217_005147/`).

**Sim time is not wall time.** The sim ran at about 0.8 x real time over the run (1733 s of
waiting for a 1352 s mission) and about 0.3 x while the drone sat on the grid. The 120 s reload is
120 s of *sim* time, which took about 390 s of waiting. All mission times in this note are sim time.

## Closed with these items deferred
- **Geofence upload:** no margin decided (`geofence.margin_m` is `null`). The step is skipped, not done.
- **Drop height:** now 10 m (Vamshi 2026-12-17, "for now"; the real value is to be found by trial). The
  10 m drop was NOT tested in the sim: the accepted run above used 5 m. Margin is thin (0.815 m).
- **Reload time 120 s** is provisional; the battery swap at reload is not defined.
- **Single-drone mission time 22.5 min** against the 5 min target: Phase 6 (two drones) is the first
  chance to improve this.
- `lying_min_size_m` 1.6 uses the oracle's footprint circles; re-check with real YOLO boxes (YOLO mode is
  after Phase 9, and its weights were trained at 15-40 m, not 50 m).

## Watching a run

Two windows let you watch a run while it happens: the Gazebo world itself, and a
live dashboard in your web browser.

```bash
source ~/rescueswarm_sim/env.sh
python tools/phase5_acceptance.py --search-only --gui   # Gazebo window + dashboard
python tools/phase5_acceptance.py                       # headless: dashboard only
python tools/phase5_acceptance.py --no-dashboard        # exactly as before
```

At the start the script prints `LIVE DASHBOARD: open http://127.0.0.1:8765/`.
Open that address in Firefox or Chrome on the lab PC. It only works on this PC
(the server listens on 127.0.0.1, so nobody else on the network can reach it).
The port is `dashboard.port` in `config/sim.yaml`. The dashboard stops when the
run ends; the run folder keeps `mission_map.png` and the JSON files.

**Gazebo window (`--gui`).** The same world the drone flies in, in 3D. The script
asks the window's camera to follow the drone (`/gui/follow` service). Scroll to
zoom; right-click the drone and pick Follow if the view gets lost. Without a
desktop (e.g. over SSH) the script says so and runs headless. The GUI costs GPU
time, so batch runs stay headless.

**Dashboard panels** (refreshed every second):
- *Tiles across the top*: the drone's task and detail (from `/drone1/status`),
  flight mode and armed state, altitude above the ground, ground speed, battery,
  kits left, search lines flown, targets served / confirmed, and mission time
  against the 5 min target and the 30 min cap.
- *Map*: the search area, the planned lawnmower lines (grey once flown), the launch
  grid, the drone (arrow = heading) and its flown path, the targets the drone has
  confirmed, the true people (dashed circles; sim only, can be switched off) and
  the landed kits coloured by the judge: green served, yellow extra, red wasted.
  Scroll to zoom, drag to pan, double-click to reset, hover anything for details.
- *Drone camera*: the latest frame from the downward camera, shrunk, once a
  second, with the detector's detections circled.
- *Altitude and speed charts*: the last 5 minutes.
- *Judge*: people served, delivery error max / mean, kits wasted / extra, reloads,
  mission time.
- *Event log*: task changes, flight mode changes, arm / disarm, kit release,
  landing and reload, new confirmed targets, judge updates.
- *Mission parameters in effect*: the numbers from `config/mission.yaml` and
  `config/drone.yaml` with their status word (proposed, provisional, confirmed ...).

How it works: `rs_sim_tools dashboard` is a ROS node that only *listens* (it never
sends anything to the drone) and serves a small web page with Python's built-in
web server. It is a sim tool because it shows truth (true people, kit verdicts).
The planned lines are recomputed from the same KML and config with the same code
the drone uses (`rs_drone.coverage`); the map's targets are rebuilt from the
drone's detections with the drone's dedupe code, so they appear only for frames
seen after the dashboard started.

Against a sim you started by hand (`tools/sim_gazebo.py --scenario ...` and
`ros2 launch rs_bringup sim_drone.launch.py ... truth_file:=<run>/truth.json`), the
launch file starts the dashboard by itself (`dashboard:=false` to skip). Or start
it alone:

```bash
ros2 run rs_sim_tools dashboard --ros-args -p use_sim_time:=true \
    -p drone:=drone1 -p truth_file:=<run folder>/truth.json
```

You can also read the raw data: `curl http://127.0.0.1:8765/state.json`.
