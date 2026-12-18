# RescueSwarm Simulation — User Manual

For the operator (Vamshi and teammates). Plain steps, exact commands.
Last updated: 2026-12-06 (see the [Manual changelog](#manual-changelog) at the end).

Other documents:
- [docs/README.md](README.md): documentation index, one chapter per build phase.
- [TROUBLESHOOTING.md](TROUBLESHOOTING.md): every error we have hit, with its fix.
- [PROGRESS.md](PROGRESS.md): where the build is, open questions, decisions.
- [SIM_SPEC.md](SIM_SPEC.md): the build spec (the master plan).
- [learning/](learning/): one note per phase that explains the ideas behind it.

**Contents**
1. [Getting started](#1-getting-started)
2. [Everyday tasks (recipes)](#2-everyday-tasks-recipes)
3. [Tool reference](#3-tool-reference)
4. [Configuration reference](#4-configuration-reference)
5. [When something goes wrong](#5-when-something-goes-wrong)
6. [Manual changelog](#manual-changelog)

**How to read the commands.** Grey boxes are commands. Copy them into a terminal
and press Enter. A line that starts with `#` is a comment: the terminal ignores it.
`<something>` means "put your own value here", without the `< >`.

---

## 1. Getting started

### 1.1 What this project is

RescueSwarm is a computer simulation of our NIDAR 2027 search-and-rescue drones.
Two drones must search a 10-hectare area, find 10 people and drop a first-aid kit
within 1 m of each one. The simulation runs the **same flight code** as the real
drones: **ArduPilot** (the autopilot software on the Pixhawk) runs on the PC as
**SITL** ("Software In The Loop", the real autopilot code compiled for the PC).
**Gazebo** is the 3D physics world that stands in for the real field, the real
drone and its camera. **ROS 2** (Robot Operating System, version "Humble") is the
message system our own programs use to talk to each other. **MAVROS** is a ROS 2
program that translates between ROS 2 and **MAVLink** (the message language
ArduPilot speaks). Our drone code only sees what a real drone would see; only the
sim tools (the "judge" and helpers) may look at where the people really are.

Today one drone flies the whole mission (Phase 5, in progress). Two drones with a
ground station (GCS) coordinator come in Phase 6 (not built yet).

### 1.2 Folder layout

Everything lives in `~/rescueswarm_sim` (`~` means your home folder, `/home/niat`).

| Folder / file | What is in it | Edit it? |
|---|---|---|
| `env.sh` | Sets up a terminal for the project (Section 1.3) | no |
| `config/` | **All numbers**: drone, mission, sim plumbing, tests, scenarios (Chapter 4) | yes, this is where you change things |
| `config/scenarios/` | One YAML file per test world | yes |
| `config/tests/` | Settings of each acceptance test | yes |
| `tools/` | Python and shell tools you run (Chapter 3) | no (code) |
| `ros2_ws/src/` | Our ROS 2 packages (drone mission, detector, sim tools, launch files) | no (code) |
| `generated/` | Models, worlds and ArduPilot parameters made from `config/` | **never by hand**; tools rebuild it |
| `results/` | One folder per run (logs, plots, JSON) | read; delete old runs when disk is low |
| `third_party/` | Our ArduPilot copy (Copter-4.7.3), the ROS↔Gazebo bridge, downloaded person models | no |
| `docs/` | This manual, the spec, progress, learning notes, troubleshooting | yes (docs) |
| `.venv/` | The project's private Python packages | no |
| `runner/` | Empty for now: the scenario runner and web control panel come in Phase 8 | — |

`generated/`, `results/`, `third_party/` and `.venv/` are not stored in git
(they are big or can be rebuilt).

### 1.3 Start every terminal with `source env.sh`

Every new terminal window needs this once, before anything else:

```bash
source ~/rescueswarm_sim/env.sh
cd ~/rescueswarm_sim
```

It prints a line like `RescueSwarm env: ROS_DISTRO=humble, venv=.venv, root=/home/niat/rescueswarm_sim`.

What it does (only for this terminal): loads ROS 2 Humble, our ROS↔Gazebo bridge
and our ROS workspace, activates the project Python (`.venv`), turns off conda,
ignores the shared `~/.local` Python folder (it broke Gazebo once), and tells
Gazebo where our models and the ArduPilot plugin are.

If you forget it, you will see errors like `ros2: command not found`,
`RS_PROJECT_ROOT is not set` or `source env.sh first`.

### 1.4 Build the ROS workspace

Our ROS 2 programs must be "built" (installed into `ros2_ws/install/`) before ROS
can start them. **colcon** is the ROS 2 build tool.

```bash
source ~/rescueswarm_sim/env.sh
cd ~/rescueswarm_sim/ros2_ws
colcon build --symlink-install
cd ..
source env.sh          # pick up the fresh build in this terminal
```

Takes under a minute. `--symlink-install` links our Python files instead of
copying them, so small edits to existing Python code work without rebuilding.

**Rebuild when:** you pulled new code from git, a new node or launch file was
added, a message in `rs_interfaces` changed, or ROS says
`Package 'rs_...' not found` / `No executable found`.

Optional: the unit tests (fast, no simulator):

```bash
cd ~/rescueswarm_sim/ros2_ws
python -m pytest -q src/rs_drone/test src/rs_detector/test src/rs_sim_tools/test
```

Expect `32 passed` (2026-12-06).

### 1.5 Check the setup

```bash
bash ~/rescueswarm_sim/.claude/skills/rescueswarm-sim/scripts/check_env.sh
```

Read-only (changes nothing). Each line starts with `OK`, `WARN` or `FAIL`.
It checks Ubuntu, ROS 2, MAVROS, Gazebo, our ArduPilot, the Gazebo plugin, the
Python venv (NumPy must be below 2), free disk, the GPU, and lists leftover sim
processes. The last line says `Summary: no blocking problems.` or how many
`FAIL`s there are. Some `WARN` lines are expected on this PC (for example "system
ros_gz bridge is built for Gazebo Fortress": we use our own bridge instead).

### 1.6 Clean up stray processes

A crashed or interrupted run can leave Gazebo, SITL or MAVROS running in the
background. They hold network ports (5760, 9002 ...) and the next run fails.

```bash
# 1. Look (safe, changes nothing):
bash ~/rescueswarm_sim/.claude/skills/rescueswarm-sim/scripts/cleanup.sh
# 2. Stop them:
bash ~/rescueswarm_sim/.claude/skills/rescueswarm-sim/scripts/cleanup.sh --yes
```

It only stops processes that are yours **and** belong to this project. Teammates'
programs on the shared PC are listed as "NOT ours, left alone".

**Only one simulation at a time.** Two runs on the same PC fight over the same
ports. Do not start a run while another one is going, and do not run
`cleanup.sh --yes` while a run you want to keep is going (it would stop it).

### 1.7 Disk rules

The Linux partition is nearly full (about 22 GB free, 95 % used, on 2026-12-04).

- Check before any big build or long batch: `df -h ~`
- **Stop** building or running batches if free space drops below **10 GB**.
- See what `results/` uses: `du -sh ~/rescueswarm_sim/results/*`
- Delete old run folders you don't need, for example the Phase 1 debugging runs:
  `rm -r ~/rescueswarm_sim/results/phase1/bisect_*`. Keep the runs named as
  evidence in [PROGRESS.md](PROGRESS.md). There is no automatic results cleanup
  command yet.
- Don't record rosbags (they are off by default). Don't `pip install` outside
  `.venv`, and never run `sudo apt upgrade` on this shared PC.

---

## 2. Everyday tasks (recipes)

Every recipe assumes a fresh terminal where you ran:

```bash
source ~/rescueswarm_sim/env.sh
cd ~/rescueswarm_sim
```

### 2.1 Run a full mission and watch it

The Phase 5 acceptance test starts everything (Gazebo, SITL, MAVROS, detector,
kit manager, judge, dashboard), lets the drone fly the whole mission on its own
(search → deliver kits → reload → deliver the rest → land), checks the result and
shuts everything down.

1. Make sure nothing is left over:
   ```bash
   bash .claude/skills/rescueswarm-sim/scripts/cleanup.sh
   ```
2. Start the run. With the Gazebo 3D window:
   ```bash
   python tools/phase5_acceptance.py --gui
   ```
   or headless (no 3D window, dashboard only, lighter on the GPU):
   ```bash
   python tools/phase5_acceptance.py
   ```
   Another world: add `--scenario config/scenarios/base_lshape.yaml`.
3. When the script prints `LIVE DASHBOARD: open http://127.0.0.1:8765/`, open
   **http://127.0.0.1:8765/** in Firefox or Chrome **on the lab PC** (it is not
   reachable from other machines).
4. Wait. A full mission takes about **21 minutes** (the sim runs at real time).
   The terminal prints a line each time the drone's task changes.
5. At the end it prints a PASS/FAIL table and `RESULT: PASS` or `RESULT: FAIL`,
   with the run folder (Section 2.4).

To stop early: press **Ctrl-C** once and wait; it shuts everything down. If
something is left, run `cleanup.sh --yes`.

**The Gazebo window (`--gui`).** The world in 3D. The script asks the window's
camera to follow the drone. Scroll to zoom. If the view gets lost, right-click
the drone and pick *Follow*. Without a desktop (e.g. over SSH) the script says so
and runs headless.

**The dashboard panels** (refresh every second):

| Panel | What it shows |
|---|---|
| Tiles (top row) | Drone task and detail, flight mode and armed state, altitude above ground, ground speed, battery, kits left, search lines flown, targets served / confirmed, mission time against the 5 min target and the 30 min cap |
| Map (top-down) | Search area, planned lawnmower lines (grey once flown), launch grid, the drone (arrow = heading) and its path, the targets the drone confirmed, the true people (dashed circles, sim only), landed kits coloured by the judge: **green** served, **yellow** extra, **red** wasted. Scroll = zoom, drag = pan, double-click = reset, hover = details |
| Drone camera | Latest downward camera frame (small, once a second), detections circled |
| Altitude / speed charts | Last 5 minutes |
| Judge | People served, delivery error max / mean, kits wasted / extra, reloads, mission time |
| Event log | Task and mode changes, arm/disarm, kit release, landing, reload, new targets, judge updates (newest first) |
| Mission parameters in effect | The numbers from `mission.yaml` and `drone.yaml` with their status word (Chapter 4) |

Words used: a **target** is a person the drone has found and confirmed (seen in
enough camera frames). **Served** = a kit landed within 1 m of a person.
**Extra** = a second kit for an already served person. **Wasted** = a kit more
than 1 m from everyone.

The raw data behind the page: `curl http://127.0.0.1:8765/state.json`.
The dashboard stops when the run ends; the run folder keeps `mission_map.png`.

**Full mission needs two numbers.** The script refuses to start the full mission
if `delivery.drop_height_m` or `reload.time_s` in `config/mission.yaml` is empty
(`null`). Both are set to provisional values now (5 m, 120 s).

### 2.2 Run the search only

Search the whole area, then fly home and land (no kits dropped). About 12 minutes.

```bash
python tools/phase5_acceptance.py --search-only          # add --gui for the 3D window
```

PASS means: all lines flown, every person found once, no false targets.

### 2.3 Run each phase's acceptance test

Each acceptance test starts and stops everything itself and writes a new folder
in `results/`. Run them one at a time.

| Phase | Command | Time | Checks |
|---|---|---|---|
| 0 | `python tools/check_sitl_gazebo.py` | ~1 min | Our ArduPilot flies a stock "iris" drone in headless Gazebo |
| 1 | `python tools/phase1_acceptance.py` | a few min | ROS node arms, takes off to 20 m, hovers 10 s, lands, 3 times; logs saved; nothing left running |
| 1 (demo) | `python tools/phase1_gps_fault_demo.py` | ~2 min | GPS switched off in a hover; report of what ArduPilot did |
| 1 (demo) | `bash tools/phase1_mavproxy_flight.sh` | ~4 min | Scripted MAVProxy flight (no Gazebo) |
| 2 | `python tools/phase2_acceptance.py` | ~3 min | Hover throttle vs datasheet, 60 s hover drift, 5 m step response |
| 3 | `python tools/phase3_acceptance.py` | ~1.5 min | 104 worlds: repeatable per seed, 10 ha, people inside, launch grid outside, KML |
| 4 | `python tools/phase4_acceptance.py` | ~4 min | Camera + oracle detector: geotag error under 0.3 m at 30 m |
| 5 | `python tools/phase5_acceptance.py` | ~21 min | Full mission (Section 2.1) |
| 6 | `python tools/phase6_acceptance.py` | ~16 min | Two drones + GCS, one mission, separation checked |
| 6 | `python tools/phase6_web_check.py` | ~7 min | The GCS web page against a live two-drone sim, with screenshots |
| 6 | `python tools/gcs_demo.py --drones N` | until Ctrl-C | The GCS console with a pretend fleet of N drones (no sim) |

The last lines print `RESULT: PASS` or `FAIL` (Phases 1-5) and the run folder.
After any change to the drone, re-run Phase 2. After changes to the camera or
geometry, re-run Phases 2-4.

### 2.4 Read the results folder

Each run writes `results/<phase>/<kind>_<date>_<time>/`, for example
`results/phase5/acceptance_20261206_193926/`. Open it with:

```bash
ls results/phase5/                                   # list runs, newest last
xdg-open results/phase5/<run folder>/mission_map.png # open a picture
less results/phase5/<run folder>/report.txt          # read a text file (q to quit)
```

| File | What it is |
|---|---|
| `report.txt` | The run's log as printed in the terminal, ending in the PASS/FAIL table |
| `summary.json` | The results as data: `passed`, each check, the measured numbers |
| `judge.json` | (Phase 5) The judge's verdict: `people_served`, `delivery_error_m` (max/mean), `kits_wasted`, `kits_extra`, `reloads`, `mission_time_s`, plus every kit and person |
| `mission_drone1.json` | (Phase 5) What the drone's mission node did: search lines, targets, times, distance flown, error if any |
| `kit_events_drone1.jsonl` | (Phase 5) One line per kit event: release, landed (with true position), reload |
| `mission_map.png` | (Phase 5) Top-down map: area, lines, flown path, targets, people, landed kits |
| `truth.json`, `world.sdf`, `area.kml` | The world of this run: true people positions (sim only), the Gazebo world, the search area as the competition would give it |
| `step_response.png`, `hover_track.png` | (Phase 2) Plots of the 5 m step and the hover |
| `geotag_errors.png`, `detections.json`, `frames/` | (Phase 4) Geotag errors, every detection, camera frames with the oracle's marks |
| `maps/` | (Phase 3) Top-down map of every generated world |
| `gz_sim.log`, `sitl.log`, `mission.log`, `ros_launch.log`, `launch.log` | Program output, for debugging |
| `sitl/` or `logs/` with `*.BIN` | ArduPilot flight logs (open with Mission Planner, or `mavlogdump.py`) |

Pass/fail thresholds are in `config/tests/phase<N>.yaml`.

### 2.5 Make a new scenario (test world)

A **scenario** is one YAML file describing a test world. A **seed** is the
starting number for the random choices: the same seed always gives the same world.

1. Copy a base scenario:
   ```bash
   cp config/scenarios/base_rect.yaml config/scenarios/my_test.yaml
   ```
2. Edit it (`nano config/scenarios/my_test.yaml`; save with Ctrl-O, Enter, exit with Ctrl-X):
   - `id:` a new name, the same as the file name (`my_test`). It becomes the folder name.
   - `seed:` any whole number.
   - `area: {shape: ...}`: `rectangle`, `strip`, `l_shape` or `irregular`.
   - `launch:` `min_dist_m` / `max_dist_m` from the area edge (only `placement: random_outside` exists).
   - `survivors:` `count` and `poses` (`standing`, `sitting`, `lying`).
   - `detector:` oracle noise for a less perfect detector: `miss_rate` (0-1),
     `false_pos_per_ha`, `geo_noise_m`.
   - `visual: {area_outline: false}` hides the yellow outline on the ground (default: shown).
3. Generate it and look at the map:
   ```bash
   python tools/gen_world.py config/scenarios/my_test.yaml
   xdg-open generated/worlds/my_test/topdown.png
   ```
4. Fly it:
   ```bash
   python tools/phase5_acceptance.py --scenario config/scenarios/my_test.yaml
   ```

Not used yet (they are in the files for later phases): `drones:` (Phase 6),
`faults:` (Phase 7), `limits:` (Phase 8). Special placements such as "people
less than 3 m apart" or "person on the edge" are not built yet.

### 2.6 Change the drone

All physical numbers are in `config/drone.yaml`. Models and parameters are made
from it, so editing the YAML and regenerating is enough.

1. Edit the value in `config/drone.yaml` (for example `mass.auw_kg` after weighing
   the drone). Update the comment next to it: the status word and the date.
2. Check the derived numbers (hover throttle, inertia, camera footprint):
   ```bash
   python tools/drone_model.py
   ```
3. Regenerate (optional: every sim start does this itself):
   ```bash
   python tools/gen_model.py --drone drone1
   python tools/gen_params.py --drone drone1
   ```
4. If mass, size or motors changed, re-tune in the sim (Section 2.7).
5. Re-run the Phase 2 test and check it passes:
   ```bash
   python tools/phase2_acceptance.py
   ```
6. Then re-run the later tests you care about (Phase 4, Phase 5).

`generated/params/rs_quad.parm` is what the **real** Pixhawks should get.
`generated/params/sim_drone1.parm` is for the simulator only.

### 2.7 Re-tune in the sim (AutoTune)

**AutoTune** is ArduPilot's built-in procedure that "twitches" the drone and
adjusts its control **gains** (how hard it reacts to errors).

```bash
python tools/autotune_sim.py --save         # ~8 min; writes config/tuning_sim.yaml
python tools/phase2_acceptance.py           # check the result
```

- Without `--save` it only reports the gains.
- `--from-initial` ignores the gains already in `config/tuning_sim.yaml` and starts from ArduPilot's initial values.
- These gains are **sim only** (they go into `sim_drone1.parm`, never onto the
  real Pixhawks): the sim motors react faster than real 22-inch props. The real
  drones need their own AutoTune in flight.

### 2.8 View a world, or fly by hand

Look at a generated world in Gazebo (no drone):

```bash
gz sim generated/worlds/base_lshape/world.sdf
```

Close the window to stop. Or just the map: `xdg-open generated/worlds/base_lshape/topdown.png`.

Put the drone on the launch grid of a scenario and fly it yourself:

```bash
# terminal 1: Gazebo + SITL (Ctrl-C stops both)
python tools/sim_gazebo.py --scenario config/scenarios/base_rect.yaml --gui
# terminal 2: MAVProxy, the command-line ground station
mavproxy.py --master tcp:127.0.0.1:5762
#   then type:  mode guided   arm throttle   takeoff 20   mode rtl
```

To also run the ROS side (MAVROS, detector, kit manager, judge, dashboard) on that
hand-started sim, in a third terminal:

```bash
ros2 launch rs_bringup sim_drone.launch.py drone:=drone1 \
    truth_file:=results/manual/<the folder sim_gazebo printed>/truth.json \
    scenario_file:=config/scenarios/base_rect.yaml
```

Without `--scenario`, `sim_gazebo.py` uses a flat empty test world.

---

## 3. Tool reference

"Sim only" = may read Gazebo ground truth; never runs on the real drone.
"Real-drone code" = uses only what the real drone has (MAVROS, its camera, the
area KML, config); the same code is meant to run on the Jetson.
All tools need `source env.sh` first and are run from `~/rescueswarm_sim`.

### 3.1 Setup and housekeeping scripts

#### `env.sh`
- **Purpose:** prepare a terminal (Section 1.3).
- **Command:** `source ~/rescueswarm_sim/env.sh`
- **Reads:** `config/sim.yaml` (plugin folder). **Time:** 1 s.

#### `check_env.sh`
- **Purpose:** health check of the whole setup (Section 1.5). Read-only.
- **Command:** `bash .claude/skills/rescueswarm-sim/scripts/check_env.sh`
- **Output:** OK/WARN/FAIL lines; exit code = number of FAILs. **Time:** ~15 s.
- Overrides (rarely needed): environment variables `RS_DISK_WARN_GB` (20), `RS_DISK_FAIL_GB` (10), `ARDUPILOT_DIR`, `ARDUPILOT_GAZEBO_DIR`.

#### `cleanup.sh`
- **Purpose:** list or stop this project's leftover Gazebo / SITL / MAVROS processes (Section 1.6).
- **Command:** `bash .claude/skills/rescueswarm-sim/scripts/cleanup.sh [--yes]`
  (no option or `--list`: only list; `--yes`: stop them, gently first).
- Also lists busy sim ports (5760/5770 SITL, 9002/9012 Gazebo). **Time:** a few seconds.

#### `tools/fetch_assets.sh`
- **Purpose:** download the three Gazebo Fuel person models (once per PC).
- **Command:** `bash tools/fetch_assets.sh`
- **Reads:** `config/sim.yaml` `people_models`. **Output:** `third_party/fuel/`. Needs internet.

### 3.2 Generators (config → files)

#### `tools/drone_model.py`
- **Purpose:** compute and print every derived drone number: prop constants,
  hover point, mass layout, inertia, sim vs datasheet thrust, payload, camera FOV
  and ground footprint. Other tools import it, so each formula exists once.
- **Command:** `python tools/drone_model.py`
- **Reads:** `config/drone.yaml`, `config/mission.yaml`, the datasheet CSV. **Output:** terminal only. **Time:** 1 s.

#### `tools/gen_model.py`
- **Purpose:** `drone.yaml` → Gazebo model of the drone (with camera, kit pod, 6 kits on detachable joints) and a flat test world.
- **Command:** `python tools/gen_model.py --drone drone1`
- **Reads:** `drone.yaml`, `mission.yaml` (kits), `sim.yaml` (ports).
- **Output:** `generated/models/rs_quad_drone1/`, `generated/models/rs_kit/`, `generated/worlds/flat_drone1.sdf`. **Time:** 1 s.

#### `tools/gen_params.py`
- **Purpose:** `drone.yaml` → ArduPilot parameter files.
- **Command:** `python tools/gen_params.py --drone drone1`
- **Reads:** `drone.yaml`, `mission.yaml` (layers, `safety`), `sim.yaml` (drone order), `config/tuning_sim.yaml`.
- **Output:** `generated/params/rs_quad.parm` (aircraft: also for the real Pixhawks),
  `generated/params/rs_drone1.parm` (that drone's safety params: `RTL_ALT_M` = its own layer, `RTL_CONE_SLOPE 0`;
  load it on that drone's real Pixhawk too, see [SAFETY.md](SAFETY.md)) and `generated/params/sim_drone1.parm`
  (SITL only). **Time:** 1 s.

#### `tools/gen_world.py`
- **Purpose:** scenario YAML → world.
- **Command:** `python tools/gen_world.py config/scenarios/<id>.yaml [more.yaml ...]`
- **Reads:** the scenario, `mission.yaml` (defaults), `sim.yaml` (person models).
- **Output:** `generated/worlds/<id>/` with `world.sdf` (Gazebo), `area.kml`
  (search area, competition format), `truth.json` (true positions, sim only),
  `topdown.png` (map). **Time:** a few seconds.

#### `tools/geo.py`, `tools/mav_flight.py`
Helper modules imported by other tools (polygon maths and metres ↔ lat/lon;
a small MAVLink helper). Not run directly.

### 3.3 Simulation starters and test helpers

#### `tools/sim_gazebo.py`
- **Purpose:** regenerate the drone(s), then start Gazebo + SITL for one or two drones (no ROS).
- **Command:** `python tools/sim_gazebo.py [--drone drone1] [--drone drone2] [--gui] [--scenario config/scenarios/<id>.yaml]`
  - two `--drone` flags start both drones (needs `--scenario`): they stand at opposite corners of the launch grid, 2.5 m apart (`launch.corner_inset_m`), one SITL each.
  - `--gui`: open the Gazebo window (default: headless server).
  - `--scenario`: that scenario's world with the drone on its launch grid; without it, the flat test world.
- **Output:** `results/manual/gazebo_drone1_<time>/` (logs, and with a scenario `world.sdf` + `truth.json`).
- **Connect:** MAVProxy on `tcp:127.0.0.1:5762` (MAVROS uses 5760); drone2 uses 5772 and 5770. Ctrl-C stops everything. Sim only.

#### `tools/autotune_sim.py`
- **Purpose:** run ArduPilot AutoTune on the sim drone (Section 2.7).
- **Command:** `python tools/autotune_sim.py [--save] [--from-initial]`
- **Reads:** `config/tests/autotune.yaml`, `sim.yaml`. **Output:** `results/tuning/autotune_<time>/` (report.txt, gains.yaml, logs); with `--save` also `config/tuning_sim.yaml`. **Time:** ~8 min. Sim only.

#### `tools/render_people.py`
- **Purpose:** render the three person models from above and the side, to check they load and that their footprints are right.
- **Command:** `python tools/render_people.py`
- **Output:** `results/phase3/people_render_<time>/top.png`, `side.png`. **Time:** under a minute.

#### `tools/check_sitl_gazebo.py` (Phase 0 quick test)
- **Purpose:** toolchain test: our ArduPilot flies ArduPilot's stock iris in headless Gazebo, climbs 3 m, lands.
- **Command:** `python tools/check_sitl_gazebo.py [--hop-alt 3.0] [--timeout 180] [--mavlink tcp:127.0.0.1:5760] [--apg ~/ardupilot_gazebo]`
- **Output:** `results/phase0/sitl_gazebo_<time>/report.txt`. **Time:** ~1 min.

### 3.4 Acceptance tests and demos

All of them start and stop everything they need and print `RESULT: PASS/FAIL` (Phase 1-5).

| Tool | Options | Reads | Output folder | Time |
|---|---|---|---|---|
| `tools/phase1_acceptance.py` | none | `config/tests/phase1.yaml` | `results/phase1/acceptance_<time>/` | a few min |
| `tools/phase1_gps_fault_demo.py` | none | `phase1.yaml`, `sim.yaml` | `results/phase1/gps_fault_<time>/report.txt` | ~2 min |
| `tools/phase1_mavproxy_flight.sh` | none | `phase1.yaml`, `sim.yaml` | `results/phase1/mavproxy_<time>/` | ~4 min |
| `tools/phase2_acceptance.py` | none | `config/tests/phase2.yaml` | `results/phase2/acceptance_<time>/` | ~3 min |
| `tools/phase3_acceptance.py` | none | `config/tests/phase3.yaml`, `config/scenarios/base_*.yaml` | `results/phase3/acceptance_<time>/` | ~1.5 min |
| `tools/phase4_acceptance.py` | none | `config/tests/phase4.yaml` | `results/phase4/acceptance_<time>/` | ~4 min |
| `tools/phase5_acceptance.py` | `--search-only`, `--scenario <yaml>`, `--gui`, `--no-dashboard` | `config/tests/phase5.yaml`, `mission.yaml` | `results/phase5/acceptance_<time>/` or `search_<time>/` | ~21 min full, ~12 min search |
| `tools/phase6_acceptance.py` | `--scenario <yaml>`, `--gui` | `config/tests/phase6.yaml`, `mission.yaml` | `results/phase6/acceptance_<time>/` | ~13 min |
| `tools/phase6_web_check.py` | none | `config/tests/phase6.yaml`, `sim.yaml` `gcs_web` | `results/phase6/webcheck_<time>/` (report, page_*.png) | ~7 min |
| `tools/safety_check.py` | `--case link` or `--case battery`, `--gui` | `config/tests/safety.yaml`, `mission.yaml` | `results/safety/<case>_<time>/` | ~16 min link, ~10 min battery |

`safety_check.py` injects one fault into a two-drone mission and checks the reaction
([SAFETY.md](SAFETY.md)). `--case link`: the GCS radio link to drone1 is cut for 40 s as it starts
descending to a person; it must climb to its layer, release nothing, hold, then carry on, and the mission
must still serve everyone. `--case battery`: drone2's simulated battery drops below 19 V as it starts
descending; ArduPilot's failsafe RTL must take it home on its own 65 m layer, rs_drone must keep its hands
off, and the GCS must clear nobody else for the launch pad until it has landed; then the operator recalls
drone1.

`phase5_acceptance.py` options: `--search-only` searches then lands (no
deliveries); `--scenario` replaces the scenario in `phase5.yaml` (path from the
project folder); `--gui` opens the Gazebo window and follows the drone;
`--no-dashboard` skips the web dashboard.

### 3.5 ROS 2 launch files (package `rs_bringup`)

A **launch file** starts several ROS programs (nodes) at once with the right settings.

#### `sim_drone.launch.py`: the ROS side of one simulated drone
Start Gazebo + SITL first (`tools/sim_gazebo.py --scenario ...`). Then:

```bash
ros2 launch rs_bringup sim_drone.launch.py drone:=drone1 \
    truth_file:=<run folder>/truth.json scenario_file:=config/scenarios/base_rect.yaml
```

Starts: the ROS↔Gazebo bridge (camera, clock, true pose), MAVROS, the detector,
and if `truth_file` is given also the kit manager, the judge and the dashboard.
All on simulation time.

| Argument | Default | Meaning |
|---|---|---|
| `drone` | `drone1` | Instance name in `config/sim.yaml` |
| `mode` | empty | Detector mode `oracle` or `yolo`; empty = from `mission.yaml`/scenario. Only `oracle` works today |
| `truth_file` | empty | The run's `truth.json` (needed for oracle mode and the sim tools) |
| `scenario_file` | empty | Scenario YAML (its `detector:` block overrides `mission.yaml`) |
| `out_dir` | temp folder | Where the bridge config, kit events and `judge.json` go |
| `judge` | `true` | Start the delivery judge |
| `dashboard` | `auto` | `true` / `false` / `auto` (= on when `truth_file` is given) |

It does **not** start the mission node: run that yourself (3.6) or use `phase5_acceptance.py`.

#### `sitl_mavros.launch.py`: SITL alone (no Gazebo) + MAVROS
```bash
ros2 launch rs_bringup sitl_mavros.launch.py drone:=drone1 out_dir:=results/manual/sitl_test
```
Uses ArduPilot's built-in simple physics. Used by Phase 1. Default `out_dir`:
`results/sitl_drone1_<time>/`. MAVROS starts 3 s after SITL.

### 3.6 ROS 2 nodes

Start a node with `ros2 run <package> <name> --ros-args -p <param>:=<value> ...`.

#### `rs_drone mission` — the mission (real-drone code)
- **Purpose:** connect, plan lawnmower lines over the KML area, take off, search,
  merge detections into targets, deliver kits nearest first (fly above, descend to
  the drop height, align on the person seen by the camera, open the latch, climb),
  fly home and reload when out of kits, land when done.
- **Command:**
  ```bash
  ros2 run rs_drone mission --ros-args -p use_sim_time:=true \
      -p drone:=drone1 -p kml_file:=<area.kml> -p out_dir:=<run folder>
  ```
  Parameters: `drone`, `kml_file` (required unless `gcs:=true`), `out_dir`, `stop_after` (`search` = search only),
  `gcs` (default false). With `-p gcs:=true` (Phase 6) the drone takes its work from the GCS instead of a KML:
  it waits for an `Assignment` on `/gcs/assignments` (search polygon, altitude, people to serve), searches and
  serves exactly that, and obeys ABORT (hold, release nothing, wait for a recall) and RECALL (home and land)
  at any moment. Messages (`rs_interfaces`): `Assignment`, `DeliveryTarget`, `OperatorCmd` (start / abort /
  recall, on `/gcs/operator_cmd`), `TargetReport` (`/droneN/targets`), `DeliveryReport` (`/droneN/deliveries`).
- **Safety ([SAFETY.md](SAFETY.md)):** before take-off it sets ArduPilot `RTL_ALT_M` to its own layer. If the
  autopilot leaves GUIDED on its own (battery failsafe RTL, the pilot's RC switch, EKF failsafe) it stops
  flying the drone and reports task `override` until landed: it never switches back. With `gcs:=true`, after
  `coordination.gcs_lost_s` (15 s) without a GCS message while flying it stops, climbs straight up to its
  layer and holds (task `gcs lost`), and carries on when the link is back. After an error it flies home on its
  layer and lands through the launch pad; only if that fails does it hand over to ArduPilot RTL.
- **Reads:** `mission.yaml` (`search`, `delivery`, `kit`, `reload`, `coordination.gcs_lost_s`), `drone.yaml` (camera, payload, landing gear), `sim.yaml` (stream rate).
- **Publishes:** `/drone1/status` and MAVROS setpoints (with `gcs:=true` also `/drone1/targets`, `/drone1/deliveries`). **Writes:** `<out_dir>/mission_drone1.json`.

#### `rs_gcs gcs` — the GCS and its web page (Phase 6)
- **Purpose:** the coordinator for **any number of drones** (area split into N equal pieces, one altitude
  layer each, detection merge, delivery sharing, abort / recall, keeping the drones apart) with an operator
  console in the browser. The fleet is the `drones:` list in `config/sim.yaml` (or `-p drones:=[...]`).
- **The console:** top bar: mission phase, mission time, fleet online, search area, people found, served,
  separation now (or the closest so far), and the START / ABORT / RECALL buttons (each asks to confirm).
  Red/yellow alert strip under it: separation below `min_separation_m`, link lost, low battery, a drone's
  mission failed, GCS not reachable. Left: mission progress (search lines, deliveries, kits) and the fleet,
  one card per drone (state, link, height, battery, kits, search progress); click a card to select it.
  Centre: **Map** (areas in each drone's colour, tracks, launch-pad zone, people, the person each drone is
  serving, a red line between two drones that are too close; scroll = zoom, drag = pan, click a drone =
  select, double-click / ⤢ = fit) or **Video wall** (every drone's camera, refreshed as snapshots so many
  drones do not exhaust the browser's connections). Below: Events and a People table. Right: the selected
  drone's **live camera**, telemetry (mode, motors, height / layer, heading, battery, kits, served, person
  being served, search lines, link) and that drone's own events.
- **Command:** `ros2 launch rs_bringup gcs.launch.py` (port from `config/sim.yaml` `gcs_web`, 8780), then open
  **http://127.0.0.1:8780/**. Or `ros2 run rs_gcs gcs --ros-args -p web_port:=8780 -p use_sim_time:=true`.
  Without `web_port` there is no page; give the area with `-p area_file:=<area.kml>` and use
  `ros2 run rs_gcs operator start|abort|recall`.
- **Using the page:** *Load map…* (or drag the file onto the map; refused if the outline crosses itself or
  is outside `coordination.area_limits_ha`) -> *START* (needs a map and every drone reporting a position) ->
  *ABORT* (drones hold, release nothing) / *RECALL* (drones fly home and land, one at a time). The map is only
  changeable before START.
- **Keeping apart (step 6):** layers `search_altitude_stagger_m` (15 m) apart; one drone at a time on the
  launch pad (take-off, landing, reload), the others outside `pad_zone_radius_m` (20 m) or on the ground; no
  two drones serving people within 20 m of each other; the 3-D distance is monitored and a breach logged.
  `coordination.max_altitude_m` (TO CONFIRM; null = off) refuses a fleet whose top layer is too high.
  While a drone is under the autopilot's own control (failsafe RTL or LAND, the pilot: task `override`) or out
  of contact while last seen in the air, the launch pad is cleared for nobody else, and an unused clearance is
  withdrawn ([SAFETY.md](SAFETY.md)). Link lost / back and these pad holds appear in the events.
- **Sim-only fault hook:** `-p sim_faults:=true` (off by default; never on the real GCS) lets a
  `std_msgs/String` "drone1 30" on `/sim/faults/gcs_link` cut the radio link to drone1 for 30 s both ways.
  Used by `tools/safety_check.py`.
- **Safety:** the page listens on 127.0.0.1 only and has no login; it checks the Host header and refuses POSTs that
  do not carry `X-Requested-With: gcs-web` or come from another origin, so another web page cannot press its
  buttons. Do not change `gcs_web.host` to `0.0.0.0` unless the network is yours alone.
- **Video:** in flight it is the HM30 link; in the sim it is the camera topic, shrunk to `video_width_px` at
  `video_fps` and sent as Motion JPEG. The coordinator never uses pictures: only radio-sized messages.
  The page shows no ground truth (the sim dashboard does).

#### `tools/gcs_demo.py` — the GCS console with a pretend fleet (no simulator)
- **Purpose:** try the real console and the real coordinator with any number of drones, for operator
  practice and screenshots. The pretend drones are straight-line toys (take off one at a time, search two
  laps of their piece, find people within 30 m, deliver, land): **not** a flight test.
- **Command:** `python tools/gcs_demo.py --drones 4` then open **http://127.0.0.1:8781/**.
  `--auto` loads a demo area and presses START; `--speed 4` pretend seconds per second;
  `--screenshot out.png --at 120` saves the page at pretend time 120 s and exits.

#### `rs_drone takeoff_land` — Phase 1 test node (real-drone code)
Arm, take off, hover, land, N times. Every number is a parameter (no defaults on purpose):
```bash
ros2 run rs_drone takeoff_land --ros-args -r __ns:=/drone1 \
  -p takeoff_alt_m:=20.0 -p hover_s:=10.0 -p repeats:=1 -p alt_tolerance_m:=1.0 \
  -p timeout_connect_s:=60.0 -p timeout_ready_to_arm_s:=120.0 -p timeout_climb_s:=60.0 \
  -p timeout_land_s:=120.0 -p stream_rate_hz:=10
```
Needs `sitl_mavros.launch.py` running.

#### `rs_detector detector` — finds and geotags people (real-drone geotagging; oracle part sim only)
- **Purpose:** for each camera frame, find people and turn their pixel position
  into latitude/longitude (**geotagging**), using the drone's own pose from MAVROS.
- **Modes:** `oracle` (sim only: projects the true people into the image, with
  optional miss rate, false positives and noise). `yolo` is **not built yet**
  (deferred to after Phase 9).
- **Parameters:** `drone`, `mode`, `truth_file`, `scenario_file`, `max_pose_wait_s` (1.0).
- **Reads:** `drone.yaml` (camera), `mission.yaml` (`detector`), `sim.yaml`.
- **Publishes:** `/drone1/detections` every processed frame (also when empty).
- Skips frames when the camera is tilted more than 20°, lower than 2 m, or the pose stream has a gap.

#### `rs_sim_tools kit_manager` — kit latch and reload (sim only)
Watches the autopilot's servo outputs (`/drone1/mavros/rc/out`, SERVO9-14). When
a kit's servo opens, it lets that kit fall in Gazebo; reports when it lands; when
the drone stands disarmed on the launch grid it puts landed kits back (reload).
Publishes `/sim/kit_events`; writes `kit_events_drone1.jsonl`. Parameters: `drone`, `truth_file`, `out_dir`.

#### `rs_sim_tools judge` — delivery judge (sim only)
For every landed kit: distance to the nearest true person; within 1 m = served.
Mission time = first arming to the last landing. Publishes `/sim/judge`; writes
`judge.json` after every change. Parameters: `drones`, `truth_file`, `out_dir`.

#### `rs_sim_tools dashboard` — live web dashboard (sim only, read-only)
Serves the page of Section 2.1 on http://127.0.0.1:8765/ (port: `dashboard.port`
in `sim.yaml`). It only listens; it never sends anything to the drone.
```bash
ros2 run rs_sim_tools dashboard --ros-args -p use_sim_time:=true \
    -p drone:=drone1 -p truth_file:=<run folder>/truth.json
```
Parameters: `drone`, `truth_file`, `kml_file`, `scenario_file`, `port` (0 = from
`sim.yaml`), `camera` (true), `camera_hz` (1.0), `camera_width` (480).
Pages: `/`, `/state.json`, `/camera.jpg`.

### 3.7 ROS topics worth watching

With a run going, in another terminal (after `source env.sh`):

| Command | What you see |
|---|---|
| `ros2 topic list` | Every topic that exists right now |
| `ros2 topic echo /drone1/status` | Mission task, detail, kits left, lines, targets |
| `ros2 topic echo /drone1/mavros/state` | `connected`, `armed`, flight `mode` |
| `ros2 topic echo /drone1/detections` | Geotagged people, one message per camera frame |
| `ros2 topic echo /drone1/mavros/local_position/pose` | Drone position (metres) from its own estimate |
| `ros2 topic echo /drone1/mavros/global_position/rel_alt` | Height above home |
| `ros2 topic echo /drone1/mavros/rc/out --field channels` | Servo outputs (index 8 = SERVO9, first kit) |
| `ros2 topic echo /sim/kit_events` | Kit release / landed / reload (sim only) |
| `ros2 topic echo /sim/judge` | Judge verdict as JSON (sim only) |
| `ros2 topic echo /sim/drone1/odometry` | True drone pose from Gazebo (sim only) |
| `ros2 topic hz /drone1/camera/image_raw` | Camera frame rate (should be ~30) |
| `ros2 run rqt_image_view rqt_image_view /drone1/camera/image_raw` | The camera picture in a window |

Press Ctrl-C to stop watching. `echo` only listens; it changes nothing.

### 3.8 Scenario runner and batch runs (`runner/`)

#### `runner/run_scenario.py` — one headless run of one scenario
- **Purpose:** two drones (the scenario's `drones.count`) + GCS fly the scenario from START to the last
  landing; then metrics and PASS/FAIL. The same flow as the Phase 6 acceptance test, for any scenario.
- **Command:** `python runner/run_scenario.py config/scenarios/<id>.yaml [--block N] [--out <folder>] [--gui]`
  - `--block N`: port block. 0 (default) uses the ports in `config/sim.yaml`; N >= 1 moves every SITL instance
    by N x `batch.instances_per_block`, its ports with it, and gives the run its own ROS domain
    (`batch.ros_domain_base` + N, localhost only) and Gazebo partition (`rs_blockN`), so runs don't see each
    other. `batch.py` sets it; use it by hand only if another run is going.
- **Output:** `results/runs/<id>_<time>/` (or `--out`): `metrics.json`, `summary.json` (checks), `report.txt`,
  `paths.png`, `judge.json`, `gcs_summary.json`, every process log, the scenario copy.
- **metrics.json** (SIM_SPEC Section 6): mission time; search coverage measured from flight (each 0.5 s of
  true pose: the camera's usable image projected through the real attitude, frames the detector would drop
  not counted); time until all people were found; delivery error per person, max, mean; kits wasted;
  reloads; minimum distance between the drones; battery used and distance flown per drone; mode changes and
  failsafes; detector recall and precision at the GCS; wall time.
- **PASS** = every mission node ended without error, everyone served within 1 m, no kit wasted, the drones
  never closer than `min_separation_m`, plus the scenario's optional `expect:` (e.g. `coverage_min_pct: 99`).
- **Time:** ~13-20 min. **Exit codes:** 0 PASS, 1 FAIL, 3 refused (unsupported fault).

#### `runner/batch.py` — many runs, several at once
- **Purpose:** run a batch file's scenarios x seeds x detector settings, `parallel` at a time, and write one
  summary table.
- **Command:** `python runner/batch.py config/batches/core.yaml [--parallel N] [--dry-run]`
  (`--dry-run` lists the runs without flying).
- **Batch files:** `config/batches/core.yaml` (4 shapes x 2 seeds x perfect / noisy detector = 16 runs),
  `config/batches/smoke.yaml` (2 runs at once, checks the machinery). Format in the script's header.
- **Output:** `results/batch/<id>_<time>/`: `summary.md` (the table to read), `summary.csv`, `summary.json`,
  `progress.log`, one folder per run, the generated scenario copies.
- **Time:** about (runs / parallel) x 20 min; `core` at 3 at a time ≈ 2 h. Ctrl-C stops the active runs cleanly.
- Kills anything a run leaves behind (its SITL instances, processes naming its folder) and notes it.

### 3.9 Not built yet

- **YOLO detector mode**: deferred to after Phase 9 (weights path is in `mission.yaml`).
- **Geofence upload**: waits for `geofence.margin_m`.
- **Fault injector** (wind, GPS loss, drone loss ...): Phase 7. `run_scenario.py` refuses a scenario with `faults:` until then.
- **Web control panel** (`runner/panel/`): Phase 8. The scenario runner and batch runs exist (Section 3.8).
- **Automatic results cleanup command**: not built; delete old runs by hand (Section 1.7).

---

## 4. Configuration reference

### 4.1 The rule: never hard-code a number

Every physical and mission number lives in a YAML file in `config/`. Code and
generated files read them from there. To change the drone or the mission, change
the YAML, never the code and never a file in `generated/`. If you don't know a
value, leave it empty (`null`) and mark it `TO CONFIRM`: tools that need it stop
with a clear message instead of guessing.

### 4.2 What lives where

| File | What is in it |
|---|---|
| `config/drone.yaml` | The drone: frame size, landing gear, all-up weight, battery, motor/prop and datasheet table, PWM range, flight speed limits, IMU position, camera (sensor, lens, image size, fps, mount), kit pod (layout, servos), sim-only physics settings (incl. the soft-kit "bean bag": `kit_segments`, joint damping and limit), tuning starting values |
| `config/mission.yaml` | The mission: geographic origin, search area (10 ha, shape families), launch grid, survivors, rules (time cap, 1 m accuracy, min search altitude), detector defaults, search (altitude, line overlap, dedupe), delivery (drop height, aim 0.5 m beside the person, aim at the torso of a lying person (`lying_min_size_m`), alignment), kit (incl. `soft`), reload, geofence |
| `config/sim.yaml` | Simulator plumbing: MAVROS stream rate, ArduPilot folder, plugin folder, per-drone ports / SYSID / ROS namespace, person models, dashboard port |
| `config/tuning_sim.yaml` | AutoTune gains for the sim drone. **Written by** `autotune_sim.py --save`; don't edit by hand |
| `config/mavros_plugins.yaml` | The 16 MAVROS plugins we load (more makes MAVROS drop the link). Add one only when needed, then re-run the Phase 1 test |
| `config/datasheets/*.csv` | Hobbywing thrust/current/RPM/torque table |
| `config/tests/phase1..5.yaml`, `autotune.yaml` | Settings and pass thresholds of each test |
| `config/scenarios/*.yaml` | One test world each (Section 2.5): `base_rect`, `base_strip`, `base_lshape`, `base_irregular` |

Drone instances (from `sim.yaml`):

| Drone | SITL instance | SYSID | MAVROS port | Tools / MAVProxy port | Gazebo port | ROS namespace |
|---|---|---|---|---|---|---|
| drone1 | 0 | 1 | tcp 5760 | tcp 5762 | 9002 | `/drone1` |
| drone2 | 1 | 2 | tcp 5770 | tcp 5772 | 9012 | `/drone2` (used from Phase 6) |

### 4.3 Status words

Each value has a comment saying how sure we are of it:

| Word | Meaning |
|---|---|
| `confirmed` | The spec says Confirmed (rules, chosen hardware) |
| `given` | Vamshi gave it (with date), not yet measured on the built drone |
| `provisional` | A stand-in Vamshi chose until the real value is known |
| `datasheet` | Copied from a manufacturer datasheet |
| `default` | ArduPilot 4.7.3 default, kept on purpose |
| `proposed` | Claude's suggestion; Vamshi may change it (listed in PROGRESS.md) |
| `derived` | Computed from other values by `tools/drone_model.py` (formula in the comment) |
| `numerical` | A simulator-only setting that keeps the physics engine happy |
| `TO CONFIRM` / `null` | Unknown; must be measured or decided, never guessed |

### 4.4 Values still provisional or TO CONFIRM (2026-12-06)

From [PROGRESS.md](PROGRESS.md). When you get a real value, put it in the YAML,
change the status word, and tell Claude so the affected tests are re-run.

| Value | Where | Now |
|---|---|---|
| All-up weight with / without kits | `drone.yaml` `mass.auw_kg` | 6.054 kg with 6 kits (measured 4.854 kg + 1.2 kg kits); re-weigh with the payload mechanism |
| Landing gear stance and height | `drone.yaml` `landing_gear_height_m` | 0.25 m proposed; model tips over easily |
| Motor diagonal / arm length | `drone.yaml` `motor_diagonal_m` | 0.9207 m measured (adjacent motors 0.651 m) |
| Speed limits | `drone.yaml` `flight_limits` | ArduPilot defaults for now |
| Battery failsafe voltages | `drone.yaml` `battery` | RTL at 19 V or below (`battery.low_voltage_v`) |
| Battery position and size | `drone.yaml` `battery_position_m` | centre, proposed |
| Camera image size / fps, measured FOV, mount | `drone.yaml` `camera` | 1920×1080 @ 30 provisional; HFOV 65° given; centre mount proposed |
| Drop height | `mission.yaml` `delivery.drop_height_m` | 10 m provisional (Vamshi 2026-12-17; find the real value by trial) |
| Reload time; battery swap at reload | `mission.yaml` `reload` | 120 s provisional; `battery_swap: null` |
| Geofence margin | `mission.yaml` `geofence.margin_m` | `null` (TO CONFIRM) |
| Pod design and release mechanism | `drone.yaml` `payload` | 1×2×3 pod, one servo per kit, proposed |
| Minimum separation between drones | (Phase 6) | not set |
| Venue location (sim origin) and wind | `mission.yaml` `origin` | CMAC test field placeholder |
| Sample competition KML areas | — | none yet |

---

## 5. When something goes wrong

First moves for any problem:
1. `bash .claude/skills/rescueswarm-sim/scripts/check_env.sh`
2. `bash .claude/skills/rescueswarm-sim/scripts/cleanup.sh` (add `--yes` to stop leftovers)
3. In the failing terminal: `echo $ROS_DISTRO $GZ_VERSION $VIRTUAL_ENV` should print `humble harmonic /home/niat/rescueswarm_sim/.venv`.

### The 5 most common problems

**1. `ros2: command not found`, `RS_PROJECT_ROOT is not set`, `source env.sh first`, or `No module named ...`**
- Cause: the terminal was not set up.
- Fix: `source ~/rescueswarm_sim/env.sh` and try again. Do this in every new terminal.

**2. "Address already in use", SITL or MAVROS won't connect, Gazebo starts twice**
- Cause: an earlier run (or a run still going) holds the ports.
- Fix: `bash .claude/skills/rescueswarm-sim/scripts/cleanup.sh` to look, then `--yes`
  to stop them. Make sure no one else is running a sim from this project at the same time.

**3. `Package 'rs_drone' not found`, `No executable found`, or a new feature is missing**
- Cause: the ROS workspace was not rebuilt after new code arrived.
- Fix: rebuild (Section 1.4): `cd ~/rescueswarm_sim/ros2_ws && colcon build --symlink-install && cd .. && source env.sh`.

**4. The dashboard page does not open**
- Check the run is still going: the dashboard only lives while the run lives.
- Use the browser **on the lab PC**, address exactly `http://127.0.0.1:8765/`.
- If you used `--no-dashboard`, there is none. If port 8765 is taken, change `dashboard.port` in `config/sim.yaml`.

**5. `phase5_acceptance.py` stops at once with "cannot run the full mission: ... not set"**
- Cause: `delivery.drop_height_m` or `reload.time_s` is `null` in `config/mission.yaml`.
- Fix: fill in the value (ask Vamshi if unknown), or run `--search-only`.

Also common:
- **`--gui` says "no desktop display here"**: you are on SSH or a text console.
  The run continues headless; use the dashboard.
- **A test FAILs**: open `report.txt` in the run folder; the table at the end says
  which check failed, and `summary.json` has the numbers. Logs (`sitl.log`,
  `mission.log`, `ros_launch.log`) show what each program said.
- **Disk almost full**: Section 1.7.

For everything else, see **[TROUBLESHOOTING.md](TROUBLESHOOTING.md)**: every error
we have met, grouped by Python, processes, Gazebo, ArduPilot, MAVROS and builds.

---

## Manual changelog

| Date | What changed |
|---|---|
| 2026-12-06 | First version: getting started, recipes (full mission with Gazebo GUI and live dashboard, search only, acceptance tests, results folder, new scenario, change the drone, AutoTune, view a world), tool reference for all tools, nodes and launch files up to Phase 5, configuration reference, common problems. |
| 2026-12-18 | Scenario runner and batch runs (Section 3.8): port blocks for parallel runs (`sim.yaml` `batch`), measured coverage, `config/batches/`. |
| 2026-12-18 | Safety layer: per-drone RTL height (`rs_<drone>.parm`), rs_drone hands-off / GCS-lost hold / safe return, GCS pad hold for autopilot-controlled or silent drones, sim-only link-cut hook, `tools/safety_check.py`; [SAFETY.md](SAFETY.md). |
| 2026-12-07 | Config reference: aiming rule (0.5 m beside, torso for lying people via `delivery.lying_min_size_m`), soft kit settings. Detections now carry a box size (`box_w`, `box_h`, `size_m`). |
