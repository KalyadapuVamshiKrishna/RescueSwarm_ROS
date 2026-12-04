<!-- Exported from the Claude doc "RescueSwarm Simulation — Build Spec for Claude Code" (https://claude.ai/artifact/WMmLNM7e4hbafAgongWuTi), rev 21, 2026-12-04. The doc is the master copy; re-export this file when it changes. -->

# RescueSwarm Simulation — Build Spec for Claude Code

2026-12-04 · @Vamshi

## 1. How to use this doc

This spec tells Claude Code how to rebuild the RescueSwarm simulation from an empty folder on the lab PC, one phase at a time, so that Vamshi can run and change any scenario himself afterwards. The old setup is outdated and is only used as reference.

**Setup steps for Vamshi**

1. Fill in Section 7 (open items) before Phase 2. Phases 0 and 1 don't need those values.

2. Export this doc as Markdown and save it as `docs/SIM_SPEC.md` in a new folder `~/rescueswarm_sim` on the lab PC.

3. In the same folder, create `CLAUDE.md` with one line: `Read docs/SIM_SPEC.md before any work and follow its working agreement.`

4. Start Claude Code there and say: `Read docs/SIM_SPEC.md and start Phase 0.`

5. Do one phase per session. Read the learning note, run the acceptance test yourself, then say go for the next phase.

**Working agreement (rules for Claude Code)**

- **Teach while building.** Vamshi is new to Linux, ROS 2 and simulation. Before each phase, explain in 10 lines or fewer what it builds and why. After each phase, write `docs/learning/phase-N.md` covering what was built, each new concept in plain words, the commands to run it, and how to tell it works.

- **One phase at a time.** Stop at the phase's acceptance test and show the evidence: command output, log numbers, plot or screenshot paths. Then wait for Vamshi's OK.

- **One source of truth.** Every physical and mission number lives in `config/drone.yaml` or `config/mission.yaml`. Models, ArduPilot params, worlds and nodes are generated from these files or read from them. No magic numbers in code. If the drone changes, editing the YAML and regenerating must be enough.

- **Never invent a number.** For a value marked To confirm, ask Vamshi. For a derived value, put the formula and its inputs in a code comment and in the learning note.

- **The lab PC is shared.** Don't run `sudo apt upgrade`, don't install Python packages globally, and don't change anything outside `~/rescueswarm_sim` or the ArduPilot and ardupilot_gazebo checkouts without asking. Run `df -h` before large builds, because the Linux partition is short on space.

- **Python environment.** Use a project venv at `~/rescueswarm_sim/.venv` created with `--system-site-packages` so ROS Python packages stay visible. Pin `numpy<2`, because the apt `cv_bridge` is built against NumPy 1.x. This is the crash that broke the old `ai_node`.

- **Git from the first minute.** Commit at the end of each step with a message saying what changed and why. Gitignore logs, rosbags, generated models and model weights.

- **Headless first.** Every run must work with `gz sim -s` (no GUI) as well as with the GUI, so batch runs don't need a display.

- **Explain failures.** When something breaks, explain the cause in plain words before fixing it.

- **Respect the sim/real boundary.** Code that will run on the Jetson or the GCS laptop must only use data it would have in real flight: MAVLink, its own camera, messages from the GCS. Only the sim tools and the judge may read Gazebo ground truth.

## 2. Drone and mission source of truth

These tables are the starting values for `config/drone.yaml` and `config/mission.yaml`. Rows marked To confirm must not be guessed. Claude Code asks for them, and Vamshi updates this table when they're measured. The old sim model (8 kg, 850 mm, T-Motor MN5008, 6S Tattu) is obsolete and must not be reused.

**Drone (two identical aircraft)**

| Item | Value | Status |
|---|---|---|
| Airframe | X quadcopter | Confirmed |
| Flight controller | Pixhawk 6C running ArduPilot Copter | Confirmed |
| Propulsion | Hobbywing X6-SE 280KV integrated motor + ESC, 2270 propeller, DroneCAN | Confirmed |
| Thrust curve | Thrust vs throttle at 6S with the 2270 prop, from the Hobbywing datasheet | To confirm |
| Battery | Revogreen 6S 22000 mAh solid-state Li-ion, 22.8 V, XT90 | Confirmed |
| Battery mass | Weigh the pack | To confirm |
| Frame size | Motor-to-motor diagonal (older notes say 1000 mm) | To confirm |
| Centre plate | 220 × 220 mm carbon fibre | Confirmed |
| All-up weight | Weigh the built drone with and without kits. Limit 10 kg per drone, 25 kg for both together. | To confirm |
| Companion computer | Jetson Orin Nano 8 GB, JetPack 6.2. In sim, its nodes run on the lab PC. | Confirmed |
| Camera | Arducam IMX477, 6 mm CS lens, pointing down. Also guides the kit drop. | Confirmed |
| Camera FOV and mount | Measured field of view, resolution used, mount offset from centre | To confirm |
| GNSS | GenX ZED-F9P RTK rover, corrections from a local base via the GCS | Confirmed |
| Video link | HM30. Not simulated: the sim camera feeds ROS directly. | Confirmed |
| Payload | 6 kits per drone, each 20 × 10 × 5 cm; pod 2.5 kg or less | Confirmed |
| Kit mass and release | Kit mass, lowering method, delivery height, release timing | To confirm |

**Mission (NIDAR 2027, Track 1, Problem Statement 1)**

| Item | Value | Status |
|---|---|---|
| Search area | 10 ha; shape not known in advance | Confirmed |
| Launch | 12 × 12 ft grid, always outside the area; all ground setup inside the grid | Confirmed |
| Survivors | Exactly 10 real people | Confirmed |
| Time | Rules cap 30 min. Team target is under 5 min; the clock stops when the drones land. | Confirmed |
| Delivery accuracy | Within 1 m of the person | Confirmed |
| Drop gate | Drop only with RTK Fixed or a visual lock | Confirmed |
| Altitudes | Search at 30 m or higher (detector trained for 15–40 m); delivery height not set | To confirm |
| Coordination | Star topology through one GCS; no drone-to-drone link; no cellular or public Wi-Fi | Confirmed |
| Operator inputs | Start, abort, recall only. Manual override by RC, GCS or RTL. | Confirmed |
| Flow | A drone that finishes searching starts delivering at once; deliveries balanced across both drones | Confirmed |
| Failover | If one drone fails, the other takes its area and remaining survivors | Confirmed |
| Reload | Allowed mid-mission and should need no operator command. Procedure not defined yet. | To confirm |
| Drone separation | Minimum distance between the two drones | To confirm |

## 3. Target environment

Everything is built on the lab PC: Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic 8.15. Decided 4 Dec 2026: stay on Humble. Jazzy can't be installed from apt on 22.04, and upgrading a shared lab PC would disrupt teammates' projects. Humble also matches the Jetson (JetPack 6.2 is Ubuntu 22.04), so code written here carries over. Phase 0 checks what's already installed and reuses it if it's healthy.

| Component | Version / source | Note |
|---|---|---|
| OS | Ubuntu 22.04 (Jammy) | Lab PC, Linux side of a dual boot |
| ROS 2 | Humble (apt, `/opt/ros/humble`) | Don't switch to Lyrical; ArduPilot tooling supports Humble. Jazzy features are off limits. |
| Gazebo | Harmonic (8.15.0 already installed) | `export GZ_VERSION=harmonic` in `~/.bashrc` |
| ArduPilot | Latest Copter stable tag | ~/ardupilot is a dev build. Leave it as is and check out the latest stable Copter tag in a separate git worktree under third_party/. Record the tag, and match the firmware flashed on the Pixhawk 6C. |
| ardupilot_gazebo | `main`, built for Harmonic | Already built on the lab PC; Phase 0 verifies it |
| ROS to Gazebo bridge | `ros-humble-ros-gzharmonic` | Camera images and clock into ROS. Comes from the Gazebo apt repo, not packages.ros.org; Phase 0 verifies the package name. |
| ROS to ArduPilot | `ros-humble-mavros` and `ros-humble-mavros-extras` + GeographicLib datasets | One MAVROS per drone, namespaced. Not installed yet; the apt install needs sudo, so Vamshi runs it. |
| GPU | NVIDIA RTX 5060 Ti, 16 GB | Shared with other teams; camera rendering needs it |

**Machine constraints**

- The lab PC account is shared with teammates on unrelated projects (Isaac Sim, LeRobot, humanoid). Don't touch their folders, environments or running processes.

- The Linux partition was 94% full with 25 GB free on 4 Dec 2026. Report sizes before big builds and stop any build or batch if free space drops below 10 GB (proposed). Keep logs out of git, cap rosbag recording (off by default), and add a cleanup command for `results/`.

- Vamshi's laptop (Windows 11, WSL2 Ubuntu 24.04) has no GPU rendering in WSL2. It can run SITL-only work and runs with cameras turned off. Anything with a camera runs on the lab PC. All code targets Humble, so don't use features that only exist in Jazzy.

## 4. Architecture

Each drone is a column: SITL, MAVROS, a detector and a drone agent, the same stack that will run on the Pixhawk and Jetson. One GCS coordinator sits above both. Gazebo is the only part that's replaced by the real world later.

Only Gazebo and the sim tools know where people really are. The drone and GCS code see only what the real aircraft would.

**Repository layout**

```
rescueswarm_sim/
  CLAUDE.md
  config/
    drone.yaml            # Section 2, drone table
    mission.yaml          # Section 2, mission table
    scenarios/*.yaml      # one file per test case (Section 6)
  tools/
    gen_model.py          # drone.yaml -> Gazebo SDF model
    gen_params.py         # drone.yaml -> ArduPilot .parm
    gen_world.py          # scenario -> world SDF + area KML
  generated/              # models, worlds, params (gitignored, rebuilt)
  ros2_ws/src/
    rs_interfaces/        # messages: Detection, Assignment, DroneStatus, OperatorCmd
    rs_bringup/           # launch files: one drone, two drones, full scenario
    rs_detector/          # oracle mode + YOLO mode
    rs_drone/             # per-drone agent: search, geotag, delivery, reload
    rs_gcs/               # coordinator: area split, allocation, failover, operator cmds
    rs_sim_tools/         # fault injector, kit spawner, delivery judge, metrics
  runner/
    run_scenario.py       # one headless run, start to finish
    batch.py              # many runs: shapes x seeds x faults
    panel/                # local web control panel
  results/                # one folder per run (gitignored)
  docs/
    SIM_SPEC.md           # this doc
    learning/             # phase-N.md notes for Vamshi
```

**Instances and names**

| Drone | SITL instance | SYSID_THISMAV | SITL MAVLink port | Gazebo JSON port | ROS namespace |
|---|---|---|---|---|---|
| drone1 | `-I0` | 1 | tcp 5760 | 9002 | `/drone1` |
| drone2 | `-I1` | 2 | tcp 5770 | 9012 | `/drone2` |

Each model's ArduPilot plugin must use the matching `fdm_port_in`. Batch runs in parallel need their own port block per run.

**Main topics**

- `/droneN/camera/image_raw`, `/droneN/camera/camera_info`: from Gazebo through `ros_gz_bridge`

- `/droneN/detections`: geotagged person detections (lat, lon, confidence, time)

- `/droneN/status`: mode, battery, kits left, task state

- `/gcs/assignments`: GCS to each drone (search polygon, delivery targets, reload, recall)

- `/gcs/operator_cmd`: start, abort, recall

- `/droneN/mavros/...`: everything ArduPilot exposes

In real flight, the link between the GCS and each drone is a telemetry radio. In sim, it's ROS topics, but `rs_gcs` may only send and receive what would fit on that link. Never images, never ground truth.

## 5. Build plan

Ten phases, each ending in an acceptance test Vamshi runs himself. Each phase depends on the one before it, so none can be skipped. Thresholds marked (proposed) are starting values Vamshi can change.

### Phase 0: Audit and fresh workspace

- Check versions of Ubuntu, ROS 2, Gazebo, ArduPilot and ardupilot_gazebo, plus `nvidia-smi` and `df -h`. Reuse the existing ArduPilot and ardupilot_gazebo builds if they pass a quick test; otherwise rebuild them.

- Create `~/rescueswarm_sim`, the git repo, `.gitignore`, the venv and the empty folder tree from Section 4.

- **Done when:** `docs/learning/phase-0.md` lists every version, the ArduPilot tag and free disk space. `ros2 doctor` is clean and `gz sim --version` prints 8.x.

### Phase 1: ArduPilot SITL alone (no Gazebo)

- Run `sim_vehicle.py -v ArduCopter --console --map`. Arm, take off to 20 m, fly to a point in GUIDED mode, RTL, land, all from MAVProxy.

- Start MAVROS against SITL and confirm `connected: true` on `/mavros/state`.

- Write a minimal ROS 2 node that arms, takes off, hovers 10 s and lands through MAVROS.

- Teach: flight modes, pre-arm checks, EKF origin, GUIDED mode, what MAVROS translates. Demo one fault (`simulated GPS off mid-hover; find the parameter for this ArduPilot version with param show SIM_GPS*`) and explain what the EKF and failsafe did.

- **Done when:** the node completes takeoff and landing three times in a row with no manual input, and the ArduPilot logs are saved in `results/`.

### Phase 2: Vehicle model generated from config

- `gen_model.py` reads `drone.yaml` and writes the Gazebo SDF. Use the ardupilot_gazebo iris model only as a structural template.

- Mass = measured AUW. Inertia from a simple layout of parts (frame, battery, pod, arms as boxes and cylinders); every formula goes in the learning note.

- Motor and propeller settings are scaled so static thrust per motor matches the Hobbywing datasheet curve.

- `gen_params.py` writes ArduPilot params: quad X frame, hover throttle estimate (`MOT_THST_HOVER`), battery monitor, speed limits from config.

- **Done when:** sim hover throttle is within 5 percentage points of the hover throttle predicted from the datasheet (proposed). Hover holds 60 s with under 1 m drift and no wind (proposed). A 5 m step in position settles without oscillation; the plot is saved.

### Phase 3: World generator

- `gen_world.py` builds a world from a scenario YAML. The 10 ha search polygon can be a rectangle, long strip, L-shape or irregular polygon. The 12 × 12 ft launch grid goes outside it at a random distance and bearing. Ten person models in mixed poses go inside it. The geographic origin comes from config.

- All randomness comes from the scenario seed. The world also writes the area KML, the same input format the competition gives.

- **Done when:** the same seed gives an identical world. Area is 10 ha ± 1%. All 10 people are inside the polygon and the launch grid is outside it. A top-down image is saved.

### Phase 4: Camera and detection

- Add the downward camera to the model using the IMX477 resolution and measured field of view from config. Bridge it to ROS.

- `rs_detector` has two modes. **Oracle mode** projects the true positions of people into the camera view and applies configurable miss rate, false positives and position noise, so mission logic can be tested without YOLO. **YOLO mode** runs Vamshi's trained YOLO26s-P2 weights on the rendered image.

- Geotagging turns pixel to ground point using drone pose, camera intrinsics, mount offset and flat ground.

- **Done when:** in oracle mode with zero noise at 30 m, geotag error is under 0.3 m (proposed; this tests the geometry). YOLO mode runs without the NumPy crash and reports recall and precision against ground truth on a scripted pass.

### Phase 5: One drone, full mission

- `rs_drone` runs: takeoff, lawnmower search over its polygon (line spacing from camera footprint and overlap in config), dedupe detections, then deliveries. Each delivery is fly to the target, descend, align on a visual lock, release, climb.

- The kit is a Gazebo model released or lowered per config. The judge measures the distance from where the kit lands to the person.

- With 6 kits and 10 people, the drone must return, run a simulated reload (time from config) and relaunch automatically.

- **Done when:** in a no-fault scenario, all 10 people get a kit within 1 m, the reload happens without operator input, and mission time is logged.

### Phase 6: Two drones and the GCS coordinator

- Two SITL instances, two models in one world, namespaced MAVROS and agents.

- `rs_gcs` splits the area and merges detections from both drones, including the same person seen twice. It allocates deliveries so an early finisher starts at once, handles reloads, and reassigns everything if a drone is lost. It accepts start, abort and recall.

- Drones keep the minimum separation from config, for example by flying at different altitudes. That value is To confirm.

- **Done when:** all 10 people are served in two-drone runs, minimum separation is never broken, and abort and recall both work mid-mission.

### Phase 7: Faults and realism

- The fault injector supports wind and gusts (`SIM_WIND_*`), GPS glitch and loss, degraded position accuracy standing in for RTK Float, compass error, battery sag and low-battery failsafe, a drone dying mid-mission (kill its SITL), GCS link loss for N seconds, and detector misses and false positives.

- Sim GNSS isn't true RTK. The RTK Fixed gate is driven by an injector flag plus position noise, and the learning note says so.

- **Done when:** each fault has a scenario and a written expected behaviour, and each run either passes or ends in a clear failure report.

### Phase 8: Scenario runner, metrics and control panel

- `run_scenario.py` launches everything headless, runs until done or timeout, shuts down cleanly (no leftover gz or SITL processes) and writes `results/<run_id>/`: a copy of the scenario, `metrics.json`, ArduPilot logs and a top-down path plot.

- `batch.py` runs a matrix of shapes × seeds × faults and writes one summary table.

- The panel is a local web page to pick shape, seed, launch placement, faults, detector mode and speeds. It runs the sim, shows every metric (not just time) and compares runs side by side.

- **Done when:** Vamshi runs a 20-scenario batch from the panel and reads the summary without help.

### Phase 9: Handover

- README plus three guides: how to add a scenario, how to change the drone (edit YAML, regenerate, re-verify Phase 2), and troubleshooting for the errors hit during the build.

- **Done when:** a teammate who wasn't present runs a scenario from the README alone.

## 6. Scenarios, must-test cases and metrics

A scenario is one YAML file. Changing a test means editing that file or using the panel, never editing code. The values below show the format and are examples only.

```
id: lshape-seed07-wind
seed: 7
area: {shape: l_shape, area_ha: 10}
launch: {placement: random_outside, min_dist_m: 20, max_dist_m: 150}
survivors: {count: 10, poses: [standing, sitting, lying]}
drones: {count: 2, kits_per_drone: 6}
detector: {mode: oracle, miss_rate: 0.05, false_pos_per_ha: 0.1, geo_noise_m: 0.5}
faults:
  wind: {speed_ms: 5, dir_deg: 270, turbulence: 1}
  drone_loss: {drone: drone2, at_s: 120}
limits: {timeout_s: 1800}
```

**Must-test cases** (each a file in `config/scenarios/`, run by `batch.py` on every change)

| ID | Case | Passes when |
|---|---|---|
| M1 | Rectangle, launch beside the long side, no faults | All 10 served within 1 m; time logged against the 5 min target |
| M2 | Long narrow strip, launch at the far end | Same as M1 |
| M3 | L-shape (concave) | Search covers 100% of the polygon |
| M4 | Irregular polygon, launch at a corner | Same as M1 |
| M5 | People less than 3 m apart | Each counted once and each served |
| M6 | Person on the polygon edge or in a corner | Detected and served |
| M7 | One drone lost mid-search | The other finishes the search and all deliveries |
| M8 | One drone lost mid-delivery | Its targets are reassigned; all served |
| M9 | Strong wind and gusts (speed To confirm for the venue) | All served within 1 m, or a clear failure report |
| M10 | RTK Fixed lost and no visual lock | No kit released until the gate is met |
| M11 | Detector false positives | No kit wasted on a false target |
| M12 | Operator abort, then recall | Both drones stop the mission and return safely |
| M13 | GCS link lost to one drone for N seconds | The drone follows its link-loss behaviour; mission recovers |
| M14 | Reload cycle with 10 people and 6 kits per drone | Reload happens without operator input |

**Metrics written to `metrics.json` for every run**

| Metric | Unit |
|---|---|
| Mission time, start to last landing | s |
| Search coverage of the polygon | % |
| Time until all 10 people detected | s |
| Delivery error per person, plus max and mean | m |
| Kits wasted or not delivered | count |
| Minimum distance between the drones | m |
| Battery used per drone | % |
| Distance flown per drone | m |
| Failsafes and mode changes | list |
| Detector recall and precision | ratio |

## 7. Open items for Vamshi

Phase 2 can't start until the first five items are filled in. The rest are needed by the phase in brackets. Write each answer into the Section 2 table and switch its status to Confirmed.

- All-up weight of each built drone, with 6 kits and without

- Motor-to-motor diagonal and arm length

- Hobbywing X6-SE thrust vs throttle table at 6S with the 2270 prop (paste from the datasheet)

- Battery pack mass

- Speed limits to use. Don't carry over 12 m/s from the hexacopter internship without checking it for this quad.

- Camera resolution and frame rate used, measured field of view of the 6 mm lens, mount position (Phase 4)

- Search altitude and delivery height (Phase 5)

- Kit mass, release or lowering method and its timing (Phase 5)

- Reload procedure and expected reload time at the launch grid (Phase 5)

- Minimum separation between the two drones (Phase 6)

- Whether drones may fly outside the search polygon while searching (Phase 5)

- Venue location for the sim origin and expected wind there (Phases 3 and 7)

- Path to the trained YOLO26s-P2 weights on the lab PC (Phase 4)

- Sample KML areas from the rules or past events, if any (Phase 3)

## Sources

- [ros_gz: ROS and Gazebo version pairings (Humble with Harmonic)](https://github.com/gazebosim/ros_gz)

- [ArduPilot: ROS 2 with Gazebo](https://ardupilot.org/dev/docs/ros2-gazebo.html)

- [ArduPilot: Using SITL with Gazebo](https://ardupilot.org/dev/docs/sitl-with-gazebo.html)

- [ardupilot_gazebo plugin (Harmonic on Ubuntu 22.04)](https://github.com/ArduPilot/ardupilot_gazebo)

