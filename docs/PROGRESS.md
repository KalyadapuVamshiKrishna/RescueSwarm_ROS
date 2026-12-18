# RescueSwarm sim — progress

Last updated: 2026-12-18 (Phase 6 steps 6 and 6b done; critical review in docs/REVIEW_2026-12-18.md)

## Current phase
Phase 6 — Two drones and the GCS coordinator. Status: **in progress** (steps 1-4, 6, 6b done; 5 and 7 open). Review of all work so far: [REVIEW_2026-12-18.md](REVIEW_2026-12-18.md).
Phase 5 closed 2026-12-17 on Vamshi's instruction, with the geofence deferred (no margin) and the 10 m drop untested.
Phase 4 OK'd by Vamshi 2026-12-06 ("proceed"); YOLO mode deferred to after Phase 9.

## Done
| Phase | Finished | Acceptance evidence | Learning note |
|---|---|---|---|
| 0 | 2026-12-04 (OK'd by Vamshi) | ros2 doctor 5/5; gz 8.15.0; quick test PASS (`results/phase0/sitl_gazebo_20261204_151113/`) | [phase-0.md](learning/phase-0.md) |
| 1 | 2026-12-04 (OK'd by Vamshi) | 3/3 cycles, 0 dropouts, logs saved (`results/phase1/acceptance_20261204_160459/`); MAVProxy flight; GPS-loss demo | [phase-1.md](learning/phase-1.md) |
| 2 | 2026-12-04 (OK'd by Vamshi, then tuned in sim) | hover throttle 47.7 % vs 47.6 %; 60 s drift < 1.1 cm; 5 m step after tuning: overshoot 0.154 m, undershoot 0.202 m (`results/phase2/acceptance_20261204_175048/`, tune `results/tuning/autotune_20261204_174228/`) | [phase-2.md](learning/phase-2.md) |
| 3 | 2026-12-04 (OK'd by Vamshi) | 104 worlds: identical per seed, 10.000 ha, 1040/1040 people inside, grid outside 23.7-149.0 m, KML 0.7 mm; base worlds load in Gazebo (`results/phase3/acceptance_20261204_175410/`); people render (`results/phase3/people_render_20261204_175014/`) | [phase-3.md](learning/phase-3.md) |
| 4 | 2026-12-06 (OK'd by Vamshi; YOLO mode deferred to after Phase 9) | oracle geotag error max 14.7-19.5 cm < 0.3 m over 3 runs, 4/4 people, 0 false (`results/phase4/acceptance_20261204_184858/`); Phase 2/3 regression PASS | [phase-4.md](learning/phase-4.md) |
| 5 | 2026-12-17 (closed on Vamshi's instruction; geofence deferred, 10 m drop untested) | 10/10 served within 1 m (max 0.815 m, mean 0.468 m), 0 wasted, reload without input, mission 1352 s sim time (`results/phase5/acceptance_20261217_001847/`); Phase 2 re-check PASS on 6.054 kg and the 920.727 mm frame | [phase-5.md](learning/phase-5.md) |

Setup done 2026-12-04: spec exported to `docs/SIM_SPEC.md` (doc rev 21, Humble),
project skill `.claude/skills/rescueswarm-sim/` created, fresh repo started.

## Steps in the current phase
Phase 6 (Vamshi 2026-12-17: use my proposed values: min separation 10 m with staggered altitudes, drones at opposite grid corners, equal-area halves):
1. [x] drone2 in the sim: both SITLs link to their own Gazebo model (ports 9002/9012), drones 2.51 m apart on the grid
2. [x] Messages (Assignment, DeliveryTarget, OperatorCmd, TargetReport, DeliveryReport)
3. [x] rs_drone `gcs:=true` mode: area/altitude/targets from /gcs/assignments, ABORT = hold, RECALL = home + land. 8 new unit tests; NOT flown yet. The standalone Phase 5 path changed slightly (the visual lock now follows any sighting within the dedupe radius of the target, not the same target object): re-run the Phase 5 acceptance after step 4.
4. [x] rs_gcs: logic + ROS node + two-drone launch. First two-drone run `results/phase6/acceptance_20261217_011408/`: 10/10 served within 1 m (max 0.572 m, mean 0.373 m), 0 wasted, mission 583 s (one drone: 1352 s; target 300 s), split 5.0 + 5.0 ha at 50 / 60 m, GCS found each person once; separation FAILS (2.51 m at t=31 s: both took off together), as expected.
   GCS web page (operator tool): load KML, START/ABORT/RECALL, map with tracks, status, live video, events; guards against other web pages; 21/21 against a live sim (`results/phase6/webcheck_20261217_013301/`).
   DroneStatus now carries lat/lon/height/search_done/current_target; mission.yaml has a `coordination:` section (separation 10 m, stagger 10 m: all proposed).
5. [ ] Drone loss (status timeout: survivors take the remaining area and people).
6. [x] Keeping apart. Launch pad shared: the GCS clears one drone at a time (pad_request / pad_clear) when the others are on the ground or > 20 m away; take-offs, landings and reloads one at a time. Altitude layers 15 m apart (drone2 at 65 m; accepted 2026-12-17 with the 20 m pad zone). No delivery within 20 m of another drone's person or hover. 3-D distance monitor in the GCS. The drone now reports its person for the whole delivery (current_target), not only the hover.
   Run `results/phase6/acceptance_20261218_080717/`: PASS 7/7, closest 37.48 m at t=423 s, 10/10 served (max 0.575 m, mean 0.352 m), 0 wasted, mission 720 s (583 s before: staggered take-off and landing cost ~140 s).
   Known gap: a drone descending to a person while another passes overhead on its layer is only monitored, not prevented.
6b. [x] GCS for N drones: split_n (recursive equal-area cuts), assignment of pieces to launch spots, one layer per drone, `coordination.max_altitude_m` (TO CONFIRM), pairwise distance monitor; new console page; `tools/gcs_demo.py` pretend fleet (checked with 2 and 6 drones).
7. [ ] Acceptance (incl. abort / recall mid-mission) + learning note; stop for OK
Review fixes (docs/REVIEW_2026-12-18.md "Fix plan"):
- A. [x] Doc drift fixed (2026-12-18).
- B. [~] Safety layer (2026-12-18, docs/SAFETY.md): per-drone `RTL_ALT_M` = own layer (gen_params `rs_<drone>.parm` + set by rs_drone), `RTL_CONE_SLOPE 0`; rs_drone hands off when the autopilot leaves GUIDED, holds on its layer after `gcs_lost_s` (15 s, proposed) without the GCS, flies home itself after an error (RTL only as fallback), climbs straight up before flying home; GCS holds the launch pad while a drone is under autopilot control or silent in the air. 12 new unit tests (114 total) incl. GCS node wiring tests. Live: `tools/safety_check.py --case link` PASS 9/9 (`results/safety/link_20261218_113855/`, 10/10 served despite a 40 s link cut mid-descent), `--case battery` PASS 12/12 (`results/safety/battery_20261218_122944/`: RTL on its 65 m layer, pad held until landed, RECALL received). Found and fixed: `operator_cli` could lose a command (now sent 3 times, repeats ignored by the GCS node). Open: geofence (needs margin), battery critical action, companion-loss watchdog, simultaneous failsafe landings (SAFETY.md "Remaining risks").
- C. [~] Batch runner (2026-12-18, USER_MANUAL 3.8): `runner/run_scenario.py`, `runner/batch.py`, port blocks (own SITL ports, ROS domain, Gazebo partition per run), measured coverage. First `core` batch (4 shapes x 2 seeds x perfect/noisy detector, `results/batch/core_20261218_141900/`, 2 h 03 min at 3 parallel, ~0.6x real time each): **3/16 PASS**. Coverage 100 % in all 15 flown runs, recall 1.0, mission 653-809 s. Failures, by cause:
  1. Separation 5.85 m (strip s11): drone2 descended to deliver through drone1's 50 m layer while drone1 transited past. Delivery spacing compares only delivery points, not transit paths vs descent columns. Real bug.
  2. Kit bounces off sitting people (L-shape s23 2.8 m, irregular s23 3.2 m, smoke L-shape s13 1.9 m): 0.5 m beside is inside a sitting person's outline. Standing person at 1.04 m (irregular s11): 0.5 m offset + 0.3 m align tolerance leaves no margin. Needs a decision on the aim point.
  3. All 8 noisy runs wasted 3-7 kits at 1.0-1.7 m: the oracle adds 0.5 m geo noise to every frame incl. the 10 m final align, harsher than a real camera at 10 m. Noise model to be scaled with height.
  4. Startup crash (rect s23 perfect): both mission nodes died at 35 s, rclpy "Logger severity cannot be changed between calls". To find.
  - SITL battery never drains with the Gazebo JSON backend (22.8 V, 0 A all flight): endurance untested; metric reports null.
- D-G. [ ] Time budget, real-world tests, GCS field link, then steps 5/7.

Phase 5 steps (closed):
Phase 5 (Vamshi 2026-12-06: search 30 m, drop from a low hover, kit 200 g, flying outside the
polygon allowed inside a geofence; drop height, reload time, geofence margin, landing gear not known yet):
1. [x] Phase 5 inputs in `config/mission.yaml` (`search`, `delivery`, `kit`, `reload`, `geofence`)
2. [x] Search planner `rs_drone/coverage.py`: 100 % coverage on 104 generated areas, 3.9-6.4 km per search
3. [x] Dedupe `rs_drone/targets.py` (one target per person, confirmed after N frames)
4. [x] Kits on the drone model (DetachableJoint, 2x3 pod), release from SERVO9-14 via DO_SET_SERVO; kit falls; reload re-attaches on the grid (`rs_sim_tools/kit_manager`)
5. [x] Delivery judge (`rs_sim_tools/judge`): kit rest position vs person, mission time; live test 0.085-0.29 m from 30 m (`results/dev/kit_flow_*`)
6. [x] `rs_drone` mission node, search part: PASS on base_rect: 12 lines, 4.67 km, 527 s; 10/10 people found once, max 0.13 m, 0 false (`results/phase5/search_20261206_173623/`)
   Regression with kits on the model: Phase 2 PASS, hover 47.7 % vs 47.6 %, overshoot 0.154 m (`results/phase2/acceptance_20261206_174713/`)
7. [~] Deliveries: flow works (drone within ~5 cm of its aim point at every release). Runs on base_rect:
   - run 1, aim at centre, rigid kit: 6/10 (kits glance off standing/sitting people) `acceptance_20261206_175258`
   - run 2, aim 0.5 m beside, rigid kit: 9/10 `acceptance_20261206_193926`
   - run 3, aim 0.5 m beside, soft kit: 9/10, mean 0.53 m `acceptance_20261206_201530`
   The one miss both times: lying person_02 (kit lands on an arm/head and rolls 2-3.6 m).
   - run 4 (2026-12-17), lying people aimed at the torso, 50 m search, AUW 6.054 kg, 5 m drop: **10/10**, max 0.815 m, mean 0.468 m, 0 wasted, mission 1352 s, 1 reload (`acceptance_20261217_001847`).
     Reload block took ~390 s against reload.time_s 120: reason not found yet.
   - Drop height changed to 10 m (Vamshi 2026-12-17) and NOT yet tested (he chose to skip the check).
8. [x] Reload: out of kits -> home, land, 120 s, relaunch, no operator input (same run)
9. [ ] Geofence upload (needs margin)
10. [ ] Acceptance (spec P5) + learning note; stop for OK

## Open blockers
- **YOLO mode (deferred to after Phase 9):** needs the finished YOLO26s-P2 weights and their path. torch + ultralytics are installed.
- **Landing gear dimensions (To confirm before Phase 5):** with the proposed 0.22 m
  stance (plate corners) and 0.25 m legs the model tips over easily (it fell over
  after landing on a person, 2026-12-04).
- **MAVROS stalls 1.6-2.8 s during SITL boot** (pose stream gap, before takeoff
  in every run). Harmless so far; the detector skips frames across pose gaps.
- **Sim airframe is more agile than a real 22" drone** (AutoTune ACC_*_MAX 4-18x the
  docs' values): the sim motors have no spin-up lag. AutoTune gains are kept sim-only.
  Consider a motor time constant in drone.yaml once a real value is known (To confirm).
- **Diagonal vs prop size: resolved 2026-12-17.** Measured 920.727 mm motor-to-motor
  (651.052 mm between adjacent motors) with 22" props: 92 mm clear between props.
  The earlier 471.127 mm was wrong. The sim model now uses 920.727 mm, so its inertia
  changed: re-run Phase 2 (and probably AutoTune) before trusting the old gains.
- **Pixhawk firmware:** flash both Pixhawk 6Cs with ArduCopter **4.7.3** so the
  aircraft runs the same code as the sim (check in Mission Planner/QGC).
- **Spec doc to update (Vamshi):** Section 3 still says `ros-humble-ros-gzharmonic`;
  the decision below replaces it with a source build in `third_party/ros_gz_ws`.
- **Disk:** 22 GB free, 95% used, after the torch + ultralytics install (2026-12-04). Stop builds below 10 GB.
- **Laptop (open question, not blocking):** Humble has no apt packages for
  Ubuntu 24.04, so SITL work on the WSL2 24.04 laptop would need a 22.04 WSL
  distro. Decide only if laptop work is wanted.

## To confirm (SIM_SPEC Section 7) — still missing
- [~] All-up weight: 3.384 kg no battery, 4.854 kg with battery, 6.054 kg with 6 kits (Vamshi 2026-12-17); payload mechanism not built, re-weigh once installed
- [ ] Landing gear: stance (leg spacing) and height (model tips easily with the proposed 0.22 m / 0.25 m) (Phase 5)
- [x] Motor diagonal 920.727 mm, adjacent 651.052 mm, 22" props (Vamshi 2026-12-17); arm length not needed
- [x] Hobbywing X6-SE thrust table — 280KV + MFP 22x7.0 at 23 V, `config/datasheets/` (2026-12-04)
- [x] Battery pack mass — 1.5 kg (Vamshi 2026-12-04); pack dimensions and position still unknown
- [ ] Speed limits for this quad — ArduPilot 4.7.3 defaults for now (Vamshi 2026-12-04)
- [~] Battery failsafe: RTL at 19 V or below (Vamshi 2026-12-17, in params); critical-level action and voltage-compensation range still open
- [ ] Camera resolution + frame rate (1920x1080@30 provisional), HFOV 65 deg (Vamshi 2026-12-17; assumed to apply to the 1920 px image; was 55.3 deg datasheet-derived), mount position (centre, proposed) (Phase 4)
- [x] YOLO26s-P2 weights: `/home/niat/finetuned_best.pt` (fine-tuned on public data; retraining on own data planned). YOLO mode still deferred to after Phase 9
- [x] Search altitude 50 m (Vamshi 2026-12-17; was 30 m). Outside YOLO's 15-40 m training range
- [~] Drop height 10 m provisional (Vamshi 2026-12-17; was 5 m), NOT flown yet; real value by trial; safety and rules check open (review item 1)
- [x] Kit mass 200 g, release = drop from a low hover (Vamshi 2026-12-06)
- [~] Reload time 120 s provisional (Vamshi 2026-12-06); procedure and battery swap still to confirm
- [x] Flying outside the polygon while searching: allowed, inside a geofence (Vamshi 2026-12-06)
- [ ] Geofence margin outside the search polygon (Phase 5)
- [ ] Pod design: where the pod sits, release mechanism (sim: one servo per kit), and that it doesn't block the camera (Phase 5)
- [~] Minimum separation 10 m (proposed, used); altitude layers 15 m apart and launch-pad zone 20 m accepted (Vamshi 2026-12-17)
- [ ] Venue location (sim origin; CMAC placeholder in mission.yaml) and expected wind (Phase 7)
- [ ] Sample KML areas, if any (Phase 3)

## Decisions made
- 2026-12-04: Build on **Ubuntu 22.04 + ROS 2 Humble** + Gazebo Harmonic (the
  lab PC as installed) instead of 24.04 + Jazzy, because that is what the lab PC
  already runs. (Vamshi)
- 2026-12-04: Old setup moved from `~/rescueswarm_sim` to `~/rescueswarm_old`
  (renamed whole, git history and uncommitted changes kept). New
  `~/rescueswarm_sim` started as a fresh git repo on branch `main` holding only
  the skill and docs. The old folder is read-only reference. (Vamshi)
- 2026-12-04: GitHub repo `KalyadapuVamshiKrishna/RescueSwarm_ROS` (SSH remote,
  key `~/.ssh/id_ed25519_vamshi` set for this repo only via `core.sshCommand`).
  `main` = new build. `old-setup` = old project with full history, authors set
  to Vamshi (Vamshi wrote it; the shared PC's git identity showed a teammate).
  Commits in this repo use `KalyadapuVamshiKrishna <curiuskrish@gmail.com>`.
  Pushing needed Vamshi's key passphrase at first, so Vamshi ran `git push`; since
  2026-12-17 Claude pushes after each commit (asks Vamshi if the push hangs).
- 2026-12-04: Vamshi ran cleanup.sh: the two orphaned MAVROS processes (from the
  bisect.py mistake) are stopped; none left running.
- 2026-12-04: Disk cleanup (23 GB → 31 GB free). Archived to GitHub, then deleted
  locally: the old project (branch `old-setup`, its final uncommitted work
  included, plus tags `baseline-10of10`, `rev11-phase3-passed`,
  `single-drone-validated`, `two-drone-independent`), `~/nidar_ws` (branch
  `nidar-ws`), `~/drone_ws` + `drone_ws_complete` + both zips (branch
  `drone-ws`). Build outputs and unmodified third-party clones were left out and
  are listed in each branch's `ARCHIVE_README.md`. Deleted the 1.3 GB audit
  `.txt`; its `.gz` copy stays in `~`. This repo fetches only `main`, no tags. (Vamshi)
- 2026-12-04: ArduPilot **Copter-4.7.3** (latest stable) for the sim, in a worktree
  at `third_party/ardupilot-Copter-4.7.3`; the Pixhawks get flashed to match. (Vamshi)
- 2026-12-04: ROS↔Gazebo bridge: build ros_gz from source in `ros2_ws` with
  `GZ_VERSION=harmonic` (Phase 4), because the system package is for Fortress and
  the apt Harmonic package would remove 7 packages teammates may use. (Vamshi)
- 2026-12-04: MAVROS loads only the plugins in `config/mavros_plugins.yaml`. With
  the default list MAVROS 2.17 drops the link every 20-30 s (TCP and UDP). The
  spec's TCP 5760 link stays; UDP was tested and is no better. (Vamshi approved the tests)
- 2026-12-04: `config/sim.yaml` added for the Section 4 instance table (ports,
  SYSID, namespaces) so no tool hard-codes them; physical/mission numbers still
  go only in drone.yaml / mission.yaml (Phase 2).

- 2026-12-04: Phase 2 inputs (Vamshi): motor-to-motor diagonal 471.127 mm;
  sim AUW = 8.8 kg = Hobbywing recommended 2.2 kg/axis × 4 (expected real AUW
  ~8 kg, unknown until assembled), so the sim tests the motors at their
  recommended limit; battery 1.5 kg; speed limits = ArduPilot defaults for now.

- 2026-12-04: Tune in sim before Phase 3 (Vamshi). ArduPilot's initial parameters for
  22" props go in rs_quad.parm (also for the real drones); AutoTune gains found in the
  sim go only in sim_<drone>.parm (config/tuning_sim.yaml). AUTOTUNE_AGGR 0.10.
- 2026-12-04: Phase 3 inputs (Vamshi): origin = CMAC placeholder; launch grid 20-150 m
  from the area; people = Gazebo Fuel models (OpenRobotics), downloaded to third_party/fuel.
- 2026-12-04: Phase 4 inputs (Vamshi): camera FOV from the datasheets for now
  (IMX477 4056 px x 1.55 um = 6.287 mm wide, 6 mm lens -> HFOV 55.3 deg; re-measure);
  resolution/fps not known yet -> 1920x1080 @ 30 fps provisional; camera at the frame
  centre pointing straight down (proposed). Oracle detector first, YOLO later.
- 2026-12-04: ros_gz built from tag 0.244.26 (not the `humble` branch head): the head
  needs `marine_acoustic_msgs` (DVL bridge), which is not installed. Underlay
  workspace `third_party/ros_gz_ws`, only ros_gz_bridge/ros_gz_image/ros_gz_interfaces.
- 2026-12-04: Sim lat/lon map = ArduPilot's spherical formula (tools/geo.py), because
  SITL makes the GPS with it; WGS84 put the GPS 0.49 m off at 144 m. SITL `--home` =
  world origin. Phase 3 acceptance re-run PASS. (Claude; explained in phase-4.md)
- 2026-12-04: `env.sh` sets `PYTHONNOUSERSITE=1`: project Python = .venv + apt, not
  `~/.local` (its protobuf 4.x broke Gazebo's Python bindings). Matplotlib is now apt 3.5.1.
- 2026-12-04: torch 2.11.0+cu128 and torchvision 0.26.0+cu128 installed in `.venv`
  (Vamshi OK'd). CUDA 12.8 build because the RTX 5060 Ti (sm_120) needs it; ~6.5 GB;
  numpy kept at 1.26.4. GPU test OK. Pins in `requirements-gpu.txt`.
- 2026-12-04: ultralytics 8.4.226 in `.venv` (Vamshi OK'd), with opencv-python 4.11
  (4.12+ needs NumPy 2). YOLO26s-P2 (random weights) runs at 28 ms per 1920 px frame
  on the GPU. Settings in `.venv/ultralytics_config` (env.sh YOLO_CONFIG_DIR),
  usage-data sync off.
- 2026-12-06: Phase 5 inputs (Vamshi): search altitude 30 m; kit dropped from a low hover
  (latch, free fall); kit 200 g; flying outside the polygon while searching is allowed,
  inside a geofence of any shape. Drop height, reload time and geofence margin not known yet:
  stored as null (TO CONFIRM); the parts that need them wait.
- 2026-12-06: YOLO weights path (Vamshi): `/home/niat/finetuned_best.pt` = final YOLO26s-P2,
  fine-tuned on public data (`/home/niat/best.pt` is an earlier one). Stored in mission.yaml
  `detector.yolo_weights`. YOLO mode stays deferred to after Phase 9.
- 2026-12-06: Drop height 5 m and reload time 120 s, provisional (Vamshi: "for now").
  Because of that, `detector.geotag_min_height_m` (Claude's proposal) lowered 5 -> 2 m: the camera
  is at 4.95 m at the drop height and alignment needs detections there.
- 2026-12-06: **YOLO mode deferred to the end of the simulation** (after Phase 9), because
  the YOLO26s-P2 model isn't finished (Vamshi). Phase 4 closes on the oracle detector; this
  replaces the spec's Phase 4 YOLO "done when" until then. Phases 5-9 use the oracle
  (with its miss/false-positive/noise settings for the failure cases).
- 2026-12-04: Test tools talk to SITL SERIAL1 (`gcs_tcp_port`), MAVROS keeps SERIAL0;
  SITL starts with `--serial0 tcp:0` (no wait).

## Changed thresholds
- 2026-12-06: `detector.geotag_min_height_m` 5 -> 2 m (proposed value; needed for the 5 m drop height)

## Values marked (proposed) that Vamshi may change
- `config/sim.yaml` mavros.stream_rate_hz = 10
- `config/tests/phase1.yaml` alt_tolerance_m = 1.0 and the timeouts
- MAVROS start delay after SITL = 3 s (`sitl_mavros.launch.py`)
- `config/drone.yaml`: battery position (centre), rest-box height 0.10 m, landing gear
  0.25 m, IMU at centre, blade cp at 0.75 R, rotor p-gain 1.0, torque limit 2 × max
  datasheet torque, joint damping 0, `MOT_SAFE_DISARM 1` (gen_params)
- `config/tests/phase2.yaml`: hover at 20 m, 10 s settle, step thresholds (0.25 m
  overshoot, ±0.25 m band, must stay in band)
- Assumption: datasheet throttle % = (PWM − 1100)/(1940 − 1100)
- `config/tests/autotune.yaml`: 20 m, throttle 1100 to land, timeouts; AUTOTUNE_AGGR 0.10
- `config/mission.yaml`: shape ranges (rectangle 1-2, strip 6-10, L arm 0.35-0.55,
  irregular 6-10 corners +-35 %), launch 20-150 m, person edge margin 0.5 m
- `config/sim.yaml` people footprints 0.35 / 0.65 / 1.14 m (checked on the render)
- `config/tests/phase3.yaml`: 25 extra seeds per shape, 15 s Gazebo load
- `config/drone.yaml` camera: mount at centre, 0.05 m below the plate, straight down;
  1920x1080 @ 30 fps provisional; HFOV datasheet-derived (re-measure)
- `config/mission.yaml` detector: perfect oracle by default, edge margin 20 px,
  geotag limits tilt 20 deg / height 5 m / pose gap 2.5 periods; drones 0.5 x grid side apart
- `config/tests/phase4.yaml`: base_rect, 4 people, hold 8 s, settle 3 s, threshold 0.3 m (spec, proposed)
- `config/mission.yaml` search: 20 % line overlap, dedupe radius 2.5 m, 5 frames to confirm;
  delivery alignment 0.3 m / 1 s settle / 20 s timeout
- `config/drone.yaml` payload: pod 1x2x3 under the plate, top 0.06 m below the plate centre;
  release = one servo per kit (SERVO9-14, 1100 closed / 1900 open); sim AUW read as *with* kits
