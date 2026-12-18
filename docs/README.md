# RescueSwarm documentation index

One chapter per build phase (SIM_SPEC Section 5). Each phase ends in an
acceptance test that Vamshi runs and OKs before the next one starts.
Status as in [PROGRESS.md](PROGRESS.md) on 2026-12-18.

**Start here:** [USER_MANUAL.md](USER_MANUAL.md) — how to run everything (setup,
recipes, tool reference, config, common problems).

| Phase | Title | Status |
|---|---|---|
| 0 | Audit and fresh workspace | done, OK'd 2026-12-04 |
| 1 | ArduPilot SITL alone | done, OK'd 2026-12-04 |
| 2 | Vehicle model from config | done, OK'd 2026-12-04 (then tuned in sim) |
| 3 | World generator | done, OK'd 2026-12-04 |
| 4 | Camera and detection | done, OK'd 2026-12-06 (YOLO mode deferred) |
| 5 | One drone, full mission | **in progress** (started 2026-12-06) |
| 6 | Two drones and the GCS | not started |
| 7 | Faults and realism | not started |
| 8 | Runner, metrics, control panel | not started |
| 9 | Handover | not started |

---

## Phase 0 — Audit and fresh workspace
- **Status:** done, OK'd by Vamshi 2026-12-04.
- **Goal:** record every installed version and set up a clean project folder.
- **Steps (summary):** version audit (Ubuntu 22.04, ROS 2 Humble, Gazebo 8.15),
  project skeleton and git repo, `.venv` with `numpy<2`, our own ArduPilot
  Copter-4.7.3 worktree built for SITL, `check_sitl_gazebo.py` quick test.
- **Learning note:** [learning/phase-0.md](learning/phase-0.md)
- **Evidence:** `results/phase0/sitl_gazebo_20261204_151113/`

## Phase 1 — ArduPilot SITL alone (no Gazebo)
- **Status:** done, OK'd by Vamshi 2026-12-04.
- **Goal:** fly the real autopilot code on the PC, by hand and from a ROS 2 node through MAVROS.
- **Steps (summary):** MAVProxy flight (arm, 20 m, GUIDED point, RTL), MAVROS
  connected (16-plugin list fixes link drops), `takeoff_land` node 3 cycles in a
  row, GPS-off fault demo.
- **Learning note:** [learning/phase-1.md](learning/phase-1.md)
- **Evidence:** `results/phase1/acceptance_20261204_160459/`, `results/phase1/mavproxy_20261204_151815/`, `results/phase1/gps_fault_20261204_160930/`

## Phase 2 — Vehicle model generated from config
- **Status:** done, OK'd by Vamshi 2026-12-04, then tuned in sim.
- **Goal:** make the Gazebo drone and ArduPilot params from `drone.yaml` so they match the Hobbywing datasheet.
- **Steps (summary):** `drone.yaml` + datasheet table, `drone_model.py` (derived
  numbers), `gen_model.py`, `gen_params.py`, `sim_gazebo.py`, acceptance test;
  then ArduPilot's starting values for 22" props and AutoTune in sim
  (`autotune_sim.py`, gains sim-only).
- **Learning note:** [learning/phase-2.md](learning/phase-2.md)
- **Evidence:** `results/phase2/acceptance_20261204_175048/` (hover 47.7 % vs 47.6 %, step overshoot 0.154 m), tune `results/tuning/autotune_20261204_174228/`; regression with kits `results/phase2/acceptance_20261206_174713/`

## Phase 3 — World generator
- **Status:** done, OK'd by Vamshi 2026-12-04.
- **Goal:** build a 10 ha search world (4 shapes) with launch grid and 10 people from a scenario YAML and a seed.
- **Steps (summary):** `mission.yaml`, Fuel person models (`fetch_assets.sh`),
  `geo.py` + `gen_world.py`, four base scenarios, acceptance on 104 worlds, people render check.
- **Learning note:** [learning/phase-3.md](learning/phase-3.md)
- **Evidence:** `results/phase3/acceptance_20261204_175410/`, `results/phase3/people_render_20261204_175014/`

## Phase 4 — Camera and detection
- **Status:** done, OK'd by Vamshi 2026-12-06. YOLO mode deferred to after Phase 9 (model not finished); the oracle detector is used until then.
- **Goal:** downward camera on the drone, a detector, and pixel → lat/lon geotagging.
- **Steps (summary):** camera from `drone.yaml`, ros_gz bridge built for
  Harmonic, drone on the launch grid, one lat/lon formula for the whole sim,
  `rs_interfaces` messages, `rs_detector` oracle mode + geotagging,
  `sim_drone.launch.py`, acceptance test.
- **Learning note:** [learning/phase-4.md](learning/phase-4.md)
- **Evidence:** `results/phase4/acceptance_20261204_184858/` (geotag error max 14.7-19.5 cm over 3 runs, < 0.3 m)

## Phase 5 — One drone, full mission
- **Status:** closed 2026-12-17 (geofence deferred, 10 m drop untested).
- **Goal:** one drone searches, finds all 10 people, drops a kit within 1 m of each, reloads by itself and lands.
- **Steps:**
  1. [x] Phase 5 inputs in `config/mission.yaml` (`search`, `delivery`, `kit`, `reload`, `geofence`)
  2. [x] Search planner `rs_drone/coverage.py`: 100 % coverage on 104 areas
  3. [x] Dedupe `rs_drone/targets.py` (one target per person)
  4. [x] Kits on the drone model, servo-triggered release, reload on the grid (`rs_sim_tools kit_manager`)
  5. [x] Delivery judge (`rs_sim_tools judge`)
  6. [x] `rs_drone` mission node, search part: PASS (10/10 found, 0 false) — `results/phase5/search_20261206_173623/`
  7. [x] Deliveries: 10/10 within 1 m (max 0.815 m) with lying people aimed at the torso — `results/phase5/acceptance_20261217_001847/`
  8. [x] Reload: out of kits → home, land, 120 s, relaunch, no operator input
  9. [-] Geofence upload: deferred (no margin decided)
  10. [x] Acceptance + learning note
- **Also built:** live web dashboard and Gazebo GUI option for watching a run (USER_MANUAL Section 2.1).
- **Learning note:** [learning/phase-5.md](learning/phase-5.md)
- **Evidence:** `results/phase5/acceptance_20261217_001847/` (10/10 served, mission 1352 s sim time)

## Phase 6 — Two drones and the GCS coordinator
- **Status:** in progress (started 2026-12-17). Proposed values (Vamshi: "use your suggestions"): separation 10 m with staggered altitudes, drones at opposite grid corners, area split into two equal-area halves.
- **Steps:**
  1. [x] drone2 in the sim: two SITL + two models in one world, opposite corners of the grid (2.51 m apart), each linked to its own Gazebo port (`tools/sim_gazebo.py --drone drone1 --drone drone2`)
  2. [x] New messages in `rs_interfaces`: Assignment, DeliveryTarget, OperatorCmd, TargetReport, DeliveryReport
  3. [x] `rs_drone mission -p gcs:=true` takes its area, altitude and targets from the GCS and obeys abort / recall (unit tests; not flown yet, the GCS comes in step 4)
  4. [x] rs_gcs: pure logic (`split.py`, `merge.py`, `allocate.py`, `coordinator.py`, 83 tests in the GCS package) + ROS node + two-drone launch (`sim_swarm.launch.py`). First two-drone run (`results/phase6/acceptance_20261217_011408/`): 10/10 served, max error 0.572 m, mission 583 s; only the separation check fails (2.51 m at takeoff), as expected before step 6
  4b. [x] GCS web page (`ros2 launch rs_bringup gcs.launch.py`, http://127.0.0.1:8780/): load KML, START / ABORT / RECALL, map, status, live video, events. Checked against a live sim: 21/21 (`results/phase6/webcheck_20261217_013301/`)
  5. [ ] Drone-loss handling
  6. [x] Keeping apart: one drone at a time on the launch pad, 15 m altitude layers, no two deliveries within 20 m, distance monitor. Two-drone run PASS 7/7, closest 37.5 m (was 2.51 m), 10/10 served, mission 720 s (`results/phase6/acceptance_20261218_080717/`)
  6b. [x] GCS as a product: coordinator and console for N drones (N-way equal split, one layer per drone, altitude ceiling), new operator console (fleet list, map / video wall, selected-drone panel, alerts, people table); demo mode `tools/gcs_demo.py`
  7. [ ] Acceptance + learning note; stop for OK
- **Goal:** two drones in one world; the GCS splits the area, merges detections, shares out deliveries, handles reloads and a lost drone; start / abort / recall.
- **Learning note:** not written yet.

## Phase 7 — Faults and realism
- **Status:** not started.
- **Goal:** fault injector (wind, GPS glitch/loss, RTK Float stand-in, compass, battery, drone loss, link loss, detector errors), one scenario and expected behaviour per fault.
- **Learning note:** not written yet.

## Phase 8 — Scenario runner, metrics and control panel
- **Status:** not started.
- **Goal:** `run_scenario.py` (one clean headless run → `metrics.json`), `batch.py` (many runs → one table), local web panel to pick runs and compare them.
- **Learning note:** not written yet.

## Phase 9 — Handover
- **Status:** not started.
- **Goal:** README and guides good enough that a teammate who wasn't there can run a scenario alone.
- **Learning note:** not written yet.

---

## Other documents
- [USER_MANUAL.md](USER_MANUAL.md) — operator's manual (setup, recipes, tool and config reference)
- [TROUBLESHOOTING.md](TROUBLESHOOTING.md) — every error met so far, with cause and fix
- [PROGRESS.md](PROGRESS.md) — current phase, steps, blockers, values to confirm, decisions
- [SAFETY.md](SAFETY.md) — failsafe table: who acts (ArduPilot, rs_drone, GCS), action and height for each failure; open risks
- [REVIEW_2026-12-18.md](REVIEW_2026-12-18.md) — critical review of Phases 0-6 against the mission rules: safety gaps, weak evidence, time budget, fix plan
- [SIM_SPEC.md](SIM_SPEC.md) — the build spec (master plan, rules, scenarios, metrics)
- [learning/](learning/) — one note per finished phase
