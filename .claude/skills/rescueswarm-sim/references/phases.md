# Build plan: phases 0–9 (SIM_SPEC.md Section 5)

Ten phases, in order, none skipped. Each ends with an acceptance test that Vamshi
runs. "(proposed)" thresholds are starting values Vamshi may change;
if so, write the new value in PROGRESS.md and the learning note.

| # | Phase | Builds | Needs before start |
|---|---|---|---|
| 0 | Audit and fresh workspace | versions check, repo, `.gitignore`, venv, empty Section 4 tree | nothing |
| 1 | ArduPilot SITL alone | fly SITL from MAVProxy, MAVROS link, minimal arm/takeoff/land node | Phase 0 |
| 2 | Vehicle model from config | `tools/gen_model.py`, `tools/gen_params.py` | **Section 7 items 1–5** filled (AUW, diagonal/arm, thrust table, battery mass, speed limits) |
| 3 | World generator | `tools/gen_world.py`, area KML, scenario seed | venue origin; sample KMLs if any |
| 4 | Camera and detection | camera on model, `rs_detector` oracle + YOLO modes, geotagging | camera res/FPS/FOV/mount; YOLO weights path |
| 5 | One drone, full mission | `rs_drone`: search, dedupe, deliveries, kit model, judge, reload | search alt, delivery height, kit mass/release, reload procedure+time, fly-outside-polygon rule |
| 6 | Two drones + GCS | 2× SITL, namespaced stacks, `rs_gcs` split/merge/allocate/failover/operator cmds | minimum separation |
| 7 | Faults and realism | fault injector (wind, GPS, RTK-float stand-in, compass, battery, drone loss, link loss, detector errors) | venue wind |
| 8 | Runner, metrics, panel | `runner/run_scenario.py`, `runner/batch.py`, `runner/panel/` | — |
| 9 | Handover | README + 3 guides (add scenario, change drone, troubleshooting) | — |

## Acceptance tests ("Done when")

- **P0**: `docs/learning/phase-0.md` lists every version, the ArduPilot tag and
  free disk. `ros2 doctor` clean. `gz sim --version` prints 8.x.
- **P1**: the node does takeoff + landing **3 times in a row** with no manual
  input; ArduPilot logs saved in `results/`. Also teach: flight modes, pre-arm
  checks, EKF origin, GUIDED, what MAVROS translates; demo GPS-off mid-hover
  (find the param with `param show SIM_GPS*`) and explain EKF/failsafe reaction.
- **P2**: sim hover throttle within **5 percentage points** of datasheet-predicted
  hover throttle (proposed). Hover **60 s, <1 m drift**, no wind (proposed).
  **5 m step** settles without oscillation; plot saved. Mass = measured AUW;
  inertia from boxes/cylinders with formulas in the note; motor constants
  scaled to match the Hobbywing static thrust curve; iris model is a
  structural template only.
- **P3**: same seed → identical world. Area **10 ha ±1%**. All 10 people inside
  the polygon, 12×12 ft launch grid outside. Top-down image saved. Shapes:
  rectangle, long strip, L-shape, irregular.
- **P4**: oracle mode, zero noise, 30 m: geotag error **<0.3 m** (proposed).
  YOLO mode runs without the NumPy crash and reports recall/precision vs
  ground truth on a scripted pass.
- **P5**: no-fault scenario: all 10 people get a kit **within 1 m**; reload
  happens with no operator input; mission time logged.
- **P6**: all 10 served in two-drone runs; minimum separation never broken;
  abort and recall work mid-mission.
- **P7**: every fault has a scenario + written expected behaviour; every run
  passes or ends in a clear failure report. Note that sim GNSS is not true
  RTK: the RTK Fixed gate is an injector flag plus position noise.
- **P8**: Vamshi runs a **20-scenario batch from the panel** and reads the
  summary without help. Runner exits with no leftover gz/SITL processes.
- **P9**: a teammate who wasn't present runs a scenario from the README alone.

## Evidence to show at the end of a phase

The command(s) run, the key output lines, the numbers against each threshold
(a small table: metric | target | measured | pass?), and paths to logs,
plots or screenshots under `results/`.
