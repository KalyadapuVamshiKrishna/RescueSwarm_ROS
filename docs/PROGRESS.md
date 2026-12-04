# RescueSwarm sim — progress

Last updated: 2026-12-04 (Phase 2 OK'd + sim tuning; Phase 3 done, awaiting OK)

## Current phase
Phase 3 — World generator. Status: done, acceptance PASS — **waiting for Vamshi's OK**
Today's step: 5 — learning note written; next is Phase 4 (camera and detection) after OK.

## Done
| Phase | Finished | Acceptance evidence | Learning note |
|---|---|---|---|
| 0 | 2026-12-04 (OK'd by Vamshi) | ros2 doctor 5/5; gz 8.15.0; quick test PASS (`results/phase0/sitl_gazebo_20261204_151113/`) | [phase-0.md](learning/phase-0.md) |
| 1 | 2026-12-04 (OK'd by Vamshi) | 3/3 cycles, 0 dropouts, logs saved (`results/phase1/acceptance_20261204_160459/`); MAVProxy flight; GPS-loss demo | [phase-1.md](learning/phase-1.md) |
| 2 | 2026-12-04 (OK'd by Vamshi, then tuned in sim) | hover throttle 47.7 % vs 47.6 %; 60 s drift < 1.1 cm; 5 m step after tuning: overshoot 0.154 m, undershoot 0.202 m (`results/phase2/acceptance_20261204_175048/`, tune `results/tuning/autotune_20261204_174228/`) | [phase-2.md](learning/phase-2.md) |
| 3 | 2026-12-04 (awaiting OK) | 104 worlds: identical per seed, 10.000 ha, 1040/1040 people inside, grid outside 23.7-149.0 m, KML 0.7 mm; base worlds load in Gazebo (`results/phase3/acceptance_20261204_175410/`); people render (`results/phase3/people_render_20261204_175014/`) | [phase-3.md](learning/phase-3.md) |

Setup done 2026-12-04: spec exported to `docs/SIM_SPEC.md` (doc rev 21, Humble),
project skill `.claude/skills/rescueswarm-sim/` created, fresh repo started.

## Steps in the current phase
Phase 3 (Phase 2 steps 1-8 done; sim tuning A-C done 2026-12-04):
1. [x] `config/mission.yaml`, people models (Fuel) + `tools/fetch_assets.sh`
2. [x] `tools/geo.py`, `tools/gen_world.py`, four base scenarios
3. [x] `tools/render_people.py` (models render; Rescue Randy laid down; footprints)
4. [x] `tools/phase3_acceptance.py` PASS (104 worlds)
5. [x] Learning note, PROGRESS, stop for OK

## Open blockers
- **Two orphaned MAVROS processes** (PIDs 128007/128008 and 129893/129894, `ros2 launch
  mavros ... results/phase1/bisect_*`) were started by mistake on 2026-12-04 (see
  phase-2.md, "What went wrong" 1). Stopping them was not permitted in auto mode:
  Vamshi, run `bash .claude/skills/rescueswarm-sim/scripts/cleanup.sh --yes` or allow it.
- **Sim airframe is more agile than a real 22" drone** (AutoTune ACC_*_MAX 4-18x the
  docs' values): the sim motors have no spin-up lag. AutoTune gains are kept sim-only.
  Consider a motor time constant in drone.yaml once a real value is known (To confirm).
- **Diagonal vs prop size (re-measure):** 471.127 mm motor-to-motor (Vamshi) puts
  adjacent motors 333 mm apart, but 22" props are 559 mm wide → they would overlap
  by ~226 mm. Props clear only from a ~790 mm diagonal (older notes: 1000 mm).
  Sim uses 471.127 mm as given; Gazebo does not model prop interference.
- **Pixhawk firmware:** flash both Pixhawk 6Cs with ArduCopter **4.7.3** so the
  aircraft runs the same code as the sim (check in Mission Planner/QGC).
- **Spec doc to update (Vamshi):** Section 3 still says `ros-humble-ros-gzharmonic`;
  the decision below replaces it with a source build in `ros2_ws`.
- **Disk:** 30 GB free, 93% used, after Phase 0. Stop builds below 10 GB.
- **Laptop (open question, not blocking):** Humble has no apt packages for
  Ubuntu 24.04, so SITL work on the WSL2 24.04 laptop would need a 22.04 WSL
  distro. Decide only if laptop work is wanted.

## To confirm (SIM_SPEC Section 7) — still missing
- [ ] All-up weight per drone, with 6 kits and without — sim uses 8.8 kg provisional (motor limit) until weighed
- [ ] Arm length; re-check the 471.127 mm diagonal against the 22" props (see blockers)
- [x] Hobbywing X6-SE thrust table — 280KV + MFP 22x7.0 at 23 V, `config/datasheets/` (2026-12-04)
- [x] Battery pack mass — 1.5 kg (Vamshi 2026-12-04); pack dimensions and position still unknown
- [ ] Speed limits for this quad — ArduPilot 4.7.3 defaults for now (Vamshi 2026-12-04)
- [ ] Battery failsafe voltages and voltage-compensation range for the 6S Li-ion pack
- [ ] Camera resolution, frame rate, measured FOV, mount position (Phase 4)
- [ ] Path to YOLO26s-P2 weights on the lab PC (Phase 4)
- [ ] Search altitude and delivery height (Phase 5)
- [ ] Kit mass, release/lowering method, timing (Phase 5)
- [ ] Reload procedure and reload time (Phase 5)
- [ ] May drones fly outside the polygon while searching? (Phase 5)
- [ ] Minimum separation between drones (Phase 6)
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
  Pushing needs Vamshi's key passphrase, so Vamshi runs `git push`; Claude
  commits locally and doesn't push.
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
- 2026-12-04: Test tools talk to SITL SERIAL1 (`gcs_tcp_port`), MAVROS keeps SERIAL0;
  SITL starts with `--serial0 tcp:0` (no wait).

## Changed thresholds
- (none yet)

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
