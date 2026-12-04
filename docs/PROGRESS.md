# RescueSwarm sim — progress

Last updated: 2026-12-04 (session 1: skill set up, no phase started)

## Current phase
Phase 0 — Audit and fresh workspace. Status: not started
Today's step: decide the open blockers below, then start Phase 0.

## Done
| Phase | Finished | Acceptance evidence | Learning note |
|---|---|---|---|
| — | | | |

Setup done 2026-12-04: spec exported to `docs/SIM_SPEC.md` (doc rev 10),
project skill `.claude/skills/rescueswarm-sim/` created.

## Steps in the current phase
(planned at the start of Phase 0)

## Open blockers
- **OS/ROS mismatch.** Spec Section 3 says Ubuntu 24.04 + ROS 2 Jazzy. The lab PC
  runs Ubuntu 22.04.5 + ROS 2 Humble (check_env.sh, 2026-12-04). Gazebo
  Harmonic 8.15.0 is installed and fine. Jazzy can't be installed from apt on
  22.04. Vamshi decides: build on Humble (and update the spec), or move to a
  24.04 machine/partition. Must be settled before Phase 0 finishes.
- **Old setup in the project folder.** Spec says start from a new empty
  `~/rescueswarm_sim`, but this folder already holds the old setup (`scripts/`,
  `sitl/`, `runs/`, `scenarios/`, `worlds/`, `models/`, CSVs) with uncommitted
  changes. Vamshi decides: keep it here as reference beside the new tree, or
  move it to e.g. `~/rescueswarm_old` first.
- **MAVROS not installed** for the installed ROS distro (needed in Phase 1).
  Installing it needs `sudo apt install`, so ask before doing it.
- **ArduPilot checkout is a dev build** (`ArduPilot-4.6.0-beta1-8629-g9165d22419`),
  not a Copter stable tag. Phase 0 picks the tag that matches the Pixhawk 6C firmware.
- **No project venv yet** (Phase 0 creates it).
- **Disk:** 25 GB free, 94% used. Enough for now; watch it during builds.

## To confirm (SIM_SPEC Section 7) — still missing
- [ ] All-up weight per drone, with 6 kits and without (blocks Phase 2)
- [ ] Motor-to-motor diagonal and arm length (blocks Phase 2)
- [ ] Hobbywing X6-SE thrust vs throttle table, 6S, 2270 prop (blocks Phase 2)
- [ ] Battery pack mass (blocks Phase 2)
- [ ] Speed limits for this quad (blocks Phase 2)
- [ ] Camera resolution, frame rate, measured FOV, mount position (Phase 4)
- [ ] Path to YOLO26s-P2 weights on the lab PC (Phase 4)
- [ ] Search altitude and delivery height (Phase 5)
- [ ] Kit mass, release/lowering method, timing (Phase 5)
- [ ] Reload procedure and reload time (Phase 5)
- [ ] May drones fly outside the polygon while searching? (Phase 5)
- [ ] Minimum separation between drones (Phase 6)
- [ ] Venue location (sim origin) and expected wind (Phases 3, 7)
- [ ] Sample KML areas, if any (Phase 3)

## Decisions made
- (none yet)

## Changed thresholds
- (none yet)
