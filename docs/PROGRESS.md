# RescueSwarm sim — progress

Last updated: 2026-12-04 (session 1: skill set up, Humble chosen, old project moved; no phase started)

## Current phase
Phase 0 — Audit and fresh workspace. Status: in progress
Today's step: Phase 0 audit and workspace setup.

## Done
| Phase | Finished | Acceptance evidence | Learning note |
|---|---|---|---|
| — | | | |

Setup done 2026-12-04: spec exported to `docs/SIM_SPEC.md` (doc rev 21, Humble),
project skill `.claude/skills/rescueswarm-sim/` created, fresh repo started.

## Steps in the current phase
- [ ] 1. Audit: Ubuntu, ROS 2, Gazebo, ros_gz package, ArduPilot, ardupilot_gazebo, GPU, disk, `ros2 doctor`
- [ ] 2. Workspace skeleton: `.gitignore`, Section 4 folder tree, `CLAUDE.md`
- [ ] 3. Python venv (`--system-site-packages`, `numpy<2`)
- [ ] 4. ArduPilot stable Copter tag as a worktree in `third_party/`, SITL built
- [ ] 5. Quick test: SITL + ardupilot_gazebo, headless
- [ ] 6. Acceptance test, `docs/learning/phase-0.md`, stop for Vamshi's OK

## Open blockers
- **MAVROS not installed** for Humble (needed in Phase 1: `ros-humble-mavros`).
  Installing it needs `sudo apt install`, so ask before doing it.
- **ArduPilot checkout is a dev build** (`ArduPilot-4.6.0-beta1-8629-g9165d22419`),
  not a Copter stable tag. Phase 0 picks the tag that matches the Pixhawk 6C firmware.
- **No project venv yet** (Phase 0 creates it).
- **Disk:** 31 GB free, 93% used, after the 2026-12-04 cleanup. Stop builds below 10 GB.
- **Laptop (open question, not blocking):** Humble has no apt packages for
  Ubuntu 24.04, so SITL work on the WSL2 24.04 laptop would need a 22.04 WSL
  distro. Decide only if laptop work is wanted.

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

## Changed thresholds
- (none yet)
