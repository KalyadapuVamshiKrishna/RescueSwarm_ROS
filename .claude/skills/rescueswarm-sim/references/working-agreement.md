# Working agreement (SIM_SPEC.md Section 1, plus Section 3 machine constraints)

The full text is in `docs/SIM_SPEC.md`. This is the checklist version. If the
spec and this file disagree, the spec wins; fix this file.

## Rules

| Rule | What it means in practice |
|---|---|
| Teach while building | ≤10-line "what and why" before each phase; `docs/learning/phase-N.md` after it. |
| One phase at a time | Stop at the acceptance test, show evidence, wait for Vamshi's OK. |
| One source of truth | Every physical and mission number lives in `config/drone.yaml` or `config/mission.yaml`. Models, params, worlds and nodes are generated from them or read them. No magic numbers in code. |
| Never invent a number | A *To confirm* value: ask Vamshi, don't guess. A derived value: formula + inputs in a code comment and in the learning note. The old 8 kg / 850 mm / MN5008 / Tattu model is obsolete; never reuse its numbers. |
| Shared lab PC | No `sudo apt upgrade`. No global `pip install`. Change nothing outside `~/rescueswarm_sim` without asking. `~/ardupilot` stays as it is (dev build; we use a worktree in `third_party/`). `~/ardupilot_gazebo` is reused, not modified. `sudo apt install` is run by Vamshi. `~/rescueswarm_old` (the old setup) is read-only reference. Never touch teammates' folders, envs or processes (Isaac Sim, LeRobot, humanoid). |
| Disk | Report sizes and `df -h` before large builds. **Stop any build or batch if free space drops below 10 GB (proposed).** Logs, rosbags, generated models and weights are gitignored. Rosbag recording off by default. Keep a cleanup command for `results/`. |
| Python | Project venv `~/rescueswarm_sim/.venv`, created with `--system-site-packages`, `numpy<2` pinned (apt `cv_bridge` is built against NumPy 1.x; this crashed the old `ai_node`). |
| Git | Commit at the end of each step: what changed and why. |
| Headless first | Every run works with `gz sim -s` (no GUI) and with the GUI. |
| Explain failures | Plain-words cause first, then the fix. |
| Sim/real boundary | Drone and GCS code use only what real flight has: MAVLink, own camera, GCS messages. Only sim tools and the judge read Gazebo ground truth. `rs_gcs` sends only what fits on a telemetry radio: never images, never ground truth. |

## Boundary quick test

Ask: "Would this exist on the Jetson or GCS laptop in a real flight?"

- Drone position from `/droneN/mavros/...`: yes, allowed.
- Person position from the Gazebo world or `/world/.../pose/info`: no. Only
  `rs_sim_tools` (judge, kit spawner, metrics) and the oracle detector may use it.
- The oracle detector reads ground truth, but it plays the role of a camera +
  YOLO. It outputs only what a real detector would (detections with noise) on
  `/droneN/detections`.

## Laptop vs lab PC

Vamshi's laptop (Windows 11, WSL2 Ubuntu 24.04) has no GPU rendering. SITL-only
work and camera-off runs are fine there. Humble has no apt packages for 24.04,
so ROS work on the laptop needs a 22.04 WSL distro (open question in PROGRESS.md). All code targets Humble: no Jazzy-only features. Anything with a camera runs on the lab PC.
