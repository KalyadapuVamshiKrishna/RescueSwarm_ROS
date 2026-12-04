# Phase 0 — Audit and fresh workspace

Finished 2026-12-04. Acceptance test passed; waiting for Vamshi's OK.

## What we built

- **A version record** of every tool the sim stands on (table below), so a
  later breakage can be compared against a known-good state.
- **The project skeleton** from SIM_SPEC Section 4: `config/`, `tools/`,
  `generated/`, `ros2_ws/src/rs_*`, `runner/`, `results/`, `docs/`, a
  `.gitignore` and the one-line `CLAUDE.md`.
- **A project Python environment**, `.venv/`, with its own `numpy<2` and `pymavlink`.
- **Our own ArduPilot**, Copter-4.7.3, in `third_party/ardupilot-Copter-4.7.3`,
  built for SITL.
- **`tools/check_sitl_gazebo.py`**, a quick test that flies a stock iris in
  headless Gazebo with our SITL and cleans up after itself.

## Versions (2026-12-04)

| Component | Version | Note |
|---|---|---|
| OS | Ubuntu 22.04.5 LTS, kernel 6.8.0-149 | |
| ROS 2 | Humble (`ros-humble-desktop` 0.10.0, Sept 2026 build) | `/opt/ros/humble` |
| Gazebo | Gazebo Sim 8.15.0 (Harmonic, `gz-harmonic` 1.0.0) | `GZ_VERSION=harmonic` in `~/.bashrc` |
| ArduPilot (ours) | **Copter-4.7.3** (`d9c5097c3d`), git worktree of `~/ardupilot` | SITL built with half of the 32 cores in 37 s |
| ArduPilot (`~/ardupilot`) | dev build `ArduPilot-4.6.0-beta1-8629-g9165d22419` | not ours, left untouched |
| ardupilot_gazebo | `main` @ `082a0fe` (2026-04-03), plugin built | has someone's local edits; we use only its plugin |
| ros_gz (system) | `ros-humble-ros-gz` 0.244.26 | built for Gazebo **Fortress**, so it can't talk to Harmonic (see below) |
| MAVROS | not installed (candidate `ros-humble-mavros` 2.17.0) | needed in Phase 1; Vamshi installs it |
| Python | system 3.10.12; venv `numpy` 1.26.4, `pymavlink` 2.4.50 | |
| GPU | RTX 5060 Ti 16 GB, driver 580.196.07 | shared |
| Free disk | 30 GB (93% used) after the cleanup | stop builds below 10 GB |

## New concepts, in plain words

### SITL (Software In The Loop)
The real ArduPilot flight code, compiled to run on the PC instead of on the
Pixhawk. It doesn't know it isn't flying: it reads "sensor" values and
outputs motor commands. In our system, `third_party/ardupilot-Copter-4.7.3/build/sitl/bin/arducopter`
is the same Copter 4.7.3 code that will be flashed on the Pixhawk 6C.

### Gazebo and the JSON link
Gazebo is the physics world: gravity, motors pushing the frame, the camera
picture. The ArduPilot plugin inside the drone model and SITL swap two
messages hundreds of times a second over UDP port 9002 (drone1):
SITL → Gazebo: "motor speeds are these"; Gazebo → SITL: "the drone is now
here, tilted like this, accelerating like that" (as JSON text). That loop is
what flew the quick test.

### Headless (`gz sim -s`)
`-s` runs only the Gazebo server: physics, no window. Batch runs need this
because there may be no screen. `--headless-rendering` still lets cameras
render using the GPU without a display.

### Git worktree
One git repository can have several folders checked out at different
versions. `~/ardupilot` stays on its dev build for whoever uses it, and
`third_party/ardupilot-Copter-4.7.3` is a second checkout of the same repo at
the stable tag. They share history, so it costs less disk than a new clone.

### Submodules
ArduPilot borrows code from other repos (MAVLink, DroneCAN, littlefs ...),
pinned at exact versions. A fresh checkout has empty folders for them until
`git submodule update --init` downloads them. We only fetched the 7 that SITL
needs, not the ones for real flight controllers (ChibiOS etc.).

### venv with `--system-site-packages`
A private Python package folder for this project. "System site packages"
means it can still see ROS's Python packages (`rclpy`, `cv_bridge`) that apt
installed. Our own copy of `numpy` 1.26.4 sits inside it, so a teammate
upgrading the shared `~/.local` numpy to 2.x can't break our camera code.

### MAVLink and pymavlink
MAVLink is the message language ArduPilot speaks (heartbeat, arm, take off,
position ...). `pymavlink` lets a Python script speak it. The quick test used
it on `tcp:127.0.0.1:5760` (drone1's SITL port from spec Section 4). In Phase 1,
MAVROS will translate the same messages into ROS topics.

### Pre-arm checks
Before arming, ArduPilot checks its sensors, EKF, GPS and settings. In the
log you can watch it happen: barometer calibrated, EKF3 tilt and yaw aligned,
GPS detected, then "EKF3 origin set" (the EKF now knows where on Earth it
is). Only after that does the pre-arm bit turn healthy and arming is allowed.

## How to run it

    cd ~/rescueswarm_sim
    source /opt/ros/humble/setup.bash
    source .venv/bin/activate
    bash .claude/skills/rescueswarm-sim/scripts/check_env.sh   # health check
    python tools/check_sitl_gazebo.py                          # about 1 minute

Rebuild SITL after changing the ArduPilot version:

    cd third_party/ardupilot-Copter-4.7.3
    /usr/bin/python3 ./waf configure --board sitl
    /usr/bin/python3 ./waf copter -j16

## How to tell it works (acceptance test)

| Criterion (spec) | Measured | Pass |
|---|---|---|
| `phase-0.md` lists versions, ArduPilot tag, free disk | table above | yes |
| `ros2 doctor` clean | "All 5 checks passed" | yes |
| `gz sim --version` prints 8.x | `Gazebo Sim, version 8.15.0` | yes |
| ArduPilot + ardupilot_gazebo pass a quick test | `check_sitl_gazebo.py`: heartbeat, pre-arm OK, climbed 2.72 m of 3 m, landed, disarmed, nothing left running | yes |

Report: `results/phase0/sitl_gazebo_20261204_151113/report.txt` (plus
`gz_sim.log`, `sitl.log` and the SITL logs in `sitl/`).

About `ros2 doctor`'s 84 "UserWarning" lines: they only say that newer
versions of installed ROS packages exist. Getting them means `apt upgrade`,
which the working agreement forbids on this shared PC. They don't affect us.

## What went wrong and why

1. **SITL build: `source not found: 'modules/littlefs/lfs.c'`.**
   Cause: a new worktree starts with empty submodule folders, and ArduPilot's
   build tool only fetches `waf` by itself. Fix: download the submodules SITL
   needs (command in TROUBLESHOOTING.md).
2. **The system ROS↔Gazebo bridge is built for Gazebo Fortress.**
   `ros-humble-ros-gz` from packages.ros.org links `libignition-transport11`
   (Fortress); Harmonic uses `gz-transport13`. They can't exchange messages.
   The Harmonic package `ros-humble-ros-gzharmonic` would *remove* 7 installed
   packages that teammates may use, so we build ros_gz from source inside our
   own `ros2_ws` in Phase 4 instead (decided 2026-12-04).
3. **`pymavlink` was missing.** The `mavproxy.py` on PATH runs on conda's
   Python 3.13, so its pymavlink is invisible to the system Python 3.10.
   We installed pymavlink into `.venv`.
