# Troubleshooting

Check here first when something breaks. Add every new fix (newest first in its
section). Format: symptom → cause → fix → when seen.

First moves for any problem:
1. `bash .claude/skills/rescueswarm-sim/scripts/check_env.sh`
2. `bash .claude/skills/rescueswarm-sim/scripts/cleanup.sh` (add `--yes` to stop leftovers)
3. In the failing terminal: `echo $ROS_DISTRO $GZ_VERSION $VIRTUAL_ENV`

## Python / venv

### `AttributeError: _ARRAY_API not found` or a crash importing `cv_bridge`
- **Cause:** NumPy 2 is installed in the environment, but the apt `cv_bridge`
  was compiled against NumPy 1.x. This is what broke the old `ai_node`.
- **Fix:** use the project venv, which has its own `numpy<2`:
  `source .venv/bin/activate && pip install --ignore-installed --no-deps -r requirements.txt`; check with
  `python -c "import numpy; print(numpy.__version__)"`.
- **Seen:** old setup (from the spec), before Phase 0.

### `ModuleNotFoundError: No module named 'pymavlink'`
- **Cause:** the `mavproxy.py` on PATH runs on conda's Python 3.13
  (`~/miniforge3`), so its pymavlink isn't visible to the system Python 3.10
  that ROS Humble and our venv use.
- **Fix:** `.venv/bin/pip install -r requirements.txt` (pymavlink is pinned there).
- **Seen:** 2026-12-04, Phase 0.

### pip says "Requirement already satisfied" but the package lives in `~/.local`
- **Cause:** the venv also sees the shared user folder `~/.local`, which any
  teammate can change. pip treats a copy there as good enough.
- **Fix:** `pip install --ignore-installed --no-deps <package>` puts a private
  copy in `.venv`. Check with `python -c "import numpy; print(numpy.__file__)"`.
- **Seen:** 2026-12-04, Phase 0 (numpy).

## Processes and ports

### SITL or Gazebo says the port is in use / second drone won't connect
- **Cause:** a previous run left `gz sim`, `arducopter` or MAVROS running and
  holding ports 5760/5770 or 9002/9012.
- **Fix:** `bash .claude/skills/rescueswarm-sim/scripts/cleanup.sh --yes`
- **Seen:** expected; add the real date when it first happens.

## Gazebo

### ROS gets no camera images / `parameter_bridge` sees no Gazebo topics
- **Cause:** the system `ros-humble-ros-gz` is built for Gazebo Fortress
  (`ldd /opt/ros/humble/lib/ros_gz_bridge/parameter_bridge` shows
  `libignition-transport11`). Our Gazebo is Harmonic (`gz-transport13`); the
  two can't talk. `apt install ros-humble-ros-gzharmonic` would remove 7
  system packages teammates may use.
- **Fix:** build ros_gz (humble branch) from source in `ros2_ws` with
  `GZ_VERSION=harmonic` (Phase 4). `check_env.sh` reports which one is found.
- **Seen:** 2026-12-04, Phase 0 audit.

### `sim_vehicle.py` runs the wrong ArduPilot
- **Cause:** `sim_vehicle.py` on PATH is the one in `~/ardupilot` (a dev build,
  not ours).
- **Fix:** call ours by full path:
  `third_party/ardupilot-Copter-4.7.3/Tools/autotest/sim_vehicle.py`.
- **Seen:** 2026-12-04, Phase 0.

## ArduPilot SITL

### MAVProxy prints "Arming checks disabled" after arming
- **Cause:** false alarm. Copter 4.7 replaced `ARMING_CHECK` with
  `ARMING_SKIPCHK` (0 = skip nothing = all checks on). The MAVProxy on PATH
  still looks for the old name and misreads its absence.
- **Fix:** none needed. Confirm with `param show ARMING_SKIPCHK` → `0`.
- **Seen:** 2026-12-04, Phase 1.

## MAVROS

## Build (colcon, waf)

### waf: `source not found: 'modules/littlefs/lfs.c'` (or another `modules/...` file)
- **Cause:** a fresh ArduPilot worktree has empty submodule folders; waf only
  fetches its own `modules/waf`.
- **Fix:** in the worktree, fetch what SITL needs, then build again:

      git submodule update --init --recursive --depth 1 modules/mavlink \
        modules/littlefs modules/lwip modules/DroneCAN/DSDL \
        modules/DroneCAN/pydronecan modules/DroneCAN/dronecan_dsdlc \
        modules/DroneCAN/libcanard
      /usr/bin/python3 ./waf configure --board sitl && /usr/bin/python3 ./waf copter -j16
- **Seen:** 2026-12-04, Phase 0.
