# Troubleshooting

Check here first when something breaks. Add every new fix (newest first in its
section). Format: symptom → cause → fix → when seen.

First moves for any problem:
1. `bash .claude/skills/rescueswarm-sim/scripts/check_env.sh`
2. `bash .claude/skills/rescueswarm-sim/scripts/cleanup.sh` (add `--yes` to stop leftovers)
3. In the failing terminal: `echo $ROS_DISTRO $GZ_VERSION $VIRTUAL_ENV`

## Python / venv

### `TypeError: Descriptors cannot be created directly` importing `gz.msgs10` / `gz.transport13`
- **Cause:** a venv made with `--system-site-packages` also reads `~/.local`
  (the shared account's pip --user folder). It had protobuf 4.25, but the apt
  Gazebo Python bindings were generated for protobuf 3.x. The same leak meant our
  tools had quietly used `~/.local` matplotlib, yaml and cv2.
- **Fix:** `env.sh` sets `PYTHONNOUSERSITE=1`: project Python = `.venv` + apt
  packages only. Check: `python -c "import google.protobuf as p; print(p.__file__)"`
  must show `/usr/lib/python3/dist-packages`.
- **Seen:** 2026-12-04, Phase 4.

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

### A script runs some other file of ours when it imports a standard module
- **Cause:** Python looks in the script's own folder before the standard
  library. A file there named like a standard module (`bisect.py`, `random.py`,
  `json.py` ...) is imported instead, e.g. when numpy imports `bisect`.
- **Fix:** never name a script after a standard module; run throwaway scripts
  with `python -I` (leaves the script's folder out of the search path).
- **Seen:** 2026-12-04, Phase 2 (an old MAVROS-bisect script ran instead of the probe).

### "Arm: Throttle (RC3) is not neutral" when a tool sends RC override
- **Cause:** the override holds the throttle stick at mid (1500); ArduPilot only
  arms with the throttle low.
- **Fix:** throttle at RC3_MIN (1000) until airborne in GUIDED, centre it just
  before AltHold/AutoTune (`tools/autotune_sim.py`).
- **Seen:** 2026-12-04, sim tuning.

### AutoTune hovers forever after "AutoTune: Rate D Gain Determination Failed"
- **Cause:** a multicopter AutoTune that gives up goes quiet; it never sends
  "AutoTune: Failed". The vehicle's response bounced back more than
  AUTOTUNE_AGGR allows even at minimum D.
- **Fix:** treat "...Determination Failed" as the end; look at the ATUN log
  (Min/Max per twitch); raise AUTOTUNE_AGGR within 0.05-0.10 if the bounce is
  just above the limit.
- **Seen:** 2026-12-04, sim tuning (bounce 7-8 % vs 7.5 %).

## Processes and ports

### Ctrl-C / `kill -INT` doesn't stop a launch that a script started in the background
- **Cause:** Linux makes background jobs of a non-interactive shell ignore
  SIGINT (check: `grep SigIgn /proc/<pid>/status`, bit 0x2 set).
- **Fix:** stop it with `kill -TERM <pid>`, or start it in its own session
  (`setsid`, or `start_new_session=True` in Python). In your own terminal,
  Ctrl-C works as usual.
- **Seen:** 2026-12-04, Phase 1.

### SITL opens in an `xterm` window and survives shutdown
- **Cause:** `sim_vehicle.py` runs SITL in an xterm whenever a display exists.
- **Fix:** for automated runs, start `build/sitl/bin/arducopter` directly
  (`rs_bringup/sitl_mavros.launch.py` does). Keep sim_vehicle.py for hand flying.
- **Seen:** 2026-12-04, Phase 1.

### SITL or Gazebo says the port is in use / second drone won't connect
- **Cause:** a previous run left `gz sim`, `arducopter` or MAVROS running and
  holding ports 5760/5770 or 9002/9012.
- **Fix:** `bash .claude/skills/rescueswarm-sim/scripts/cleanup.sh --yes`
- **Seen:** expected; add the real date when it first happens.

## Gazebo

### A camera sensor with `<save enabled="true">` writes no images (headless)
- **Cause:** Gazebo only renders a camera while something subscribes to its
  image topic.
- **Fix:** subscribe, e.g. `gz topic -e -n 1 -t /world/<w>/model/<m>/link/<l>/sensor/<s>/image`
  (`tools/render_people.py` does this).
- **Seen:** 2026-12-04, Phase 3.

### `setsid cmd &` then `kill -- -$!` misses the process
- **Cause:** from an interactive/background job, setsid forks; `$!` is the
  setsid parent, which exits at once, so the real process keeps running.
- **Fix:** start long-running processes from Python with
  `subprocess.Popen(..., start_new_session=True)` and `os.killpg(p.pid, ...)`;
  never `pkill -f` with a pattern that also appears in your own command line.
- **Seen:** 2026-12-04, Phase 3.

### ROS gets no camera images / `parameter_bridge` sees no Gazebo topics
- **Cause:** the system `ros-humble-ros-gz` is built for Gazebo Fortress
  (`ldd /opt/ros/humble/lib/ros_gz_bridge/parameter_bridge` shows
  `libignition-transport11`). Our Gazebo is Harmonic (`gz-transport13`); the
  two can't talk. `apt install ros-humble-ros-gzharmonic` would remove 7
  system packages teammates may use.
- **Fix:** build ros_gz from source (tag 0.244.26, see the marine_acoustic_msgs entry) in `third_party/ros_gz_ws` with
  `GZ_VERSION=harmonic` (Phase 4). `check_env.sh` reports which one is found.
- **Seen:** 2026-12-04, Phase 0 audit.

### `sim_vehicle.py` runs the wrong ArduPilot
- **Cause:** `sim_vehicle.py` on PATH is the one in `~/ardupilot` (a dev build,
  not ours).
- **Fix:** call ours by full path:
  `third_party/ardupilot-Copter-4.7.3/Tools/autotest/sim_vehicle.py`.
- **Seen:** 2026-12-04, Phase 0.

## ArduPilot SITL

### SITL's GPS lat/lon is off by 0.34 % of the distance from the world origin
- **Cause:** SITL makes the GPS position as `--home` + the metres Gazebo reports,
  using ArduPilot's spherical-Earth formula (R = 6 378 100 m,
  `Location::offset_latlng`), not WGS84. Our world/KML used WGS84: 0.49 m off at
  144 m north.
- **Fix:** `tools/geo.py` uses ArduPilot's formula, so the KML, truth and judge
  agree with the simulated GPS (now 9 mm). `--home` must be the world origin
  (mission.yaml), not the spawn point.
- **Seen:** 2026-12-04, Phase 4.

### `MAV_CMD_DO_CHANGE_SPEED` has no effect in GUIDED with position targets
- **Cause:** Copter 4.7 flies `SET_POSITION_TARGET_LOCAL_NED` targets at
  `WPNAV_SPD` (10 m/s default); the change-speed command was ignored (drone flew 9 m/s).
- **Fix:** not needed for Phase 4 (the test flies at the default). For Phase 5,
  set `WPNAV_SPD` from drone.yaml, or send velocity setpoints.
- **Seen:** 2026-12-04, Phase 4.

### Drone falls over after LAND
- **Cause:** LAND lands straight down where the drone is. The test's last hover
  was over a standing person, so it landed on the person's head and tipped over
  (camera 0.11 m up, 90 deg tilt = lying on its side).
- **Fix:** end test flights with RTL (back to the launch grid). Phase 5 must pick
  landing spots clear of people.
- **Seen:** 2026-12-04, Phase 4.

### SITL log ends with `SERIAL0 on TCP port 5760` / `Waiting for connection ....`, other ports refuse
- **Cause:** SITL's default SERIAL0 is `tcp:0:wait`: it does not finish booting
  (or open SERIAL1, 5762) until a client connects to 5760.
- **Fix:** start it with `--serial0 tcp:0` (same port, no wait), as
  `tools/sim_gazebo.py` does. Test tools then use SERIAL1 (`gcs_tcp_port`).
- **Seen:** 2026-12-04, Phase 2.

### A pymavlink tool sees "armed" or wrong modes that the autopilot never reported
- **Cause:** SITL forwards MAVLink between its ports, so heartbeats from other
  clients (MAVROS, MAVProxy) arrive too.
- **Fix:** keep only messages whose source is (target system, component 1).
- **Seen:** 2026-12-04, Phase 2.

### No `SIM_STATE` messages (true position) although streams are requested
- **Cause:** `SIM_STATE` is not in any standard stream (only the older
  `SIMSTATE`, whose float lat/lon resolve only ~0.4 m).
- **Fix:** request it by id: `MAV_CMD_SET_MESSAGE_INTERVAL` with message 108;
  use its `lat_int`/`lon_int` fields (~1 cm).
- **Seen:** 2026-12-04, Phase 2.

### MAVProxy prints "Arming checks disabled" after arming
- **Cause:** false alarm. Copter 4.7 replaced `ARMING_CHECK` with
  `ARMING_SKIPCHK` (0 = skip nothing = all checks on). The MAVProxy on PATH
  still looks for the old name and misreads its absence.
- **Fix:** none needed. Confirm with `param show ARMING_SKIPCHK` → `0`.
- **Seen:** 2026-12-04, Phase 1.

## MAVROS

### MAVROS pose stream stops for ~2 s right after start ("TM: RTT too high for timesync: 2174 ms")
- **Cause:** while ArduPilot SITL boots (GPS configuring, EKF starting) and
  MAVROS downloads ~1000 parameters, MAVROS handles no messages for 1.5-2.8 s.
  Seen twice per run at sim time ~11 s and ~13 s, always before takeoff.
- **Effect:** anything interpolating the pose across that gap is wrong. An
  unexplained in-flight geotag error of 1.4 m (run 20261204_182839, before gaps
  were logged) had the same smooth shape.
- **Fix:** `rs_detector` does not geotag a frame whose two surrounding pose samples
  are more than `geotag_max_pose_gap_periods` (mission.yaml, 2.5) apart; the
  Phase 4 test lists every gap > 150 ms with its flight phase.
- **Seen:** 2026-12-04, Phase 4.

### MAVROS keeps losing the link: `CON: Lost connection, HEARTBEAT timed out` every ~20-30 s
- **Symptom:** connects, then 10-20 s later `WP:`/`RP:` timeouts and lost
  heartbeat, reconnects 15-25 s later, repeats. Commands sent in the gap get
  no answer (ack timeouts).
- **Cause (found by measurement, 2026-12-04):** not SITL and not the link.
  SITL kept sending (bytes kept flowing; a second listener on SITL port 5762
  saw a heartbeat every second) and UDP failed the same way as TCP. MAVROS
  2.17 with its default ~56 ArduPilot plugins stops handling incoming
  messages for a while. No single plugin causes it (a plugin bisection was
  stable for every half); with up to ~30 plugins it stays connected. Most
  likely its 4 worker threads get tied up by plugins waiting on replies
  (inference, not proven).
- **Fix:** load only the plugins we need: `config/mavros_plugins.yaml`
  (used by `sitl_mavros.launch.py`). 3-minute check and the Phase 1 test: 0 dropouts.
  When adding a plugin, re-run `python tools/phase1_acceptance.py`.
- **Seen:** 2026-12-04, Phase 1.

### `mavros/global_position/rel_alt` (or other telemetry) never publishes
- **Cause:** ArduPilot streams telemetry only when a client asks for it.
  MAVProxy asks automatically; MAVROS doesn't.
- **Fix:** call `mavros/set_stream_rate` (stream_id 0 = all) after connecting,
  rate from `config/sim.yaml` (`mavros.stream_rate_hz`). Check with
  `ros2 topic hz /drone1/mavros/global_position/rel_alt`.
- **Seen:** 2026-12-04, Phase 1 (drone reached 20 m but the node never saw it).

### Takeoff command refused right after arming
- **Cause:** the vehicle was armed in STABILIZE. ArduPilot switches itself to
  STABILIZE when it finishes booting, undoing an early GUIDED request.
  Takeoff is only accepted in GUIDED.
- **Fix:** set GUIDED right before each arm attempt and check it before
  takeoff (done in `rs_drone/takeoff_land.py`).
- **Seen:** 2026-12-04, Phase 1.

### `/droneN/mavros/state` doesn't exist; topics are `/drone1/state`, `/drone1/sys` ...
- **Cause:** in MAVROS 2 the launch `namespace` is the whole topic prefix.
  `namespace:=drone1` puts the plugins straight under `/drone1`.
- **Fix:** pass `drone1/mavros` (our `sitl_mavros.launch.py` does this).
- **Seen:** 2026-12-04, Phase 1.

### MAVROS: `link[1000] open failed: DeviceError:tcp:connect: Connection refused`, `connected: false` for ~30 s
- **Cause:** MAVROS started before SITL opened its TCP port, and it only
  retries every 30 s.
- **Fix:** start MAVROS a few seconds after SITL (`TimerAction` in our launch).
- **Seen:** 2026-12-04, Phase 1.

## Build (colcon, waf)

### ros_gz `humble` branch: `Could not find a package configuration file provided by "marine_acoustic_msgs"`
- **Cause:** the newest commit on the branch (DVL bridge backport) needs a message
  package that isn't installed here.
- **Fix:** build the release tag that matches the apt version, 0.244.26:
  `git clone --depth 1 -b 0.244.26 https://github.com/gazebosim/ros_gz.git` into
  `third_party/ros_gz_ws/src`, then `GZ_VERSION=harmonic colcon build
  --packages-up-to ros_gz_bridge ros_gz_image`. env.sh sources it.
- **Seen:** 2026-12-04, Phase 4.

### Python node dies in `super().__init__`: `AttributeError: __enter__` at `with self.handle:`
- **Cause:** the node class defined a method called `handle`, which replaces
  rclpy `Node.handle` (its link to the C library).
- **Fix:** don't name methods or attributes `handle`, `context`, `executor` in a
  Node subclass (renamed to `process_frame`).
- **Seen:** 2026-12-04, Phase 4.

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
