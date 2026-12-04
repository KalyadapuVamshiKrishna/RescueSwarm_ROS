# Phase 1 — ArduPilot SITL alone (no Gazebo)

Finished 2026-12-04. Acceptance test passed; waiting for Vamshi's OK.

## What we built

| File | What it does |
|---|---|
| `config/sim.yaml` | Per-drone instance table (SITL instance, SYSID, ports, namespace) from spec Section 4, ArduPilot folder, telemetry stream rate |
| `config/tests/phase1.yaml` | Phase 1 test values from the spec: 20 m, 10 s hover, 3 repeats |
| `config/mavros_plugins.yaml` | The 16 MAVROS plugins we load (the default ~56 make MAVROS drop the link) |
| `env.sh` | `source env.sh` in every terminal: ROS, our workspace, venv, `RS_PROJECT_ROOT` |
| `ros2_ws/src/rs_bringup/launch/sitl_mavros.launch.py` | Starts one drone: SITL + MAVROS under `/drone1/mavros` |
| `ros2_ws/src/rs_drone/rs_drone/takeoff_land.py` | ROS 2 node: arm, take off, hover, land, using MAVROS only |
| `tools/phase1_mavproxy_flight.sh` | Scripted version of the hand-flying exercise |
| `tools/phase1_acceptance.py` | The acceptance test (3 cycles, logs, leftover check) |
| `tools/phase1_gps_fault_demo.py` | GPS-off-mid-hover demo with a timeline report |

## New concepts, in plain words

### Flight modes
A mode is "who decides where the drone goes". The ones we met:

| Mode | Who flies | In our system |
|---|---|---|
| STABILIZE | the pilot's sticks; ArduPilot only keeps it level | ArduPilot starts in it after boot; takeoff commands are refused here |
| GUIDED | a computer sending targets | how `rs_drone` will fly search legs and deliveries |
| LAND | ArduPilot, straight down, then disarms | end of each test cycle; also the EKF failsafe's choice |
| RTL | ArduPilot: climb, fly home, land | what we used after the MAVProxy flight; also the operator's "recall" |

### Pre-arm checks
Before it lets the motors start, ArduPilot checks that it knows its attitude,
height and position. In the logs you can watch them clear one by one:
`Arm: Need Alt Estimate` → `EKF attitude is bad` → `AHRS: waiting for home` →
`Need Position Estimate` → `EKF3 IMU0 is using GPS` → `Arming motors`. That is
why cycle 1 of the acceptance test needed ~19 arm attempts (about 40 s after
boot) and cycles 2 and 3 armed on the first try.

### EKF and the EKF origin
The EKF (Extended Kalman Filter) mixes IMU, barometer, compass and GPS into
one best guess of attitude, velocity and position, plus how unsure it is
(the "variance"). The **origin** is the point on Earth its local x/y/z is
measured from; `EKF3 IMU0 origin set` appears once GPS gives a good fix.
Without an origin there is no position, and GUIDED can't be used.

### MAVROS: what it translates
MAVROS turns MAVLink messages from the flight controller into ROS topics and
services, and back. Examples from our node:

| Our node uses | MAVROS name | MAVLink underneath |
|---|---|---|
| connected / armed / mode | topic `/drone1/mavros/state` | `HEARTBEAT` |
| height above home | topic `/drone1/mavros/global_position/rel_alt` | `GLOBAL_POSITION_INT` |
| switch mode | service `/drone1/mavros/set_mode` | `SET_MODE` / `MAV_CMD_DO_SET_MODE` |
| arm | service `/drone1/mavros/cmd/arming` | `MAV_CMD_COMPONENT_ARM_DISARM` |
| take off | service `/drone1/mavros/cmd/takeoff` | `MAV_CMD_NAV_TAKEOFF` |
| ask for telemetry | service `/drone1/mavros/set_stream_rate` | `REQUEST_DATA_STREAM` |

The node never touches SITL or Gazebo directly, so the same code will drive
the real Pixhawk from the Jetson (the sim/real boundary).

### Telemetry streams
ArduPilot sends most telemetry only when asked. MAVProxy asks by itself;
MAVROS does not. Before our node asked, `rel_alt` had no messages; after,
10 Hz. Rate: `config/sim.yaml` → `mavros.stream_rate_hz` (proposed).

### MAVROS plugins
MAVROS is a bundle of plugins (one per feature: state, GPS, mission, camera
...). We load only the 16 we need. With all ~56 loaded, MAVROS 2.17 kept
losing the link (see "What went wrong").

### Namespaces
`/drone1/...` keeps drone1's topics apart from drone2's. In MAVROS 2 the
launch `namespace` is the whole prefix, so we pass `drone1/mavros`.

### ArduPilot logs (`*.BIN`)
ArduPilot records a "dataflash" log while armed: every sensor, estimate,
mode change and message. Ours land in `results/phase1/<run>/logs/`. We read
them with pymavlink; Mission Planner or `mavlogdump.py` also open them.

## Formulas and derived numbers
- MAVProxy target point: 0.00045° latitude ≈ 0.00045 × 111 320 m ≈ 50 m
  north of SITL's default home (CMAC). The log shows 51 m flown out.
- GPS-demo drift: distance between the EKF's position and SITL's true
  position, with 1° latitude = 111 320 m and 1° longitude = 111 320 m × cos(latitude).

## How to run it

Every terminal first:

    source ~/rescueswarm_sim/env.sh

**Hand flying (the spec's MAVProxy exercise)**, with map and console windows:

    cd ~/rescueswarm_sim/results && mkdir -p phase1/manual && cd phase1/manual
    ~/rescueswarm_sim/third_party/ardupilot-Copter-4.7.3/Tools/autotest/sim_vehicle.py \
        -v ArduCopter -I0 --no-rebuild --console --map

Wait for `EKF3 IMU0 is using GPS`, then type at the `MAV>` prompt:

    mode guided
    arm throttle
    takeoff 20
    guided -35.362811 149.165230 20      (a point ~50 m north; or right-click the map → Fly to)
    mode rtl
    param show SIM_GPS*

**SITL + MAVROS** in one terminal, watch the link in another:

    ros2 launch rs_bringup sitl_mavros.launch.py
    ros2 topic echo /drone1/mavros/state

**The node by hand** (with the launch running):

    ros2 run rs_drone takeoff_land --ros-args -r __ns:=/drone1 \
      -p takeoff_alt_m:=20.0 -p hover_s:=10.0 -p repeats:=1 -p alt_tolerance_m:=1.0 \
      -p timeout_connect_s:=60.0 -p timeout_ready_to_arm_s:=120.0 -p timeout_climb_s:=60.0 \
      -p timeout_land_s:=120.0 -p stream_rate_hz:=10

**The acceptance test and the fault demo** (each starts and stops everything itself):

    python tools/phase1_acceptance.py
    python tools/phase1_gps_fault_demo.py

## How to tell it works (acceptance test)

| Criterion (spec) | Measured | Pass |
|---|---|---|
| Fly from MAVProxy: arm, 20 m, GUIDED to a point, RTL, land | log: max 20.0 m, 51 m out, landed 0.0 m from home, disarmed | yes |
| MAVROS `connected: true` | `/drone1/mavros/state`: `connected: true`; 0 dropouts in a 3-min check | yes |
| Node: takeoff and landing 3 times in a row, no manual input | 3/3 cycles: climb 11.5–12.1 s, hover 19.0–20.0 m, landed −0.03–0.0 m | yes |
| ArduPilot logs saved in `results/` | `results/phase1/acceptance_20261204_160459/logs/00000001.BIN` | yes |
| Fault demo explained | below | yes |

Evidence: `results/phase1/acceptance_20261204_160459/summary.json`,
`results/phase1/mavproxy_20261204_151815/`, `results/phase1/gps_fault_20261204_160930/report.txt`.

## Fault demo: GPS off mid-hover

Parameter for Copter 4.7.3 (from `param show SIM_GPS*`): `SIM_GPS1_ENABLE`
(1 on, 0 off). Settings that decide the reaction: `FS_EKF_ACTION = 1` (Land),
`FS_EKF_THRESH = 0.8`.

| Time after GPS off | What happened | Why |
|---|---|---|
| +7 s | EKF drops its position flags, keeps attitude | no GPS → its position uncertainty grows |
| +8 s | "EKF variance", "EKF Failsafe: changed to Land Mode", GUIDED → LAND | uncertainty passed `FS_EKF_THRESH`; `FS_EKF_ACTION=1` means land |
| +15 s | "EKF3 stopped aiding", constant-position mode | with no position source it assumes no sideways motion |
| +22 s | "SmartRTL deactivated: bad position" | can't fly home without knowing where it is |
| +40 s / +43 s | touched down at 0.5 m/s, disarmed | LAND descends vertically, then disarms |

The estimate drifted up to **11.1 m** from the truth. So without GPS the
drone lands safely but somewhere else than it thinks, which is why the spec's
drop gate (RTK Fixed or visual lock) must hold before any kit release.

## What went wrong and why

1. **MAVProxy printed "Arming checks disabled".** False alarm: Copter 4.7
   renamed `ARMING_CHECK` to `ARMING_SKIPCHK` (0 = all checks on) and this
   MAVProxy still reads the old name.
2. **Topics were `/drone1/state` instead of `/drone1/mavros/state`.** MAVROS 2's
   launch `namespace` is the full prefix; we pass `drone1/mavros`.
3. **MAVROS took ~30 s to connect.** It started before SITL listened and only
   retries every 30 s; MAVROS now starts 3 s after SITL.
4. **SITL opened in an xterm and survived shutdown.** `sim_vehicle.py` does
   that when a display exists; automated runs start `arducopter` directly.
5. **Background launches ignored Ctrl-C.** Linux makes background jobs ignore
   SIGINT; scripts stop them with SIGTERM.
6. **MAVROS kept losing the link (every 20–30 s).** Measured, not guessed:
   SITL kept sending (byte counters, a second listener on port 5762 saw a
   heartbeat every second), and UDP failed like TCP, so it was MAVROS. A
   plugin bisection showed no single plugin is at fault: it happens only
   with many plugins together. Fix: our 16-plugin list. Likely cause (not
   proven): MAVROS's 4 worker threads get tied up by plugins waiting for replies.
7. **The node armed in STABILIZE, so takeoff was refused.** ArduPilot switched
   back to STABILIZE at the end of boot; the node now sets GUIDED before
   every arm attempt and checks it before takeoff.
8. **The node never saw 20 m although the drone got there.** No telemetry
   streams were requested; the node now asks for them.
9. **The test's leftover check fired while MAVROS was still shutting down.**
   It now waits up to 20 s before judging.

All are in `docs/TROUBLESHOOTING.md`.
