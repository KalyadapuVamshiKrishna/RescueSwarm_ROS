# Architecture, layout, ports, topics (SIM_SPEC.md Sections 3–4)

## Target environment (Section 3)

| Component | Spec says |
|---|---|
| OS | Ubuntu 22.04 (Jammy) — lab PC |
| ROS 2 | **Humble**, apt, `/opt/ros/humble`. No Jazzy-only features (Humble also matches the Jetson: JetPack 6.2 = Ubuntu 22.04) |
| Gazebo | Harmonic 8.x; `export GZ_VERSION=harmonic` in `~/.bashrc` |
| ArduPilot | **Copter-4.7.3** in `third_party/ardupilot-Copter-4.7.3` (git worktree, gitignored); Pixhawks flashed to match. `~/ardupilot` is a dev build: leave it as is. Call our `Tools/autotest/sim_vehicle.py` by full path |
| ardupilot_gazebo | `main`, built for Harmonic |
| Bridges | ros_gz (humble branch) **built from source in `ros2_ws`** with `GZ_VERSION=harmonic` (Phase 4; the system `ros-humble-ros-gz` is for Fortress and the apt Harmonic package would remove teammates' packages); `ros-humble-mavros` + `ros-humble-mavros-extras` + GeographicLib, one MAVROS per drone. apt installs need sudo: Vamshi runs them |
| GPU | RTX 5060 Ti 16 GB, shared |

Check what is actually installed with `scripts/check_env.sh`; record the
difference in PROGRESS.md rather than silently adapting.

## Runtime picture

Each drone is a column: **SITL → MAVROS → detector → drone agent** (the same
stack that will run on Pixhawk + Jetson). One **GCS coordinator** sits above
both. Gazebo is the only part replaced by the real world later.

```
             rs_gcs (coordinator)  <- /gcs/operator_cmd (start, abort, recall)
             /gcs/assignments  ^ /droneN/detections, /droneN/status
        ┌───────────┴───────────┐
   drone1 column           drone2 column
   rs_drone agent          rs_drone agent
   rs_detector             rs_detector
   MAVROS /drone1          MAVROS /drone2
   SITL -I0                SITL -I1
        └──────── Gazebo world (only it + sim tools know truth) ────────┘
```

## Repository layout

```
config/drone.yaml, mission.yaml, scenarios/*.yaml
tools/gen_model.py, gen_params.py, gen_world.py
generated/                (gitignored, rebuilt)
ros2_ws/src/rs_interfaces rs_bringup rs_detector rs_drone rs_gcs rs_sim_tools
runner/run_scenario.py, batch.py, panel/
results/<run_id>/         (gitignored)
docs/SIM_SPEC.md, PROGRESS.md, TROUBLESHOOTING.md, learning/phase-N.md
```

The **old** setup was moved to `~/rescueswarm_old` (2026-12-04), with its own
git history. It is reference only: read it for ideas, never copy its numbers,
never edit it.

## Instances and ports

| Drone | SITL | SYSID_THISMAV | MAVLink | Gazebo JSON (`fdm_port_in`) | Namespace |
|---|---|---|---|---|---|
| drone1 | `-I0` | 1 | tcp 5760 | 9002 | `/drone1` |
| drone2 | `-I1` | 2 | tcp 5770 | 9012 | `/drone2` |

Test tools and MAVProxy use SITL SERIAL1 (`gcs_tcp_port` in `config/sim.yaml`:
5762 / 5772); MAVROS keeps SERIAL0. SITL is started with `--serial0 tcp:0` so
it boots without waiting for a client. Only use messages from component 1:
SITL forwards other clients' traffic between ports.

Each model's ArduPilot plugin must use its matching `fdm_port_in`. Parallel
batch runs need their own port block per run.

## Topics

- `/droneN/camera/image_raw`, `/droneN/camera/camera_info`: Gazebo → `ros_gz_bridge`
- `/droneN/detections`: geotagged detections (lat, lon, confidence, time)
- `/droneN/status`: mode, battery, kits left, task state
- `/gcs/assignments`: search polygon, delivery targets, reload, recall
- `/gcs/operator_cmd`: start, abort, recall
- `/droneN/mavros/...`: everything ArduPilot exposes

GCS↔drone is a telemetry radio in real flight: `rs_gcs` only sends what fits
on it. Never images, never ground truth.
