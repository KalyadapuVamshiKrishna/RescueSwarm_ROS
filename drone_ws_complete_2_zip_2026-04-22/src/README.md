# Drone Simulation Workspace

ROS 2 + Gazebo drone simulation based on **sjtu_drone**, extended with:

| Package | Description |
|---|---|
| `drone_control` | Flight controller + PID position controller |
| `drone_waypoint_nav` | Autonomous waypoint navigation node |
| `drone_home` | Return-To-Home (RTH) / autonomous landing node |
| `drone_city_world` | Urban Gazebo world with 8 buildings, roads, park |

---

## Prerequisites

| Requirement | Version |
|---|---|
| Ubuntu | 22.04 |
| ROS 2 | Humble |
| Gazebo | Classic (gazebo11) |
| Python | 3.10+ |

Install dependencies once:
```bash
sudo apt update
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-tf2-ros \
  ros-humble-xacro \
  python3-colcon-common-extensions
```

---

## Build

```bash
cd ~/drone_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## Quick Start — Full City Simulation

```bash
# Terminal 1 — launch everything
ros2 launch drone_city_world city_simulation.launch.py

# Terminal 2 — source workspace then start waypoint mission
source ~/drone_ws/install/setup.bash
ros2 service call /drone/waypoint/start std_srvs/srv/Trigger {}
```

The drone will:
1. **Take off** to 2 m
2. **Fly the 4-corner waypoint loop** around the city buildings
3. **Land** automatically after the last waypoint

---

## Packages In Detail

### `drone_control`

**Nodes:**
- `flight_controller` — state machine (IDLE → TAKEOFF → NAVIGATE → RTH → LAND)
- `pid_position_controller` — cascaded XYZ PID, accepts `/drone/target_pose`

**Services (flight_controller):**
```bash
ros2 service call /drone/arm   std_srvs/srv/Trigger {}   # arm & take off
ros2 service call /drone/land  std_srvs/srv/Trigger {}   # land now
ros2 service call /drone/rth   std_srvs/srv/Trigger {}   # return to home
```

**Services (pid_position_controller):**
```bash
ros2 service call /drone/control/enable std_srvs/srv/SetBool '{data: true}'
ros2 service call /drone/control/hover  std_srvs/srv/Trigger {}
ros2 topic pub /drone/target_pose geometry_msgs/msg/Point '{x: 5.0, y: 5.0, z: 3.0}'
```

---

### `drone_waypoint_nav`

Autonomous waypoint navigation. Mission begins only when you call `/drone/waypoint/start`.

**Services:**
```bash
ros2 service call /drone/waypoint/start  std_srvs/srv/Trigger {}   # start
ros2 service call /drone/waypoint/pause  std_srvs/srv/Trigger {}   # pause / resume
ros2 service call /drone/waypoint/cancel std_srvs/srv/Trigger {}   # abort, hover
ros2 service call /drone/waypoint/status std_srvs/srv/Trigger {}   # print state
```

**Launch with custom waypoints:**
```bash
ros2 launch drone_waypoint_nav waypoint_nav.launch.py \
    waypoints:='[[10,0,3],[10,10,4],[0,10,3],[0,0,3]]' \
    cruise_speed:=1.5 \
    takeoff_alt:=2.5
```

**Parameters:**
| Parameter | Default | Description |
|---|---|---|
| `waypoints` | 4-corner square | JSON `[[x,y,z],...]` |
| `wp_radius` | 0.4 m | Acceptance radius per waypoint |
| `cruise_speed` | 1.2 m/s | Max horizontal speed |
| `takeoff_alt` | 1.5 m | Takeoff altitude |
| `loop_waypoints` | false | Repeat mission continuously |
| `drone_ns` | `/simple_drone` | Drone ROS namespace |

---

### `drone_home`

Return-To-Home. Records home at first pose message. RTH sequence:
**CLIMB** (safe altitude) → **FLY** (to home XY) → **DESCEND** → **LAND**

**Services:**
```bash
ros2 service call /drone/home/set_here std_srvs/srv/Trigger {}     # update home = current pos
ros2 service call /drone/home/rth      std_srvs/srv/Trigger {}     # start RTH
ros2 service call /drone/home/cancel   std_srvs/srv/Trigger {}     # abort RTH
ros2 service call /drone/home/get_home std_srvs/srv/Trigger {}     # print home coords
```

**Launch standalone:**
```bash
ros2 launch drone_home auto_home.launch.py rth_altitude:=5.0
```

---

### `drone_city_world`

Urban Gazebo world (`city_drone.world`) containing:
- **8 buildings** (4–30 m tall, various footprints, NE/NW/SE/SW quadrants)
- **2 roads** (N-S and E-W, each 6 m wide, clear of spawn point)
- **Park** with 3 trees (NE area, 20×20 m green patch)
- **Launch pad** at origin (yellow disc)
- **Atmospheric fog** + sky background

**Launch with custom world:**
```bash
ros2 launch drone_city_world city_simulation.launch.py \
    world:=/path/to/your.world
```

---

## Topic Reference

| Topic | Type | Direction | Description |
|---|---|---|---|
| `/simple_drone/cmd_vel` | `Twist` | pub → drone | Velocity commands |
| `/simple_drone/gt_pose` | `Pose` | drone → nodes | Ground truth position |
| `/simple_drone/odometry` | `Odometry` | drone → nodes | Odometry fallback |
| `/drone/target_pose` | `Point` | user → PID ctrl | Desired XYZ position |
| `/drone/wp/status` | `String` | wp_nav → user | Waypoint mission status |
| `/drone/home/status` | `String` | auto_home → user | RTH status |

---

## Typical Workflows

### 1. Fly a waypoint mission then RTH

```bash
# Start simulation
ros2 launch drone_city_world city_simulation.launch.py

# In another terminal:
source install/setup.bash

# Start waypoint mission
ros2 service call /drone/waypoint/start std_srvs/srv/Trigger {}

# At any time — abort waypoints and return home
ros2 service call /drone/waypoint/cancel std_srvs/srv/Trigger {}
ros2 service call /drone/home/rth std_srvs/srv/Trigger {}
```

### 2. Manual PID position control

```bash
ros2 launch drone_city_world city_simulation.launch.py

source install/setup.bash
ros2 service call /drone/control/enable std_srvs/srv/SetBool '{data: true}'
ros2 topic pub --once /drone/target_pose geometry_msgs/msg/Point '{x: 10.0, y: 5.0, z: 4.0}'
```

### 3. Headless (no GUI, faster)

```bash
ros2 launch drone_city_world city_simulation.launch.py use_gui:=false
```

---

## Troubleshooting

**Drone doesn't move after `/drone/waypoint/start`**
- Make sure Gazebo is fully loaded and the drone has spawned (check terminal 1 output)
- Verify pose is being published: `ros2 topic echo /simple_drone/gt_pose`

**"Home position not set yet"**
- The auto_home node records home from the first pose message. Wait a few seconds after Gazebo starts before calling `/drone/home/rth`

**`colcon build` fails on `drone_control` (drone_msgs not found)**
- The `flight_controller.py` imports `drone_msgs`. If that package is not in your workspace, remove or comment out that import — the PID controller and waypoint/home nodes don't need it.

**World loads but buildings are invisible**
- Run `gazebo --verbose` and check for missing material errors; all geometry uses built-in SDF materials so this should not happen.
