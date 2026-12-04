#!/usr/bin/env python3
"""drone.yaml -> Gazebo model of one RescueSwarm drone (SIM_SPEC Phase 2).

Writes generated/models/rs_quad_<drone>/{model.sdf,model.config} and a flat
test world generated/worlds/flat_<drone>.sdf (until gen_world.py, Phase 3).
Every number comes from config/drone.yaml (through tools/drone_model.py) or
config/sim.yaml (ports). The ardupilot_gazebo iris model is the structural
template: one body link, an IMU link, four rotor links on spinning joints,
two LiftDrag "blades" per rotor, and the ArduPilotPlugin that exchanges motor
commands and sensor data with SITL over JSON/UDP.

    python tools/gen_model.py --drone drone1
"""
import argparse
import math
import sys

import yaml

from drone_model import ROOT, Camera, Drone

OUT_MODELS = ROOT / "generated" / "models"
OUT_WORLDS = ROOT / "generated" / "worlds"


def f(v):
    return f"{v:.6g}"


def vec(*v):
    return " ".join(f(x) for x in v)


def inertial(mass, com, I):
    return f"""      <inertial>
        <pose>{vec(*com)} 0 0 0</pose>
        <mass>{f(mass)}</mass>
        <inertia>
          <ixx>{f(I[0])}</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>{f(I[1])}</iyy><iyz>0</iyz>
          <izz>{f(I[2])}</izz>
        </inertia>
      </inertial>"""


def box_visual(name, pose, size, rgba):
    return f"""      <visual name="{name}">
        <pose>{vec(*pose)}</pose>
        <geometry><box><size>{vec(*size)}</size></box></geometry>
        <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
      </visual>"""


def camera_sensor(cam: Camera, sm: dict, ns: str) -> str:
    """Downward camera on base_link (Phase 4). Gazebo's camera looks along its
    own +x; pitching it +90 deg about y points +x down and puts the top of the
    image towards the nose. Gazebo builds the pinhole intrinsics from the
    horizontal FOV and image size: fx = W / (2 tan(HFOV/2)) (drone_model.Camera).
    Images go to <ns>/camera/image_raw, intrinsics to <ns>/camera/camera_info."""
    near, far = sm["camera_clip_m"]
    return f"""      <sensor name="camera" type="camera">
        <pose>{vec(*cam.mount)} 0 {f(cam.pitch_down)} 0</pose>
        <topic>{ns}/camera/image_raw</topic>
        <gz_frame_id>{ns.strip('/')}_camera</gz_frame_id>
        <update_rate>{f(cam.fps)}</update_rate>
        <always_on>1</always_on>
        <camera>
          <horizontal_fov>{f(cam.hfov)}</horizontal_fov>
          <image><width>{cam.width}</width><height>{cam.height}</height><format>R8G8B8</format></image>
          <clip><near>{f(near)}</near><far>{f(far)}</far></clip>
          <camera_info_topic>{ns}/camera/camera_info</camera_info_topic>
        </camera>
      </sensor>"""


def build_model(d: Drone, name: str, json_port: int, ns: str = "/drone1") -> str:
    c = d.cfg
    w, dd, h = d.rest_box
    gear = float(c["airframe"]["landing_gear_height_m"])
    arm_r = float(c["visual"]["arm_radius_m"])
    imu_pos = c["avionics"]["imu_position_m"]
    sm = c["sim_model"]

    # --- body link ---------------------------------------------------------
    body = [f'    <link name="base_link">', inertial(d.base_mass, d.base_com, d.base_inertia)]
    # Collision: the rest box, plus one block under it standing in for the
    # landing gear (flat ground only needs the footprint and the height).
    body.append(f"""      <collision name="body_collision">
        <geometry><box><size>{vec(w, dd, h)}</size></box></geometry>
      </collision>
      <collision name="landing_gear_collision">
        <pose>0 0 {f(-(h / 2 + gear / 2))} 0 0 0</pose>
        <geometry><box><size>{vec(w, dd, gear)}</size></box></geometry>
      </collision>""")
    body.append(box_visual("body", (0, 0, 0, 0, 0, 0), (w, dd, h), "0.15 0.15 0.15 1"))
    body.append(box_visual("nose_marker", (w / 2, 0, h / 2, 0, 0, 0), (w / 4, w / 8, h / 4), "1 0.2 0.2 1"))
    for i, (x, y, z, _) in enumerate(d.motors):
        L = math.hypot(x, y)
        yaw = math.atan2(y, x)
        body.append(f"""      <visual name="arm_{i}">
        <pose>{vec(x / 2, y / 2, z, 0, math.pi / 2, yaw)}</pose>
        <geometry><cylinder><radius>{f(arm_r)}</radius><length>{f(L)}</length></cylinder></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>""")
    for i, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        body.append(box_visual(f"leg_{i}", (sx * w / 2, sy * dd / 2, -(h / 2 + gear / 2), 0, 0, 0),
                               (2 * arm_r, 2 * arm_r, gear), "0.3 0.3 0.3 1"))
    body.append(camera_sensor(Camera(c), sm, ns))
    body.append("    </link>")

    # --- IMU link (same layout as the iris: sensor rotated 180 deg about x) ---
    imu_I = d.imu_link_mass * (2 * arm_r) ** 2 / 6  # small cube of side 2*arm_r: m s^2 / 6
    imu = f"""    <link name="imu_link">
      <pose>{vec(*imu_pos)} 0 0 0</pose>
{inertial(d.imu_link_mass, (0, 0, 0), (imu_I, imu_I, imu_I))}
      <sensor name="imu_sensor" type="imu">
        <gz_frame_id>imu_link</gz_frame_id>
        <pose degrees="true">0 0 0 180 0 0</pose>
        <always_on>1</always_on>
        <update_rate>1000.0</update_rate>
      </sensor>
    </link>
    <joint name="imu_joint" type="fixed">
      <parent>base_link</parent>
      <child>imu_link</child>
    </joint>"""

    # --- rotors ----------------------------------------------------------------
    rotors, liftdrag, controls = [], [], []
    for i, (x, y, z, spin) in enumerate(d.motors):
        colour = "0.2 0.6 1 0.35" if spin > 0 else "1 0.6 0.2 0.35"  # CCW blue, CW orange
        rotors.append(f"""    <link name="rotor_{i}">
      <pose>{vec(x, y, z)} 0 0 0</pose>
{inertial(d.prop_mass, (0, 0, 0), d.prop_inertia)}
      <visual name="disc">
        <geometry><cylinder><radius>{f(d.prop_d / 2)}</radius><length>0.004</length></cylinder></geometry>
        <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>
      </visual>
      <visual name="blade">
        <geometry><box><size>{vec(d.prop_d, 0.03, 0.006)}</size></box></geometry>
        <material><ambient>0.05 0.05 0.05 1</ambient><diffuse>0.05 0.05 0.05 1</diffuse></material>
      </visual>
    </link>
    <joint name="rotor_{i}_joint" type="revolute">
      <parent>base_link</parent>
      <child>rotor_{i}</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1e+16</lower><upper>1e+16</upper></limit>
        <dynamics><damping>{f(sm['rotor_joint_damping'])}</damping></dynamics>
      </axis>
    </joint>""")
        # Two blades: centre of pressure at +-r_cp along the rotor's x axis.
        # "forward" is the direction the blade moves: for a CCW rotor the blade
        # at +x moves towards +y.
        for blade, sign in ((1, +1), (2, -1)):
            liftdrag.append(f"""    <plugin filename="gz-sim-lift-drag-system" name="gz::sim::systems::LiftDrag">
      <a0>{f(d.a0)}</a0>
      <alpha_stall>{f(sm['liftdrag_alpha_stall_rad'])}</alpha_stall>
      <cla>{f(d.cla)}</cla>
      <cda>{f(d.cda)}</cda>
      <cma>0.0</cma>
      <cla_stall>{f(sm['liftdrag_cla_stall'])}</cla_stall>
      <cda_stall>0.0</cda_stall>
      <cma_stall>0.0</cma_stall>
      <area>{f(d.blade_area)}</area>
      <air_density>{f(d.rho)}</air_density>
      <cp>{vec(sign * d.r_cp, 0, 0)}</cp>
      <forward>{vec(0, sign * spin, 0)}</forward>
      <upward>0 0 1</upward>
      <link_name>rotor_{i}</link_name>
    </plugin>""")
        # PWM -> rotor speed: w = multiplier * (raw + offset), raw = (PWM - min)/(max - min)
        # with multiplier = a (rad/s per unit throttle) and offset = b / a,
        # i.e. w = a t + b from drone_model (sign = spin direction).
        controls.append(f"""      <control channel="{i}">
        <jointName>rotor_{i}_joint</jointName>
        <useForce>1</useForce>
        <multiplier>{f(spin * d.w_slope)}</multiplier>
        <offset>{f(d.w_at_zero / d.w_slope)}</offset>
        <servo_min>{c['propulsion']['pwm_min_us']}</servo_min>
        <servo_max>{c['propulsion']['pwm_max_us']}</servo_max>
        <type>VELOCITY</type>
        <p_gain>{f(sm['rotor_p_gain'])}</p_gain>
        <i_gain>0</i_gain>
        <d_gain>0</d_gain>
        <i_max>0</i_max>
        <i_min>0</i_min>
        <cmd_max>{f(d.torque_limit)}</cmd_max>
        <cmd_min>{f(-d.torque_limit)}</cmd_min>
        <controlVelocitySlowdownSim>1</controlVelocitySlowdownSim>
      </control>""")

    # Ground-truth pose for sim tools only (oracle detector, judge): the model's
    # world pose in Gazebo's ENU frame. Drone code must never subscribe to it.
    truth = f"""    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>{name}</robot_base_frame>
      <odom_topic>/sim{ns}/odometry</odom_topic>
      <odom_publish_frequency>{f(sm['truth_pose_rate_hz'])}</odom_publish_frequency>
      <dimensions>3</dimensions>
    </plugin>"""
    plugin = truth + f"""
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/>
{chr(10).join(liftdrag)}
    <plugin filename="ArduPilotPlugin" name="ArduPilotPlugin">
      <fdm_addr>127.0.0.1</fdm_addr>
      <fdm_port_in>{json_port}</fdm_port_in>
      <connectionTimeoutMaxCount>5</connectionTimeoutMaxCount>
      <lock_step>1</lock_step>
      <no_time_sync>1</no_time_sync>
      <have_32_channels>0</have_32_channels>
      <!-- model x fwd / z up -> ArduPilot x fwd / z down; Gazebo ENU -> NED -->
      <modelXYZToAirplaneXForwardZDown degrees="true">0 0 0 180 0 0</modelXYZToAirplaneXForwardZDown>
      <gazeboXYZToNED degrees="true">0 0 0 180 0 90</gazeboXYZToNED>
      <imuName>imu_link::imu_sensor</imuName>
{chr(10).join(controls)}
    </plugin>"""

    header = f"""<?xml version="1.0"?>
<!-- GENERATED by tools/gen_model.py from config/drone.yaml. Do not edit:
     change the YAML and regenerate. -->
<sdf version="1.9">
  <model name="{name}">"""
    return "\n".join([header, *body, imu, *rotors, plugin, "  </model>", "</sdf>", ""])


def spawn_height(d: Drone) -> float:
    """Body origin height when the landing gear stands on the ground."""
    h = d.rest_box[2]
    return float(d.cfg["airframe"]["landing_gear_height_m"]) + h / 2


def build_world(d: Drone, name: str, model_name: str) -> str:
    yaw = float(d.cfg["sim_model"]["model_spawn_yaw_deg"])
    return f"""<?xml version="1.0"?>
<!-- GENERATED by tools/gen_model.py: flat test world for Phase 2 (no wind).
     Replaced by tools/gen_world.py worlds from Phase 3 on. -->
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="ignore">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><ambient>1 1 1</ambient><background>0.8 0.8 0.8</background><sky/></scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>2000 2000</size></plane></geometry>
          <material><ambient>0.45 0.55 0.4 1</ambient><diffuse>0.45 0.55 0.4 1</diffuse></material></visual>
      </link>
    </model>
    <include>
      <uri>model://{model_name}</uri>
      <name>{model_name}</name>
      <pose degrees="true">0 0 {f(spawn_height(d))} 0 0 {f(yaw)}</pose>
    </include>
  </world>
</sdf>
"""


def generate(drone_name: str):
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    if drone_name not in sim["drones"]:
        sys.exit(f"{drone_name} not in config/sim.yaml")
    d = Drone()
    model_name = f"rs_quad_{drone_name}"
    mdir = OUT_MODELS / model_name
    mdir.mkdir(parents=True, exist_ok=True)
    dd = sim["drones"][drone_name]
    (mdir / "model.sdf").write_text(build_model(d, model_name, dd["gazebo_json_port"], dd["ros_namespace"]))
    (mdir / "model.config").write_text(f"""<?xml version="1.0"?>
<model>
  <name>{model_name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>RescueSwarm quad X, generated from config/drone.yaml</description>
</model>
""")
    OUT_WORLDS.mkdir(parents=True, exist_ok=True)
    world_name = f"flat_{drone_name}"
    (OUT_WORLDS / f"{world_name}.sdf").write_text(build_world(d, world_name, model_name))
    return mdir / "model.sdf", OUT_WORLDS / f"{world_name}.sdf"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--drone", default="drone1", help="name from config/sim.yaml")
    args = ap.parse_args()
    model, world = generate(args.drone)
    print(f"wrote {model.relative_to(ROOT)}\nwrote {world.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
