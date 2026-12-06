# Phase 4: Camera and detection

Camera + oracle detector + geotagging finished 2026-12-04. Acceptance PASS.
YOLO mode is deferred to the end of the simulation, after Phase 9 (Vamshi 2026-12-06:
the YOLO26s-P2 model isn't finished yet). Until then every phase uses the oracle.

## What we built

| File | What it does |
|---|---|
| `config/drone.yaml` → `camera` | IMX477 + 6 mm lens, image size, frame rate, mount |
| `config/mission.yaml` → `detector` | Detector defaults: mode, oracle miss/false-positive/noise, geotag limits |
| `tools/drone_model.py` → `Camera` | Derived camera numbers: FOV, focal length in pixels, footprint |
| `tools/gen_model.py` | Puts the camera on the drone model; adds a sim-only truth pose topic |
| `tools/sim_gazebo.py --scenario` | Scenario world with the drone on its launch grid; SITL home = world origin |
| `third_party/ros_gz_ws/` | ROS↔Gazebo bridge built from source for Harmonic (gitignored) |
| `ros2_ws/src/rs_interfaces` | `Detection`, `DetectionArray` messages |
| `ros2_ws/src/rs_detector` | `geotag.py` (maths), `oracle.py` (sim only), `detector_node.py` |
| `ros2_ws/src/rs_bringup/launch/sim_drone.launch.py` | Bridge + MAVROS + detector for one drone |
| `tools/phase4_acceptance.py` | The acceptance test (scripted pass at 30 m) |

    source env.sh
    cd ros2_ws && colcon build --symlink-install && cd ..        # after a pull
    python tools/phase4_acceptance.py                            # the test, ~4 min

To watch it yourself (three terminals, each `source env.sh` first):

    python tools/sim_gazebo.py --scenario config/scenarios/base_rect.yaml --gui
    ros2 launch rs_bringup sim_drone.launch.py drone:=drone1 \
        truth_file:=results/manual/<the folder it printed>/truth.json
    ros2 topic echo /drone1/detections        # one message per camera frame
    ros2 run rqt_image_view rqt_image_view /drone1/camera/image_raw

## Decisions (Vamshi, 2026-12-04)
- **Field of view:** from the datasheets until the real lens is measured (re-measure!).
- **Image size:** not known yet → 1920×1080 at 30 fps, provisional.
- **Mount:** frame centre, straight down, top of the image towards the nose (proposed).
- **Oracle first**, YOLO after.

## New concepts, in plain words

### The camera as numbers (pinhole model)
A camera maps a direction to a pixel. The simple "pinhole" model needs four numbers,
together called the **intrinsics** and written as the matrix K:
- **fx, fy:** focal length *in pixels*, which says how strongly the lens zooms;
- **cx, cy:** the pixel the lens's centre line hits (image centre).

A point X to the right, Y down and Z ahead of the camera lands on pixel
`u = fx·X/Z + cx`, `v = fy·Y/Z + cy`.

Our numbers (`python tools/drone_model.py`, last lines):

| Number | Formula | Value |
|---|---|---|
| Sensor width | 4056 px × 1.55 µm (datasheet) | 6.287 mm |
| Horizontal FOV | 2·atan(6.287 / (2 × 6 mm)) | 55.30° |
| fx = fy | 1920 / (2·tan(55.30°/2)) | 1832.4 px |
| Vertical FOV | 2·atan(1080 / (2 × 1832.4)) | 32.84° |
| Ground seen at 30 m | 2·30·tan(FOV/2) | 31.4 × 17.7 m |
| Ground per pixel at 30 m | 30 / 1832.4 | 1.64 cm |

Gazebo builds its camera from the same FOV and image size. The `camera_info` it publishes
said fx = 1832.41, cx = 960, cy = 540, which matches.

A standing person (0.35 m footprint radius) is about 2 × 0.35 / 0.0164 ≈ 43 px across
from 30 m. That's small, which matters for YOLO later.

### Geotagging: pixel → place on the ground
The detector knows *where in the image* a person is. To turn that into a latitude and
longitude it:
1. takes the drone's pose (position + attitude) from the autopilot (MAVROS);
2. adds the camera's mount offset and its rotation (pitched 90° to look down);
3. turns the pixel into a **ray** (a direction from the camera) using K;
4. follows the ray down until it hits flat ground: point = C + t·d with
   t = (ground height − camera height) / (ray's downward part);
5. turns that ground point (metres from the EKF origin) into lat/lon.

Worked example: hovering level at 30 m, a person at the very top centre of the
image (v = 0) is (540 − 0) / 1832.4 × 30 = 8.84 m ahead of the drone's nose.

**Flat ground** is an assumption. The real field won't be perfectly flat. In the sim
it is, so this test checks the geometry alone.

**Ground height:** ArduPilot's home is where it armed, at the body's height on
its landing gear. Ground = home height − (landing gear + half the body box) = home − 0.30 m.

### Clocks: everything on sim time
Each camera frame, each MAVROS pose and each truth pose carries a **timestamp**.
To match them, all of them use the simulation clock (`/clock`, bridged from Gazebo;
`use_sim_time: true` for every node). Poses come 10 times a second and frames 30,
so the detector **interpolates** the pose to each frame's exact time.

Check it: `ros2 topic echo /clock` and `ros2 topic echo /drone1/mavros/local_position/pose --field header`.
The times should agree within a few milliseconds. Measured: MAVROS stamps match the true
pose at zero shift (position 2 cm, attitude 0.01° on average).

### The oracle detector
YOLO isn't wired in yet, but the mission code (Phase 5) needs detections. The
**oracle** cheats on purpose. It reads where the people really are (`truth.json`)
and where the camera really is (Gazebo's true pose), and works out where they *must*
appear in the image. It hands on only pixels and a confidence, like YOLO would,
and then the normal geotagging uses the drone's own estimate. So:
- **zero noise:** any geotag error comes from the geometry and the drone's own pose
  estimate. That's what the acceptance test measures.
- **with noise** (scenario `detector:` block): `miss_rate`, `false_pos_per_ha`
  (phantom people, the same for both drones) and `geo_noise_m` let Phase 7 test the
  mission against a bad detector.

Only `oracle.py` reads truth. `detector_node.py` loads it only in oracle mode.

### ros_gz bridge
Gazebo and ROS 2 have separate message systems (gz-transport vs DDS). The **bridge**
copies chosen topics across: camera image, camera_info, `/clock` and the truth
pose. The apt package on this PC was built for Gazebo Fortress, so we built it ourselves
for Harmonic (tag 0.244.26) in `third_party/ros_gz_ws`, which needs no sudo.

### One map for the whole sim (correction to Phase 3)
Phase 3 converted metres ↔ lat/lon with the WGS84 ellipsoid. That's the right
formula for the real Earth. But in the sim, **SITL makes its GPS position** from
Gazebo's metres with ArduPilot's simpler formula: a sphere of radius 6 378 100 m,

    lat = lat₀ + north / R,   lon = lon₀ + east / (R · cos(mean latitude))

Two maps that differ by 0.34% put the simulated GPS 0.49 m away from the world at
144 m from the origin (measured). Everything in the sim (KML, truth, judge) now uses
ArduPilot's formula, and GPS vs Gazebo agree within 9 mm. On the real field both the
competition KML and the GPS are true WGS84, so they agree with each other anyway.

Also: SITL's `--home` must be the **world origin**, not the launch grid. The
Gazebo plugin sends positions measured from the world origin, and SITL adds them to home.

## How to tell it works (acceptance test)

`tools/phase4_acceptance.py` (`config/tests/phase4.yaml`): world `base_rect`,
take off to 30 m, fly to the 4 nearest people at ArduPilot's waypoint speed
(10 m/s), hold 8 s over each, RTL. Every published geotag is matched to the
nearest true person.

| Criterion | Target | Measured (3 runs) | Pass |
|---|---|---|---|
| Geotag error, every detection, zero noise, 30 m | < 0.3 m (proposed) | max 16.1 / 19.5 / 14.7 cm; mean 1.4-1.9 cm | yes |
| Every person flown over detected while holding | all | 4/4, ~245 frames each | yes |
| No geotag far from every person (no false positives set) | 0 | 0 | yes |
| Camera height while holding | 30 ± 1 m | 29.96 m | yes |
| (extra) Oracle pixels land on the rendered people | visual | yes, `frames/*_zoom.png` | yes |

Errors are larger while moving (p95 ~5 cm, max ~19 cm) than while holding (p95 ~2 cm):
the attitude changes quickly when the drone brakes, and poses come only every 100 ms.

Evidence: `results/phase4/acceptance_20261204_184043/`, `..._184502/`,
`..._184858/` (summary.json, report.txt, geotag_errors.png, frames/).

## What went wrong and why
1. **ros_gz branch head didn't build:** needs `marine_acoustic_msgs`. Used tag 0.244.26.
2. **Gazebo's Python bindings crashed:** a newer protobuf in `~/.local`. `env.sh` now
   sets `PYTHONNOUSERSITE=1`.
3. **SITL's GPS disagreed with the world by 0.49 m:** two different lat/lon formulas (see above).
4. **Detector crashed at start:** a method named `handle` replaced the ROS node's own.
5. **No MAVROS pose at all:** ArduPilot streams only when asked. The detector asks
   (`set_stream_rate`, `sim.yaml` rate), as the Jetson must.
6. **Drone fell over after the first test:** LAND put it down on a standing person.
   The test now uses RTL. The tipped camera "saw" people sideways and produced 1.2 m
   geotags, so the detector now skips frames with tilt > 20° or height < 5 m (proposed).
7. **One run had 1.4 m geotags in flight:** a smooth error over ~1 s, which looks like
   interpolating across a gap in the pose stream. MAVROS was measured stalling 1.6-2.8 s
   during boot. The detector now refuses to interpolate across gaps > 0.25 s, and the
   test logs every gap. Three runs since: gaps only before takeoff, max error 19.5 cm.
8. **`DO_CHANGE_SPEED` ignored in GUIDED:** the test flies at the default 10 m/s instead.

## Not done yet
- **YOLO mode:** deferred until after Phase 9. torch 2.11 (CUDA 12.8) and ultralytics 8.4.226
  are already in the venv; a random-weights YOLO26s-P2 runs at 28 ms per 1920 px frame.
- **Measured values:** FOV of the real lens, image size/fps the Jetson uses, mount offset.
- **Landing gear:** with the proposed 0.22 m stance and 0.25 m legs, the model tips
  easily. Real gear dimensions are needed before Phase 5 landings.
