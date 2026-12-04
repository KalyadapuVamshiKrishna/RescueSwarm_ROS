# Phase 2: Vehicle model generated from config

Finished 2026-12-04. Acceptance test passed; waiting for Vamshi's OK.

## What we built

| File | What it does |
|---|---|
| `config/drone.yaml` | Every physical number of the drone, each with its source and status |
| `config/datasheets/hobbywing_x6se_280kv_mfp2207_23v.csv` | Hobbywing table: thrust, current, RPM, torque vs throttle (one motor, 23 V, 22x7 prop) |
| `tools/drone_model.py` | Computes every derived number once (hover point, prop constants, inertia...) |
| `tools/gen_model.py` | drone.yaml → Gazebo model `generated/models/rs_quad_<drone>/` + flat test world |
| `tools/gen_params.py` | drone.yaml → ArduPilot params `generated/params/rs_quad.parm` (aircraft) + `sim_<drone>.parm` (SITL only) |
| `tools/sim_gazebo.py` | Regenerates, then starts Gazebo + SITL for one drone (headless or `--gui`) |
| `tools/phase2_acceptance.py` | The acceptance test (hover throttle, 60 s drift, 5 m step, plots) |
| `config/tests/phase2.yaml` | Test heights, durations and thresholds |

Change the drone = edit `drone.yaml`, run the tools again. Nothing in `generated/` is edited by hand.

## Where the numbers come from

| Value | Number | Status |
|---|---|---|
| All-up weight | 8.8 kg | provisional: Hobbywing's recommended 2.2 kg per motor × 4. Real AUW expected ~8 kg, weigh it |
| Battery | 1.5 kg, point mass at the centre | given (Vamshi); position proposed |
| Motor + prop | 0.373 kg each (prop 0.066 kg) | datasheet |
| Motor-to-motor diagonal | 471.127 mm | given; **re-check**: props overlap (below) |
| Prop | 22 × 7 in, 0.5588 m, 2 blades | datasheet |
| ESC pulse range | 1100–1940 µs | datasheet |
| Speeds | 10 m/s horizontal, 2.5 up, 1.5 down, 2.5 m/s² | ArduPilot 4.7.3 defaults (Vamshi: "defaults for now") |
| Rest-box height 0.10 m, landing gear 0.25 m, rotor-speed controller gain, torque limit | | proposed (sim only) |

**The props would overlap.** In an X frame, neighbouring motors are diagonal / √2 =
471 / 1.414 = **333 mm** apart, but each prop is **559 mm** across, so neighbouring
props overlap by 226 mm. They clear only from a diagonal of 559 × √2 ≈ 790 mm (the older
notes said 1000 mm). Please re-measure. The sim doesn't notice, because Gazebo doesn't
model air flowing between props.

## New concepts, in plain words

### Static thrust and the two prop constants
A prop's thrust grows with the square of its speed: **T = kT · ω²** (ω in rad/s). Its
drag torque, which tries to spin the drone the other way, is proportional to thrust: **Q = kQ · T**.
Both constants come from the datasheet's RPM, thrust and torque columns, as least-squares fits over all 22 rows:

    kT = Σ(T·ω²) / Σ(ω⁴)           = 2.0996e-4 N/(rad/s)²   (rows range 2.071e-4 … 2.122e-4)
    kQ = Σ(Q·T) / Σ(T²)            = 0.0257 m               (rows range 0.0255 … 0.0269)
    ω  = rpm · 2π / 60

### Hover point
At hover, each motor carries a quarter of the weight:

    T_hover = AUW · g / 4 = 8.8 × 9.80665 / 4 = 21.57 N = 2200 g per motor

The table gives 2013 g at 45% and 2229 g at 48%. Linear interpolation between those rows gives **47.6% throttle**
and ~9.5 A per motor (38 A total). Throttle % = (PWM − 1100) / (1940 − 1100). The
sheet doesn't define its throttle, so this is our assumption.

Motor limit: 4 × 6058 g = 24.2 kg of thrust for 8.8 kg, a **thrust-to-weight ratio of 2.75**.

### How Gazebo makes thrust (LiftDrag)
Gazebo doesn't know about propellers. Like the ArduPilot iris model, each prop is two
small "wings" (LiftDrag surfaces), one on each side of the hub at radius r_cp. A wing moving at speed v makes
lift L = ½·ρ·v²·A·cla·α. With v = ω·r_cp, the rotor's thrust is

    T = blades · ½ · ρ · r_cp² · A · cla · a0 · ω²

Setting that equal to kT·ω² gives the blade area, so **static thrust matches the
datasheet at every speed**:

    A = kT / (blades · ½ · ρ · r_cp² · cla · a0) = 0.00317 m²
    ρ = 101325 / (287.05 × 298.15) = 1.184 kg/m³        (datasheet test: sea level, 25 °C)
    r_cp = 0.75 × prop radius = 0.2095 m                  (proposed, usual blade station)
    cla = 4.25, a0 = 0.3 rad                              (kept from the iris template)

The blade's drag works the same way, so torque/thrust = r_cp · cda / cla, which gives
**cda = cla · kQ / r_cp = 0.522**. The yaw torque therefore matches the datasheet too.

### Throttle → rotor speed: a straight line through two points
The ArduPilot plugin turns PWM into a target rotor speed with a straight line
ω = a·t + b. The real motor's speed curve bends, so no line fits everywhere. We pin
the line to the two points that matter:
- the **hover point**, so hover throttle is right;
- **100%**, so the motor limit is right.

    ω_hover = √(T_hover / kT) = 320.6 rad/s,   ω_max = √(T_100% / kT) = 531.9 rad/s
    a = (ω_max − ω_hover) / (1 − t_hover) = 403.4,   b = ω_hover − a·t_hover = 128.6 rad/s
    plugin: multiplier = a, offset = b / a

The result in between:

| Throttle | 33% | 42% | 48% | 60% | 72% | 90% | 100% |
|---|---|---|---|---|---|---|---|
| Datasheet (g) | 1195 | 1802 | 2229 | 3132 | 4071 | 5427 | 6058 |
| Sim (g) | 1466 | 1901 | 2222 | 2940 | 3759 | 5174 | 6058 |

The sim has up to ~8% **less** thrust than the real motor between hover and full throttle. So it never
claims more than the motors can do, and climb and gust reserve is slightly pessimistic.
Below hover it has more thrust, which only matters when descending. If the AUW changes, the
line moves with it.

### ArduPilot's thrust curve: MOT_THST_EXPO and MOT_THST_HOVER
ArduPilot linearises thrust by assuming f = (1 − e)·a + e·a², where
a = (t − spin_min)/(spin_max − spin_min) and f is thrust as a fraction of thrust at spin_max.
A least-squares fit over the datasheet rows between 15% and 95% gives:

    e = Σ((a² − a)(f − a)) / Σ((a² − a)²) = 0.066     (max fit error 1.5% of max thrust)

So this motor's thrust is almost proportional to throttle (an iris is 0.65).
**MOT_THST_HOVER** is the hover point on that curve: **0.391**. In flight, ArduPilot
learned 0.371. It keeps refining the value (MOT_HOVER_LEARN), so a small difference is normal.

### Mass and inertia from simple parts
Inertia is how hard it is to start rotating something. Mass far from the centre counts
with the square of the distance, so the four motors matter most. Our layout:

| Part | Mass | Shape, position |
|---|---|---|
| Rest of aircraft (frame, arms, avionics, Jetson, camera, pod, gear) | 5.798 kg | box 0.22 × 0.22 × 0.10 m at the centre |
| Battery | 1.500 kg | point at the centre |
| 4 motors without prop | 4 × 0.307 kg | points at (±0.167, ±0.167) m = diagonal/2/√2 |
| 4 props | 4 × 0.066 kg | own links, thin rods 0.559 m long |
| IMU link | 0.010 kg | numerical (Gazebo needs a link); taken out of the rest box |
| **Total** | **8.800 kg** | = AUW exactly |

Formulas:

    box w × d × h:  Ixx = m(d² + h²)/12,  Iyy = m(w² + h²)/12,  Izz = m(w² + d²)/12
    point mass at (x, y, z):  Ixx += m(y² + z²),  Iyy += m(x² + z²),  Izz += m(x² + y²)
    thin rod of length l about its middle:  I = m·l²/12  (prop: 0.066 × 0.5588² / 12 = 0.00172 kg·m²)

Body: Ixx = Iyy = 0.0623, Izz = 0.1149 kg·m². Whole aircraft with props: 0.070 / 0.077 /
0.136 kg·m². An iris is 0.008 / 0.015 / 0.017, roughly 8× smaller.

### Sim-only vs aircraft parameters
`rs_quad.parm` is what the real Pixhawks should get (frame, PWM range, thrust curve,
hover, capacity, speeds). `sim_<drone>.parm` is SITL-only (simulated battery). Keeping
them apart is the sim/real boundary for parameters.

`MOT_SAFE_DISARM = 1` (proposed) means no motor output while disarmed. We need it in
the sim, because the straight-line speed map still spins the rotors at 1100 µs. It's also normal
for DroneCAN ESCs.

## How to run it

Every terminal first:

    source ~/rescueswarm_sim/env.sh

See the derived numbers, regenerate the files:

    python tools/drone_model.py
    python tools/gen_model.py --drone drone1
    python tools/gen_params.py --drone drone1

Fly it yourself, with the Gazebo window. The first command regenerates everything and starts Gazebo + SITL:

    python tools/sim_gazebo.py --drone drone1 --gui
    # second terminal:
    mavproxy.py --master tcp:127.0.0.1:5762
    #   mode guided / arm throttle / takeoff 20 / mode land

The acceptance test starts and stops everything itself (~3 min):

    python tools/phase2_acceptance.py

## How to tell it works (acceptance test)

| Criterion (spec, all proposed) | Measured | Pass |
|---|---|---|
| Sim hover throttle within 5 pp of the datasheet prediction | **47.7%** (all 4 motors) vs **47.6%** | yes |
| 60 s hover, under 1 m drift, no wind | horizontal < 1.1 cm (below the position resolution), vertical 1.0 cm | yes |
| 5 m step settles without oscillation; plot saved | overshoot 0.165 m, then undershoot 0.247 m; inside ±0.25 m from 2.5 s and stays; within 0.1 m from 5.0 s (5.01) | yes, **narrowly** |

Evidence: `results/phase2/acceptance_20261204_171300/`: `summary.json`, `report.txt`,
`step_response.png`, `hover_track.png`, `sitl/logs/00000001.BIN`. Two earlier full runs
gave the same numbers.

**Honest reading of the step.** It is one overshoot and one smaller swing back, then
flat: a damped response, not ringing. But the undershoot is 3 mm inside the band. The
cause is almost certainly ArduPilot's **default control gains**, which are tuned for a
1.5 kg iris, now flying a drone with ~8× the inertia. The real drones will need
tuning (ArduPilot's "initial parameters" for 22" props, then AutoTune). We could do
that tuning in the sim first. That's your call.

**Why the hover is so perfect.** The sim has no wind and, by default, no sensor
noise, so position hold is nearly exact. This checks the physics, not the
weather. Wind and noise come in Phase 7.

## What went wrong and why

1. **The first test runs launched old MAVROS bisection runs.** A scratch file named
   `bisect.py` sat next to the test script. Python looks in the script's folder first, so
   when numpy imported the standard `bisect` module, it ran that file instead. Fixed by
   renaming it and running scratch scripts with `python -I`. Two orphaned MAVROS
   processes from those runs are still running (see PROGRESS).
2. **"Timed out waiting for telemetry".** `SIM_STATE`, the true position at ~1 cm resolution,
   isn't in any standard telemetry stream. Now requested by message id.
3. **"Connection refused" on the test port.** SITL's first port defaults to "wait for
   a client before booting". It booted earlier only because a stray MAVROS connected.
   Now `--serial0 tcp:0` (same port, no waiting).
4. **The test thought the drone was armed 8 s after boot.** SITL forwards messages
   between its ports, so the stray MAVROS's heartbeat reached the test. The test now keeps only
   messages from the autopilot (component 1), and checks the takeoff acknowledgement.
5. **Summary file crash.** numpy's `True` is not plain Python `True`; converted with `bool()`.

All are in `docs/TROUBLESHOOTING.md`.
