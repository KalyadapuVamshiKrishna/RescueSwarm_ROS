#!/usr/bin/env python3
"""Derived numbers for the RescueSwarm drone, computed from config/drone.yaml.

gen_model.py, gen_params.py and the Phase 2 test all import this, so each
formula exists once. Every formula is also written out in
docs/learning/phase-2.md. Nothing here is a free choice: inputs come from
drone.yaml or the datasheet table it points to.

    python tools/drone_model.py        # print every derived number

Units: SI (kg, m, s, N, rad/s). Throttle t is a fraction 0..1 of the ESC
pulse range: t = (PWM - pwm_min) / (pwm_max - pwm_min).
"""
import csv
import math
import os
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(os.environ.get("RS_PROJECT_ROOT", Path(__file__).resolve().parents[1]))
G = 9.80665  # standard gravity, m/s^2 (SI definition)


def load_yaml(rel):
    with open(ROOT / rel) as f:
        return yaml.safe_load(f)


def load_table(path):
    """Datasheet CSV (comment lines start with #) -> dict of numpy arrays."""
    with open(ROOT / path) as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith("#")))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


class Drone:
    def __init__(self, cfg=None):
        self.cfg = cfg or load_yaml("config/drone.yaml")
        c = self.cfg
        p = c["propulsion"]
        tab = load_table(p["thrust_table"])
        self.t = tab["throttle_pct"] / 100.0          # throttle fraction
        self.thrust_n = tab["thrust_g"] / 1000.0 * G  # one motor, N
        self.omega = tab["rpm"] * 2 * math.pi / 60.0  # rad/s
        self.torque = tab["torque_nm"]
        self.current = tab["current_a"]
        if np.any(np.diff(self.thrust_n) <= 0):
            raise ValueError("thrust table must increase with throttle")

        # --- mass ---------------------------------------------------------
        self.auw = float(c["mass"]["auw_kg"])
        self.n_motors = 4  # quad X (airframe.frame)
        self.weight_n = self.auw * G

        # --- hover point from the datasheet -------------------------------
        # Each motor carries a quarter of the weight: T_h = AUW * g / 4.
        self.hover_thrust_n = self.weight_n / self.n_motors
        if not self.thrust_n[0] <= self.hover_thrust_n <= self.thrust_n[-1]:
            raise ValueError(f"hover thrust {self.hover_thrust_n:.1f} N is outside the datasheet table "
                             f"({self.thrust_n[0]:.1f}-{self.thrust_n[-1]:.1f} N): AUW out of range")
        # Linear interpolation between the two table rows around T_h.
        self.hover_t = float(np.interp(self.hover_thrust_n, self.thrust_n, self.t))
        self.hover_current_a = float(np.interp(self.hover_t, self.t, self.current))
        self.max_thrust_n = float(self.thrust_n[-1])
        self.thrust_to_weight = self.n_motors * self.max_thrust_n / self.weight_n

        # --- propeller constants (least squares over the whole table) -----
        # Static thrust T = kT * w^2  ->  kT = sum(T w^2) / sum(w^4)
        self.kT = float(np.sum(self.thrust_n * self.omega**2) / np.sum(self.omega**4))
        # Torque Q = kQ * T (torque per newton of thrust, metres)
        self.kQ_per_T = float(np.sum(self.torque * self.thrust_n) / np.sum(self.thrust_n**2))

        # --- rotor speed vs throttle in the sim ---------------------------
        # The Gazebo plugin can only map throttle to rotor speed with a
        # straight line: w(t) = a*t + b. The real curve bends, so the line is
        # pinned to the two points that matter: the hover point (so hover
        # throttle is right) and 100 % (so the motor limit is right).
        # "Equivalent" speeds are those that give the datasheet thrust with kT:
        #   w_h = sqrt(T_h / kT),  w_max = sqrt(T(100 %) / kT)
        self.w_hover = math.sqrt(self.hover_thrust_n / self.kT)
        self.w_max = math.sqrt(self.max_thrust_n / self.kT)
        t_max = float(self.t[-1])
        self.w_slope = (self.w_max - self.w_hover) / (t_max - self.hover_t)  # a
        self.w_at_zero = self.w_hover - self.w_slope * self.hover_t          # b

        # --- LiftDrag blade sizing (Gazebo's thrust model) ----------------
        sm = c["sim_model"]
        self.rho = float(sm["air_density_kg_m3"])
        self.prop_d = float(p["prop_diameter_m"])
        self.blades = int(p["blades_per_prop"])
        self.r_cp = sm["blade_cp_radius_fraction"] * self.prop_d / 2
        self.cla = float(sm["liftdrag_cla"])
        self.a0 = float(sm["liftdrag_a0_rad"])
        # A blade moving at speed v = w * r_cp with angle of attack a0 makes
        #   lift L = 0.5 * rho * v^2 * A * cla * a0
        # so the rotor thrust is T = blades * 0.5 * rho * r_cp^2 * A * cla * a0 * w^2.
        # Matching T = kT * w^2 gives the blade area:
        self.blade_area = self.kT / (self.blades * 0.5 * self.rho * self.r_cp**2 * self.cla * self.a0)
        # Drag D = 0.5 rho v^2 A cda a0 acts at r_cp, so torque/thrust = r_cp * cda / cla.
        # Matching Q = kQ_per_T * T gives:
        self.cda = self.cla * self.kQ_per_T / self.r_cp
        self.torque_limit = sm["rotor_torque_limit_factor"] * float(self.torque[-1])

        # --- motor positions (quad X, ArduPilot motor order) --------------
        # Arm length from the centre: L = diagonal / 2; on the x and y axes
        # each motor sits at L / sqrt(2).
        self.diagonal = float(c["airframe"]["motor_diagonal_m"])
        arm = self.diagonal / 2 / math.sqrt(2)
        # (x fwd, y left, z up, spin): +1 = CCW seen from above, -1 = CW
        self.motors = [(+arm, -arm, 0.0, +1),   # motor 1 front-right CCW
                       (-arm, +arm, 0.0, +1),   # motor 2 rear-left  CCW
                       (+arm, +arm, 0.0, -1),   # motor 3 front-left CW
                       (-arm, -arm, 0.0, -1)]   # motor 4 rear-right CW
        self.adjacent_motor_gap = self.diagonal / math.sqrt(2)
        self.prop_overlap = self.prop_d - self.adjacent_motor_gap
        # Smallest circle around the drone seen from above, whatever its yaw:
        # motor diagonal / 2 + prop radius (derived; 0.74 m for the built drone).
        self.footprint_radius = self.diagonal / 2 + self.prop_d / 2

        self._mass_layout()

    # ----------------------------------------------------------------------
    def _mass_layout(self):
        """Mass and inertia from simple parts. Formulas (about a part's own centre):
          box  w x d x h, mass m:  Ixx = m(d^2+h^2)/12, Iyy = m(w^2+h^2)/12, Izz = m(w^2+d^2)/12
          point mass m at offset (x,y,z) from a reference point (parallel axis):
                Ixx += m(y^2+z^2),  Iyy += m(x^2+z^2),  Izz += m(x^2+y^2)
          thin rod length l, mass m, spinning about its middle:  I = m l^2 / 12
        """
        c = self.cfg
        p = c["propulsion"]
        sm = c["sim_model"]
        self.prop_mass = float(p["prop_mass_kg"])
        self.motor_wo_prop = float(p["motor_with_prop_kg"]) - self.prop_mass
        self.battery = float(c["mass"]["battery_kg"])
        self.imu_link_mass = float(sm["imu_link_mass_kg"])
        # The kits are separate Gazebo models held by detachable joints (Phase 5),
        # so their mass comes out of the rest box: total with all kits = AUW.
        self.payload = Payload(c)
        self.rest = (self.auw - self.battery - self.n_motors * float(p["motor_with_prop_kg"])
                     - self.payload.total_mass)
        if self.rest <= 0:
            raise ValueError("AUW is less than battery + motors + kits")
        w, d = c["airframe"]["centre_plate_m"]
        h = float(c["mass"]["rest_box_height_m"])
        self.rest_box = (float(w), float(d), h)

        # The IMU link and the 4 prop links are separate links in Gazebo, so
        # the IMU's mass comes out of the rest box; the total is exactly the AUW.
        rb = self.rest - self.imu_link_mass
        # Parts on the body ("base_link"): (name, mass, position, own inertia diag)
        parts = [("rest of aircraft (box)", rb, (0.0, 0.0, 0.0),
                  (rb * (d**2 + h**2) / 12, rb * (w**2 + h**2) / 12, rb * (w**2 + d**2) / 12)),
                 ("battery (point)", self.battery, tuple(c["mass"]["battery_position_m"]), (0.0, 0.0, 0.0))]
        for i, (x, y, z, _) in enumerate(self.motors, 1):
            parts.append((f"motor {i} without prop (point)", self.motor_wo_prop, (x, y, z), (0.0, 0.0, 0.0)))
        self.base_mass = sum(m for _, m, _, _ in parts)
        self.parts = parts
        com = np.sum([m * np.array(pos) for _, m, pos, _ in parts], axis=0) / self.base_mass
        I = np.zeros(3)
        for _, m, pos, Iown in parts:
            dx, dy, dz = np.array(pos) - com
            I += np.array(Iown) + m * np.array([dy**2 + dz**2, dx**2 + dz**2, dx**2 + dy**2])
        self.base_com = tuple(float(v) for v in com)
        self.base_inertia = tuple(float(v) for v in I)

        # Prop as a thin rod of length D spinning about z: Izz = Iyy = m D^2 / 12.
        rod = self.prop_mass * self.prop_d**2 / 12
        # Along the rod's own axis a thin rod has ~0 inertia; the physics engine
        # needs a positive value, so use the fraction from sim_model.
        self.prop_inertia = (rod * sm["prop_axial_inertia_fraction"], rod, rod)

        # Whole aircraft about the body centre (for the learning note).
        Iall = np.array(self.base_inertia) + self.base_mass * np.array(
            [com[1]**2 + com[2]**2, com[0]**2 + com[2]**2, com[0]**2 + com[1]**2])
        for x, y, z, _ in self.motors:
            Iall += np.array(self.prop_inertia) + self.prop_mass * np.array([y**2 + z**2, x**2 + z**2, x**2 + y**2])
        self.total_inertia = tuple(float(v) for v in Iall)

    # ----------------------------------------------------------------------
    def sim_thrust_n(self, t):
        """Static thrust one sim motor makes at throttle t: kT * (a t + b)^2."""
        w = self.w_slope * np.asarray(t) + self.w_at_zero
        return self.kT * w**2

    def thrust_at(self, t):
        """Datasheet thrust at throttle t (linear interpolation), N."""
        return float(np.interp(t, self.t, self.thrust_n))

    def ardupilot_curve(self, spin_min, spin_max):
        """Fit ArduPilot's thrust curve MOT_THST_EXPO to the datasheet.

        ArduPilot models thrust (as a fraction of the thrust at spin_max) as
            f = (1 - e) * a + e * a^2,   a = (t - spin_min) / (spin_max - spin_min)
        Least squares for e over the table rows between spin_min and spin_max:
            f - a = e (a^2 - a)  ->  e = sum((a^2 - a)(f - a)) / sum((a^2 - a)^2)
        Hover: MOT_THST_HOVER = f(a_hover) on the fitted curve, so ArduPilot's
        first guess lands on the datasheet hover throttle.
        """
        keep = (self.t >= spin_min) & (self.t <= spin_max)
        a = (self.t[keep] - spin_min) / (spin_max - spin_min)
        f = self.thrust_n[keep] / self.thrust_at(spin_max)
        e = float(np.sum((a**2 - a) * (f - a)) / np.sum((a**2 - a) ** 2))
        a_h = (self.hover_t - spin_min) / (spin_max - spin_min)
        hover = (1 - e) * a_h + e * a_h**2
        resid = float(np.max(np.abs((1 - e) * a + e * a**2 - f)))
        return {"expo": e, "hover": hover, "max_fit_error": resid, "rows": int(keep.sum())}


class Payload:
    """Kit pod (Phase 5): kit slots under the drone, from drone.yaml `payload`
    and mission.yaml `kit`. Slot k's centre, in the body frame (x fwd, y left, z up):
        layers stack downward from pod_top; within a layer kits sit side by side;
        each step = kit size + pod_gap. Slot 0 is in the bottom layer (released first).
    """

    def __init__(self, cfg=None, mission=None):
        c = (cfg or load_yaml("config/drone.yaml"))["payload"]
        k = (mission or load_yaml("config/mission.yaml"))["kit"]
        self.count = int(k["count_per_drone"])
        self.size = tuple(float(v) for v in k["size_m"])
        self.kit_mass = float(k["mass_kg"])
        self.total_mass = self.count * self.kit_mass
        nx, ny, nz = (int(v) for v in c["pod_layout"])
        if nx * ny * nz != self.count:
            raise ValueError(f"pod_layout {c['pod_layout']} holds {nx * ny * nz} kits, kit.count_per_drone is {self.count}")
        gap = float(c["pod_gap_m"])
        top = np.array(c["pod_top_m"], float)
        sx, sy, sz = self.size
        slots = []
        for layer in reversed(range(nz)):            # bottom layer first
            z = top[2] - gap - sz / 2 - layer * (sz + gap)
            for ix in range(nx):
                for iy in range(ny):
                    x = top[0] + (ix - (nx - 1) / 2) * (sx + gap)
                    y = top[1] + (iy - (ny - 1) / 2) * (sy + gap)
                    slots.append((float(x), float(y), float(z)))
        self.slots = slots
        self.first_servo = int(c["first_servo"])
        self.closed_pwm = int(c["closed_pwm"])
        self.release_pwm = int(c["release_pwm"])

    def servo(self, k):
        return self.first_servo + k


class Camera:
    """Downward camera numbers derived from drone.yaml `camera` (Phase 4).

    Pinhole model with square pixels and the optical centre in the middle:
        sensor width  w_s = sensor_px[0] * pixel_size        (datasheet)
        HFOV          = 2 atan(w_s / (2 f))                  (unless hfov_deg is set)
        fx = fy       = W / (2 tan(HFOV / 2))   pixels, W = image width
        VFOV          = 2 atan(H / (2 fy))
        ground footprint at height h: 2 h tan(HFOV/2) x 2 h tan(VFOV/2)
    """

    def __init__(self, cfg=None):
        c = (cfg or load_yaml("config/drone.yaml"))["camera"]
        self.sensor_width_m = c["sensor_px"][0] * c["pixel_size_um"] * 1e-6
        self.focal_m = c["focal_length_mm"] * 1e-3
        if c.get("hfov_deg") is not None:
            self.hfov = math.radians(float(c["hfov_deg"]))
            self.hfov_source = "measured (drone.yaml hfov_deg)"
        else:
            self.hfov = 2 * math.atan(self.sensor_width_m / (2 * self.focal_m))
            self.hfov_source = "datasheet-derived"
        self.width, self.height = (int(v) for v in c["image_px"])
        self.fps = float(c["fps"])
        self.fx = self.width / (2 * math.tan(self.hfov / 2))
        self.fy = self.fx
        self.cx, self.cy = self.width / 2, self.height / 2
        self.vfov = 2 * math.atan(self.height / (2 * self.fy))
        self.mount = tuple(float(v) for v in c["mount_position_m"])
        self.pitch_down = math.radians(float(c["mount_pitch_down_deg"]))

    def footprint(self, h):
        return 2 * h * math.tan(self.hfov / 2), 2 * h * math.tan(self.vfov / 2)

    def gsd(self, h):
        """Ground sample distance at height h: metres of ground per pixel = h / fx."""
        return h / self.fx


def main():
    d = Drone()
    g = lambda n: n / G * 1000  # N -> grams-force
    print(f"AUW {d.auw} kg -> {g(d.hover_thrust_n):.0f} g per motor at hover")
    print(f"Datasheet hover throttle {d.hover_t * 100:.1f} %  (~{d.hover_current_a:.1f} A per motor, "
          f"{4 * d.hover_current_a:.0f} A total)")
    print(f"Max thrust {4 * g(d.max_thrust_n) / 1000:.2f} kg total, thrust/weight {d.thrust_to_weight:.2f}")
    print(f"kT {d.kT:.4e} N/(rad/s)^2   torque/thrust {d.kQ_per_T:.4f} m")
    print(f"Sim rotor speed w = {d.w_slope:.1f} * t + {d.w_at_zero:.1f} rad/s "
          f"(hover {d.w_hover:.1f}, max {d.w_max:.1f})")
    print(f"LiftDrag: r_cp {d.r_cp:.4f} m, blade area {d.blade_area:.5f} m^2, cda {d.cda:.4f}, "
          f"torque limit {d.torque_limit:.2f} N m")
    print(f"Motor gap {d.adjacent_motor_gap * 1000:.0f} mm vs prop {d.prop_d * 1000:.0f} mm "
          f"(overlap {d.prop_overlap * 1000:.0f} mm)")
    print("Mass layout (body link):")
    for n, m, pos, _ in d.parts:
        print(f"  {n:32s} {m:6.3f} kg at {tuple(round(v, 3) for v in pos)}")
    print(f"  body {d.base_mass:.3f} kg + 4 props {4 * d.prop_mass:.3f} + imu {d.imu_link_mass} = "
          f"{d.base_mass + 4 * d.prop_mass + d.imu_link_mass:.3f} kg")
    print(f"Body inertia (about its CoM) Ixx Iyy Izz = {', '.join(f'{v:.4f}' for v in d.base_inertia)} kg m^2")
    print(f"Whole aircraft inertia = {', '.join(f'{v:.4f}' for v in d.total_inertia)} kg m^2")
    print("Sim vs datasheet thrust (g):")
    for t, T in zip(d.t, d.thrust_n):
        print(f"  {t * 100:5.0f} %  datasheet {g(T):6.0f}  sim {g(d.sim_thrust_n(t)):6.0f}  "
              f"({(d.sim_thrust_n(t) - T) / T * 100:+5.1f} %)")
    pl = d.payload
    print(f"Payload: {pl.count} kits x {pl.kit_mass} kg = {pl.total_mass:.2f} kg (in the AUW); "
          f"lowest kit centre z = {min(z for _, _, z in pl.slots):.3f} m; servos "
          f"SERVO{pl.servo(0)}-SERVO{pl.servo(pl.count - 1)}")
    cam = Camera()
    fw, fh = cam.footprint(30)
    print(f"Camera: {cam.width}x{cam.height} @ {cam.fps:g} fps, HFOV {math.degrees(cam.hfov):.2f} deg "
          f"({cam.hfov_source}), VFOV {math.degrees(cam.vfov):.2f} deg, fx {cam.fx:.1f} px")
    print(f"  at 30 m: footprint {fw:.1f} x {fh:.1f} m, {cam.gsd(30) * 100:.2f} cm/pixel")


if __name__ == "__main__":
    main()
