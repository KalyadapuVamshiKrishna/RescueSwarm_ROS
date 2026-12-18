#!/usr/bin/env python3
"""drone.yaml -> ArduPilot parameter files (SIM_SPEC Phase 2).

Writes two files so the sim/real boundary stays visible:
  generated/params/rs_quad.parm      the aircraft: frame, motors, thrust curve,
                                     hover estimate, battery size, speed limits.
                                     The same values belong on the real Pixhawks.
  generated/params/rs_<drone>.parm   per-aircraft safety settings: the RTL height is the
                                     drone's own altitude layer (also for the real Pixhawk
                                     of that drone).
  generated/params/sim_<drone>.parm  SITL-only settings (simulated battery,
                                     SITL's battery monitor, AutoTune gains
                                     found for the sim model).
SITL loads: copter.parm (ArduPilot's SITL defaults), then rs_quad.parm, then
rs_<drone>.parm, then sim_<drone>.parm; later files win.

    python tools/gen_params.py --drone drone1
"""
import argparse
import sys
from pathlib import Path

import numpy as np

import yaml

from drone_model import ROOT, Drone
from fsutil import write_if_changed

OUT = ROOT / "generated" / "params"


def fmt(rows):
    w = max(len(n) for n, _, _ in rows)
    return "".join(f"{n:<{w}}  {v:<10} # {why}\n" for n, v, why in rows)


def aircraft_params(d: Drone):
    c = d.cfg
    p = c["propulsion"]
    fl = c["flight_limits"]
    curve = d.ardupilot_curve(p["spin_min"], p["spin_max"])
    rows = [
        ("FRAME_CLASS", 1, "quad (drone.yaml airframe.frame: quad_x)"),
        ("FRAME_TYPE", 1, "X"),
        ("MOT_PWM_MIN", p["pwm_min_us"], "Hobbywing ESC pulse range (datasheet)"),
        ("MOT_PWM_MAX", p["pwm_max_us"], "Hobbywing ESC pulse range (datasheet)"),
        ("MOT_SPIN_ARM", p["spin_arm"], "ArduPilot default"),
        ("MOT_SPIN_MIN", p["spin_min"], "ArduPilot default"),
        ("MOT_SPIN_MAX", p["spin_max"], "ArduPilot default"),
        ("MOT_THST_EXPO", round(curve["expo"], 3),
         f"least-squares fit of ArduPilot's thrust curve to the datasheet ({curve['rows']} rows, "
         f"max error {curve['max_fit_error'] * 100:.1f} % of max thrust)"),
        ("MOT_THST_HOVER", round(curve["hover"], 3),
         f"datasheet hover throttle {d.hover_t * 100:.1f} % at AUW {d.auw} kg, on the fitted curve "
         "(ArduPilot keeps learning it: MOT_HOVER_LEARN default)"),
        # Voltage compensation needs the pack's full/empty voltages (To confirm).
        ("MOT_BAT_VOLT_MAX", 0, "compensation off until the 6S Li-ion voltages are confirmed"),
        ("MOT_BAT_VOLT_MIN", 0, "compensation off until the 6S Li-ion voltages are confirmed"),
        # With MOT_SAFE_DISARM 0 a disarmed copter still outputs MOT_PWM_MIN; in
        # the sim that spins the rotors (the straight-line speed map is not 0
        # at 1100 us). 1 = no output while disarmed, the DroneCAN norm anyway.
        ("MOT_SAFE_DISARM", 1, "(proposed) no motor output while disarmed"),
        ("BATT_CAPACITY", c["battery"]["capacity_mah"], "Revogreen 6S 22000 mAh (confirmed)"),
        ("BATT_LOW_VOLT", c["battery"]["low_voltage_v"], "V, RTL at or below this (Vamshi 2026-12-17: 19 V)"),
        ("BATT_FS_LOW_ACT", 2, "2 = RTL when BATT_LOW_VOLT is reached (Vamshi 2026-12-17)"),
        ("WPNAV_SPD", fl["wp_speed_ms"], "m/s, ArduPilot default (Vamshi: defaults for now)"),
        ("WPNAV_SPD_UP", fl["climb_speed_ms"], "m/s, ArduPilot default"),
        ("WPNAV_SPD_DN", fl["descent_speed_ms"], "m/s, ArduPilot default"),
        ("WPNAV_ACC", fl["wp_accel_mss"], "m/s^2, ArduPilot default"),
    ]
    return rows, curve


def initial_tuning_params(d: Drone):
    """ArduPilot's recommended starting values for our prop size (drone.yaml tuning)."""
    tu = d.cfg["tuning"]
    prop_in = d.prop_d / 0.0254  # metres -> inches

    def by_prop(name):
        table = tu["doc_by_prop_in"][name]
        xs = sorted(table)
        return float(np.interp(prop_in, xs, [table[x] for x in xs]))  # holds end values outside

    gyro = by_prop("gyro_filter_hz")
    src = f"ArduPilot setting-up-for-tuning, {prop_in:.0f} in props"
    rows = [("INS_GYRO_FILTER", round(gyro), src),
            ("INS_ACCEL_FILTER", tu["accel_filter_hz"], "ArduPilot setting-up-for-tuning"),
            ("ATC_ACC_R_MAX", round(by_prop("acc_rp_max_degss")), src + " (linear between table rows)"),
            ("ATC_ACC_P_MAX", round(by_prop("acc_rp_max_degss")), src + " (linear between table rows)"),
            ("ATC_ACC_Y_MAX", round(by_prop("acc_y_max_degss")), src + " (linear between table rows)")]
    for n in ("ATC_RAT_RLL_FLTD", "ATC_RAT_RLL_FLTT", "ATC_RAT_PIT_FLTD", "ATC_RAT_PIT_FLTT", "ATC_RAT_YAW_FLTT"):
        rows.append((n, round(gyro / 2, 1), "INS_GYRO_FILTER / 2 (ArduPilot setting-up-for-tuning)"))
    rows += [("ATC_RAT_YAW_FLTE", tu["rate_yaw_flte_hz"], "ArduPilot setting-up-for-tuning"),
             ("AUTOTUNE_AXES", tu["autotune_axes"], "ArduPilot default: roll, pitch, yaw"),
             ("AUTOTUNE_AGGR", tu["autotune_aggressiveness"], "ArduPilot default")]
    return rows


def autotune_params():
    """Gains found by tools/autotune_sim.py --save (config/tuning_sim.yaml), if any."""
    f = ROOT / "config" / "tuning_sim.yaml"
    if not f.exists():
        return []
    t = yaml.safe_load(open(f))
    why = f"AutoTune in sim, {t['source']['run']} (AUW {t['source']['auw_kg']} kg)"
    return [(n, v, why) for n, v in t["gains"].items()]


def sim_params(d: Drone):
    b = d.cfg["battery"]
    return [
        ("BATT_MONITOR", 4, "SITL's simulated voltage + current sensor (real monitor: To confirm)"),
        ("SIM_BATT_VOLTAGE", b["nominal_v"], "6S nominal (confirmed); the datasheet table is at 23 V"),
        ("SIM_BATT_CAP_AH", b["capacity_mah"] / 1000, "22 Ah (confirmed)"),
    ]


def safety_params(drone_name, sim, mission):
    """Per-aircraft failsafe heights (docs/SAFETY.md). ArduPilot's RTL flies home at
    max(current height, RTL_ALT_M) and never descends on the way (4.7.3 mode_rtl.cpp), so
    RTL_ALT_M = the drone's search layer keeps a returning drone on its own layer, also when
    the Jetson is dead. Layer = search.altitude_m + index in config/sim.yaml `drones` x
    coordination.search_altitude_stagger_m: the same order the GCS uses for its layers."""
    i = list(sim["drones"]).index(drone_name)
    base = float(mission["search"]["altitude_m"])
    stagger = float(mission["coordination"]["search_altitude_stagger_m"])
    layer = base + i * stagger
    return [("RTL_ALT_M", round(layer, 1),
             f"m, {drone_name}'s layer = {base:g} + {i} x {stagger:g} (search.altitude_m + index x stagger); "
             "RTL climbs to it before flying home"),
            ("RTL_CONE_SLOPE", mission["safety"]["rtl_cone_slope"],
             "0 = no cone: near home RTL still climbs to its own layer (default 3 caps the climb near home)")]


def generate(drone_name: str, out_dir=None):
    """Write the three parameter files into out_dir (default generated/params; a parallel run
    uses its own folder). Returns (rs_quad.parm, sim_<drone>.parm, thrust-curve fit);
    rs_<drone>.parm sits next to them."""
    out = Path(out_dir) if out_dir else OUT
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    if drone_name not in sim["drones"]:
        sys.exit(f"{drone_name} not in config/sim.yaml")
    d = Drone()
    rows, curve = aircraft_params(d)
    # Initial tuning values (ArduPilot docs, by prop size) are for the real
    # aircraft too. AutoTune gains found in the sim describe the SIM airframe
    # (its motors respond faster than real ones), so they go in the sim-only
    # file, which SITL loads last, and never into rs_quad.parm.
    rows += initial_tuning_params(d)
    head = "# GENERATED by tools/gen_params.py from config/drone.yaml. Do not edit.\n"
    air = out / "rs_quad.parm"
    write_if_changed(air, head + "# Aircraft parameters (also for the real Pixhawk 6C, ArduCopter 4.7.3)\n" + fmt(rows))
    mission = yaml.safe_load(open(ROOT / "config/mission.yaml"))
    own = out / f"rs_{drone_name}.parm"
    write_if_changed(own, head + f"# Safety parameters for {drone_name} (also for its real Pixhawk; docs/SAFETY.md)\n"
                   + fmt(safety_params(drone_name, sim, mission)))
    simf = out / f"sim_{drone_name}.parm"
    write_if_changed(simf, head + f"# SITL-only parameters for {drone_name}\n" + fmt(sim_params(d) + autotune_params()))
    return air, simf, curve


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--drone", default="drone1")
    args = ap.parse_args()
    air, simf, _ = generate(args.drone)
    for f in (air, OUT / f"rs_{args.drone}.parm", simf):
        print(f"wrote {f.relative_to(ROOT)}")
        print(f.read_text())


if __name__ == "__main__":
    main()
