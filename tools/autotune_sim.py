#!/usr/bin/env python3
"""Run ArduPilot AutoTune on the generated sim drone (no ROS).

Follows ardupilot.org/copter/docs/autotune.html:
  1. start Gazebo + SITL with the current generated params (sim_gazebo.py)
  2. take off in GUIDED to alt_m, switch to AltHold with all sticks centred
     (RC override 1500 on channels 1-4: "sticks exactly in the middle")
  3. switch to AUTOTUNE, wait for "AutoTune: Success" (all AUTOTUNE_AXES)
  4. throttle low while still in AUTOTUNE: it descends, lands and disarms,
     which is how ArduPilot saves the new gains
  5. read all ATC_* params before and after; the changed ones are the tune

    source env.sh && python tools/autotune_sim.py           # report only
    python tools/autotune_sim.py --save                     # also write config/tuning_sim.yaml

Re-run with --save after any drone.yaml change (mass, size, motors), then
regenerate params. Gains tuned in sim are a starting point for the real
drones, not a replacement for tuning them.
Output: results/tuning/autotune_<time>/ (report.txt, gains.yaml, sitl/logs/*.BIN)
"""
import argparse
import os
import sys
import time

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_params  # noqa: E402
import sim_gazebo  # noqa: E402
from drone_model import ROOT, Drone  # noqa: E402
from mav_flight import Flight  # noqa: E402
from pymavlink import mavutil  # noqa: E402

GCS_SYSID = 255  # ArduPilot's default ground-station id; RC overrides are only accepted from it


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--save", action="store_true", help="write the tuned gains to config/tuning_sim.yaml")
    ap.add_argument("--from-initial", action="store_true",
                    help="ignore an existing config/tuning_sim.yaml and start from the initial values")
    args = ap.parse_args()
    if "RS_PROJECT_ROOT" not in os.environ:
        sys.exit("Run `source env.sh` first.")
    cfg = yaml.safe_load(open(ROOT / "config/tests/autotune.yaml"))
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    drone = cfg["drone"]
    tmo = cfg["timeouts_s"]
    d = Drone()
    out = ROOT / "results" / "tuning" / time.strftime("autotune_%Y%m%d_%H%M%S")
    out.mkdir(parents=True)
    rep = open(out / "report.txt", "w")
    t_start = time.time()

    def log(msg):
        line = f"[{time.time() - t_start:7.1f}s] {msg}"
        print(line, flush=True)
        rep.write(line + "\n")
        rep.flush()

    tuning_file = ROOT / "config" / "tuning_sim.yaml"
    hidden = None
    if args.from_initial and tuning_file.exists():
        hidden = tuning_file.with_suffix(".yaml.off")
        tuning_file.rename(hidden)
    try:
        procs = sim_gazebo.start(drone, out)
    finally:
        if hidden:
            hidden.rename(tuning_file)
    log(f"AutoTune, {drone}, AUW {d.auw} kg -> {out}")
    # Roll, pitch, throttle, yaw. Throttle starts low: ArduPilot refuses to arm
    # with the throttle stick up ("Throttle (RC3) is not neutral").
    rc = [cfg["rc_centre_us"], cfg["rc_centre_us"], cfg["rc_throttle_arm_us"], cfg["rc_centre_us"]]
    last_rc = [0.0]
    success = False
    try:
        time.sleep(2)
        f = Flight(f"tcp:127.0.0.1:{sim['drones'][drone]['gcs_tcp_port']}", int(sim["mavros"]["stream_rate_hz"]),
                   log, source_system=GCS_SYSID)

        def send_rc(_ty=None, _msg=None):
            if time.time() - last_rc[0] >= cfg["rc_override_period_s"]:
                f.m.mav.rc_channels_override_send(f.m.target_system, f.m.target_component, *rc, 0, 0, 0, 0)
                last_rc[0] = time.time()

        f.wait(lambda: f.rel_alt() is not None, 60, "telemetry", on_msg=send_rc)
        before = {k: v for k, v in f.param_list().items() if k.startswith(("ATC_", "AUTOTUNE_", "INS_GYRO"))}
        log(f"read {len(before)} ATC_/AUTOTUNE_ params before tuning")

        # take off (GUIDED), same retry logic as the Phase 2 test
        end = time.time() + tmo["ready_to_arm"]
        while not f.armed():
            if time.time() > end:
                raise TimeoutError("could not arm")
            f.set_mode("GUIDED")
            f.m.arducopter_arm()
            try:
                f.wait(f.armed, 3, "armed", on_msg=send_rc)
            except TimeoutError:
                continue
            f.last.pop("COMMAND_ACK", None)
            f.m.mav.command_long_send(f.m.target_system, f.m.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                                      0, 0, 0, 0, 0, 0, 0, cfg["alt_m"])
            try:
                f.wait(lambda: "COMMAND_ACK" in f.last, 3, "takeoff ack", on_msg=send_rc)
                if f.last["COMMAND_ACK"].result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                    f.wait(lambda: not f.armed(), 15, "auto-disarm", on_msg=send_rc)
            except TimeoutError:
                pass
        f.wait(lambda: f.rel_alt() >= cfg["alt_m"] - 0.5, tmo["climb"], f"{cfg['alt_m']} m", on_msg=send_rc)
        log(f"at {f.rel_alt():.1f} m; AltHold, sticks centred")
        rc[2] = cfg["rc_centre_us"]  # mid throttle = hold height in AltHold
        f.run_for(2, send_rc)
        f.set_mode("ALT_HOLD")
        f.run_for(5, send_rc)
        f.set_mode("AUTOTUNE")
        log("AUTOTUNE engaged")

        def on_msg(ty, msg):
            nonlocal success
            send_rc()
            if ty == "STATUSTEXT" and msg.text.startswith("AutoTune: Success"):
                success = True
            # A multicopter AutoTune that gives up only says "...Determination Failed"
            # and then hovers forever, so treat that as the end too.
            if ty == "STATUSTEXT" and (msg.text.startswith("AutoTune: Failed") or "Determination Failed" in msg.text):
                raise RuntimeError(msg.text)

        f.wait(lambda: success, tmo["autotune"], "AutoTune: Success", on_msg=on_msg)
        log(f"AutoTune finished after {time.time() - t_start:.0f} s; landing in AUTOTUNE to save the gains")
        rc[2] = cfg["rc_throttle_land_us"]  # channel 3 = throttle
        f.wait(lambda: not f.armed(), tmo["land"], "land and disarm", on_msg=send_rc)
        log("disarmed in AUTOTUNE mode (gains saved)")
        after = {k: v for k, v in f.param_list().items() if k in before}
        changed = {k: round(float(after[k]), 6) for k in sorted(before) if abs(after[k] - before[k]) > 1e-7}
        log(f"{len(changed)} params changed:")
        for k, v in changed.items():
            log(f"  {k:20s} {before[k]:10.5g} -> {v:10.5g}")
        result = {"source": {"run": str(out.relative_to(ROOT)), "date": time.strftime("%Y-%m-%d"),
                             "auw_kg": d.auw, "aggressiveness": before.get("AUTOTUNE_AGGR"),
                             "axes": before.get("AUTOTUNE_AXES")},
                  "gains": changed}
        yaml.safe_dump(result, open(out / "gains.yaml", "w"), sort_keys=False)
        if args.save:
            with open(tuning_file, "w") as fh:
                fh.write("# GENERATED by tools/autotune_sim.py --save: ArduPilot AutoTune on the sim\n"
                         "# drone. gen_params.py writes them into the SIM-only sim_<drone>.parm (they\n"
                         "# describe the sim airframe, not the real one). Re-run after\n"
                         "# any drone.yaml change. A starting point for the real drones, not a substitute\n"
                         "# for tuning them.\n")
                yaml.safe_dump(result, fh, sort_keys=False)
            gen_params.generate(drone)
            log(f"saved {tuning_file.relative_to(ROOT)} and regenerated params")
    finally:
        sim_gazebo.stop(procs)
        rep.close()
    print(f"RESULT: {'tuned' if success else 'NOT tuned'}  ({out})")
    sys.exit(0 if success else 1)


if __name__ == "__main__":
    main()
