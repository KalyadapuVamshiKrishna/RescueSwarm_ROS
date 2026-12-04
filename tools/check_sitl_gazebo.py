#!/usr/bin/env python3
"""Phase 0 quick test: does our ArduPilot SITL fly an upstream iris in Gazebo, headless?

What it does (spec Section 5, Phase 0: "reuse ardupilot_gazebo if it passes a quick test"):
  1. Exports a clean copy of ardupilot_gazebo's upstream models/worlds (git HEAD)
     into generated/ (~/ardupilot_gazebo has local edits we must not depend on).
  2. Starts `gz sim -s` (server only, no GUI) with iris_runway.sdf.
  3. Starts our Copter SITL from third_party/ in JSON mode, talking to the
     ArduPilotPlugin on the Gazebo JSON port.
  4. Over MAVLink: waits for a heartbeat and for pre-arm checks to pass, then
     arms in GUIDED, climbs a few metres, lands, and disarms.
  5. Stops everything it started and writes a report to results/phase0/.

This is a test of the toolchain with the stock iris model, not of our drone:
the iris numbers below are ArduPilot's own test defaults, not RescueSwarm values.

Usage (from the project root, venv active or not):
    .venv/bin/python tools/check_sitl_gazebo.py
"""
import argparse
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HOME = Path.home()


def find_ardupilot() -> Path:
    cands = sorted((ROOT / "third_party").glob("ardupilot-Copter-*"))
    if not cands:
        sys.exit("No ArduPilot worktree in third_party/ (Phase 0 step 4).")
    return cands[-1]


def log(msg, fh):
    line = f"[{time.strftime('%H:%M:%S')}] {msg}"
    print(line, flush=True)
    fh.write(line + "\n")
    fh.flush()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    # Ports from SIM_SPEC Section 4, drone1 (SITL -I0).
    ap.add_argument("--mavlink", default="tcp:127.0.0.1:5760")
    ap.add_argument("--hop-alt", type=float, default=3.0, help="test climb height, m (toolchain test only)")
    ap.add_argument("--timeout", type=float, default=180.0, help="overall limit, s")
    ap.add_argument("--apg", default=str(HOME / "ardupilot_gazebo"), help="ardupilot_gazebo checkout")
    args = ap.parse_args()

    apdir = find_ardupilot()
    apg = Path(args.apg)
    out = ROOT / "results" / "phase0" / time.strftime("sitl_gazebo_%Y%m%d_%H%M%S")
    (out / "sitl").mkdir(parents=True, exist_ok=True)
    report = open(out / "report.txt", "w")
    log(f"ArduPilot: {apdir.name}  ardupilot_gazebo: {apg}  results: {out}", report)

    # 1. Clean upstream models/worlds.
    clean = ROOT / "generated" / "ardupilot_gazebo_upstream"
    clean.mkdir(parents=True, exist_ok=True)
    rev = subprocess.run(["git", "-C", str(apg), "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip()
    subprocess.run(f"git -C '{apg}' archive HEAD models worlds | tar -x -C '{clean}'", shell=True, check=True)
    log(f"Exported upstream models/worlds at ardupilot_gazebo {rev}", report)

    env = dict(os.environ)
    env["RS_PROJECT_ROOT"] = str(ROOT)  # lets scripts/cleanup.sh recognise our processes
    env["GZ_VERSION"] = "harmonic"
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(apg / "build")
    env["GZ_SIM_RESOURCE_PATH"] = f"{clean / 'models'}:{clean / 'worlds'}"

    procs = []

    def start(name, cmd, cwd):
        fh = open(out / f"{name}.log", "w")
        p = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=fh, stderr=subprocess.STDOUT, start_new_session=True)
        procs.append((name, p))
        log(f"started {name} (pid {p.pid}): {' '.join(cmd)}", report)
        return p

    def stop_all():
        for name, p in reversed(procs):
            if p.poll() is None:
                for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
                    try:
                        os.killpg(p.pid, sig)
                    except ProcessLookupError:
                        break
                    try:
                        p.wait(timeout=5)
                        break
                    except subprocess.TimeoutExpired:
                        continue
            log(f"stopped {name} (exit {p.poll()})", report)

    result = {}
    deadline = time.time() + args.timeout
    try:
        # 2. Gazebo, server only.
        start("gz_sim", ["gz", "sim", "-s", "-r", "-v", "3", "--headless-rendering", "iris_runway.sdf"], ROOT)
        time.sleep(8)

        # 3. SITL in JSON mode (what sim_vehicle.py -f gazebo-iris --model JSON does).
        defaults = ",".join(str(apdir / "Tools/autotest/default_params" / f) for f in ("copter.parm", "gazebo-iris.parm"))
        start("sitl", [str(apdir / "build/sitl/bin/arducopter"), "--model", "JSON", "--speedup", "1",
                       "--slave", "0", "--defaults", defaults, "--sim-address=127.0.0.1", "-I0"], out / "sitl")

        # 4. MAVLink checks.
        from pymavlink import mavutil
        m = None
        while time.time() < deadline and m is None:
            try:
                m = mavutil.mavlink_connection(args.mavlink, source_system=255, autoreconnect=False)
            except OSError:
                time.sleep(1)
        hb = m.wait_heartbeat(timeout=30)
        result["heartbeat"] = hb is not None
        log(f"heartbeat: {'yes' if hb else 'NO'}", report)
        if not hb:
            raise RuntimeError("no heartbeat from SITL")
        m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)

        # Pre-arm: wait until the PREARM_CHECK sensor bit is healthy.
        prearm_bit = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
        ok = False
        while time.time() < deadline and not ok:
            msg = m.recv_match(type=["SYS_STATUS", "STATUSTEXT"], blocking=True, timeout=5)
            if msg is None:
                continue
            if msg.get_type() == "STATUSTEXT":
                log(f"  SITL says: {msg.text}", report)
            elif msg.onboard_control_sensors_health & prearm_bit:
                ok = True
        result["prearm_ok"] = ok
        log(f"pre-arm checks passed: {ok}", report)
        if not ok:
            raise RuntimeError("pre-arm checks never passed")

        # Arm in GUIDED, take off, land.
        m.set_mode("GUIDED")
        m.arducopter_arm()
        m.motors_armed_wait()
        log("armed in GUIDED", report)
        m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                                0, 0, 0, 0, 0, 0, 0, args.hop_alt)
        max_alt = 0.0
        t0 = time.time()
        while time.time() - t0 < 30 and time.time() < deadline:
            msg = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
            if msg:
                max_alt = max(max_alt, msg.relative_alt / 1000.0)
                if max_alt >= 0.9 * args.hop_alt:
                    break
        result["climbed_m"] = round(max_alt, 2)
        log(f"climbed to {max_alt:.2f} m (target {args.hop_alt} m)", report)
        m.set_mode("LAND")
        landed = False
        t0 = time.time()
        while time.time() - t0 < 60 and time.time() < deadline:
            msg = m.recv_match(type="HEARTBEAT", blocking=True, timeout=5)
            if msg and msg.get_srcSystem() == m.target_system and not (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                landed = True
                break
        result["landed_and_disarmed"] = landed
        log(f"landed and disarmed: {landed}", report)
    except Exception as e:  # report, then clean up
        log(f"FAILED: {e}", report)
    finally:
        stop_all()

    # 5. Nothing of ours may be left running (spec Phase 8 rule, checked from day one).
    left = subprocess.run(["bash", str(ROOT / ".claude/skills/rescueswarm-sim/scripts/cleanup.sh"), "--list"],
                          capture_output=True, text=True, env=env).stdout
    result["no_leftovers"] = "No leftover" in left
    log("leftover check:\n" + left.strip(), report)

    passed = (result.get("heartbeat") and result.get("prearm_ok") and result.get("landed_and_disarmed")
              and result.get("climbed_m", 0) >= 0.9 * args.hop_alt and result["no_leftovers"])
    log(f"RESULT: {'PASS' if passed else 'FAIL'} {result}", report)
    report.close()
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()
