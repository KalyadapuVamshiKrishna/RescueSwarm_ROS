#!/usr/bin/env python3
"""Phase 1 fault demo: switch the simulated GPS off while hovering.

SIM_SPEC Phase 1: "Demo one fault (simulated GPS off mid-hover; find the
parameter for this ArduPilot version with param show SIM_GPS*) and explain
what the EKF and failsafe did."

Talks to SITL directly with pymavlink (no MAVROS: this is about ArduPilot's
own behaviour). Steps:
  1. start SITL (built-in physics), list SIM_GPS* params (= MAVProxy `param show SIM_GPS*`)
  2. read the failsafe settings that decide the reaction (FS_EKF_ACTION, FS_EKF_THRESH)
  3. GUIDED, arm, take off to the Phase 1 test height, hover
  4. set SIM_GPS1_ENABLE = 0 and record 60 s: messages, mode changes,
     EKF status flags, altitude, and the gap between where the EKF thinks the
     drone is and where SITL really has it (SIMSTATE = sim ground truth;
     allowed here because this is a sim tool, not drone code)
  5. land if still flying, stop SITL, write results/phase1/gps_fault_<time>/report.txt

    source env.sh && python tools/phase1_gps_fault_demo.py
"""
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml
from pymavlink import mavutil

ROOT = Path(os.environ.get("RS_PROJECT_ROOT", Path(__file__).resolve().parents[1]))
WATCH_S = 60          # how long to watch after the GPS goes off (demo length)
EKF_FLAGS = {         # EKF_STATUS_REPORT.flags bits we care about
    "attitude": 1, "vel_horiz": 2, "pos_horiz_rel": 8, "pos_horiz_abs": 16, "const_pos_mode": 128, "gps_glitch": 32768,
}


def main():
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    test = yaml.safe_load(open(ROOT / "config/tests/phase1.yaml"))
    d = sim["drones"][test["drone"]]
    ap = ROOT / sim["ardupilot"]["dir"]
    alt = float(test["takeoff_alt_m"])
    out = ROOT / "results/phase1" / time.strftime("gps_fault_%Y%m%d_%H%M%S")
    out.mkdir(parents=True)
    rep = open(out / "report.txt", "w")
    t_start = time.time()

    def log(msg):
        line = f"[{time.time() - t_start:6.1f}s] {msg}"
        print(line, flush=True)
        rep.write(line + "\n")

    sitl = subprocess.Popen(
        [str(ap / "build/sitl/bin/arducopter"), "--model", "+", "--speedup", "1", "--slave", "0",
         "--defaults", str(ap / "Tools/autotest/default_params/copter.parm"), "--sysid", str(d["sysid"]),
         "--sim-address=127.0.0.1", "-I", str(d["sitl_instance"])],
        cwd=out, stdout=open(out / "sitl.log", "w"), stderr=subprocess.STDOUT, start_new_session=True,
        env={**os.environ, "RS_PROJECT_ROOT": str(ROOT)})
    try:
        time.sleep(2)
        m = mavutil.mavlink_connection(f"tcp:127.0.0.1:{d['mavlink_tcp_port']}", source_system=255)
        m.wait_heartbeat(timeout=30)
        m.mav.request_data_stream_send(m.target_system, m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL,
                                       int(sim["mavros"]["stream_rate_hz"]), 1)

        def get_param(name):
            m.mav.param_request_read_send(m.target_system, m.target_component, name.encode(), -1)
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=5)
            while msg and msg.param_id != name:
                msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=5)
            return msg.param_value if msg else None

        # 1. param show SIM_GPS*  (fetch the full list, keep the SIM_GPS ones)
        m.mav.param_request_list_send(m.target_system, m.target_component)
        params, t0 = {}, time.time()
        while time.time() - t0 < 30:
            msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
            if msg is None:
                break
            params[msg.param_id] = msg.param_value
            if len(params) >= msg.param_count:
                break
        gps = {k: v for k, v in sorted(params.items()) if k.startswith("SIM_GPS")}
        log(f"param show SIM_GPS*: {len(gps)} params; on/off switches: "
            + ", ".join(f"{k}={v:g}" for k, v in gps.items() if k.endswith("_ENABLE")))
        (out / "sim_gps_params.txt").write_text("\n".join(f"{k} {v:g}" for k, v in gps.items()) + "\n")

        # 2. what decides the reaction
        fs = {n: get_param(n) for n in ("FS_EKF_ACTION", "FS_EKF_THRESH", "EK3_SRC1_POSXY", "GPS1_TYPE")}
        log("failsafe/EKF settings: " + ", ".join(f"{k}={v:g}" for k, v in fs.items() if v is not None))

        # 3. take off and hover
        t0 = time.time()
        while time.time() - t0 < 120:
            m.set_mode("GUIDED")
            m.arducopter_arm()
            if m.recv_match(type="HEARTBEAT", blocking=True, timeout=3) and m.motors_armed():
                break
            time.sleep(2)
        m.motors_armed_wait()
        m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                                0, 0, 0, 0, 0, 0, 0, alt)
        while True:
            msg = m.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
            if msg and msg.relative_alt / 1000 >= alt - test["alt_tolerance_m"]:
                break
        log(f"hovering at {msg.relative_alt / 1000:.1f} m in GUIDED; now switching the GPS off")
        time.sleep(5)

        # 4. GPS off
        m.mav.param_set_send(m.target_system, m.target_component, b"SIM_GPS1_ENABLE", 0,
                             mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        t_off = time.time()
        mode, flags, est, truth, max_err, last_alt = None, None, None, None, 0.0, None
        landed_at = None
        while time.time() - t_off < WATCH_S:
            msg = m.recv_match(blocking=True, timeout=1)
            if msg is None:
                continue
            ty = msg.get_type()
            dt = f"+{time.time() - t_off:5.1f}s after GPS off"
            if ty == "STATUSTEXT":
                log(f"{dt}  ArduPilot says: {msg.text}")
            elif ty == "HEARTBEAT" and msg.get_srcSystem() == m.target_system and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                mname = mavutil.mode_string_v10(msg)
                if mname != mode:
                    if mode is not None:
                        log(f"{dt}  MODE {mode} -> {mname}")
                    mode = mname
                if not (msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED) and landed_at is None:
                    landed_at = time.time() - t_off
                    log(f"{dt}  DISARMED (on the ground)")
            elif ty == "EKF_STATUS_REPORT":
                f = {k for k, b in EKF_FLAGS.items() if msg.flags & b}
                if f != flags:
                    log(f"{dt}  EKF flags now: {', '.join(sorted(f)) or 'none'} (pos variance {msg.pos_horiz_variance:.2f})")
                    flags = f
            elif ty == "GLOBAL_POSITION_INT":
                est = (msg.lat / 1e7, msg.lon / 1e7)
                last_alt = msg.relative_alt / 1000
            elif ty == "SIMSTATE":
                truth = (msg.lat / 1e7, msg.lng / 1e7)
            if est and truth:
                err = math.hypot((est[0] - truth[0]) * 111320,
                                 (est[1] - truth[1]) * 111320 * math.cos(math.radians(truth[0])))
                max_err = max(max_err, err)
        log(f"after {WATCH_S} s: mode {mode}, altitude {last_alt:.1f} m, "
            f"largest gap between EKF estimate and true position {max_err:.1f} m, "
            f"{'landed and disarmed at +%.0f s' % landed_at if landed_at else 'still flying'}")

        # 5. bring it down if needed
        if landed_at is None:
            m.set_mode("LAND")
            m.motors_disarmed_wait()
            log("landed with LAND mode after the demo")
    finally:
        os.killpg(sitl.pid, signal.SIGTERM)
        sitl.wait(10)
        rep.close()
    print(f"Report: {out / 'report.txt'}")


if __name__ == "__main__":
    if "RS_PROJECT_ROOT" not in os.environ:
        sys.exit("Run `source env.sh` first.")
    main()
