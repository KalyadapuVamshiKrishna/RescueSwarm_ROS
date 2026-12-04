#!/usr/bin/env python3
"""Phase 2 acceptance test (SIM_SPEC Section 5, Phase 2 "Done when").

Starts the generated drone in Gazebo + SITL (tools/sim_gazebo.py), flies it
with pymavlink on the drone's test port, and checks:
  1. hover throttle: mean motor PWM over the hover, as % of the ESC range
     (1100-1940 us, the datasheet's throttle), vs the datasheet prediction
  2. 60 s hover drift (true position, no wind) under the limit
  3. 5 m step north in GUIDED: overshoot under the limit, settles into the
     band and never leaves it (no oscillation); plot saved
Then lands, stops everything and checks nothing it started is left.

"True position" is SITL's SIM_STATE message, which in JSON mode is Gazebo's
pose: allowed here because this is a sim tool, not drone code.

    source env.sh && python tools/phase2_acceptance.py
Output: results/phase2/acceptance_<time>/ (summary.json, samples.json,
step_response.png, hover_track.png, gz_sim.log, sitl/, logs/*.BIN)
"""
import json
import math
import os
import sys
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from pymavlink import mavutil  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_gazebo  # noqa: E402
from drone_model import ROOT, Drone  # noqa: E402

M_PER_DEG_LAT = 111320.0  # metres per degree of latitude (spherical Earth, used for small offsets)


class Flight:
    """Thin pymavlink wrapper that keeps the latest of each message we use."""

    def __init__(self, url, rate_hz, log):
        self.m = mavutil.mavlink_connection(url, source_system=250)
        self.log = log
        self.m.wait_heartbeat(timeout=60)
        self.m.mav.request_data_stream_send(self.m.target_system, self.m.target_component,
                                            mavutil.mavlink.MAV_DATA_STREAM_ALL, rate_hz, 1)
        # SIM_STATE (true pose, ~1 cm resolution) is not in any standard
        # stream; it is only sent when asked for by message id.
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                     mavutil.mavlink.MAVLINK_MSG_ID_SIM_STATE, 1e6 / rate_hz, 0, 0, 0, 0, 0)
        self.last = {}

    def pump(self, timeout=0.2, on_msg=None):
        msg = self.m.recv_match(blocking=True, timeout=timeout)
        while msg is not None:
            ty = msg.get_type()
            # SITL forwards traffic between its ports, so other clients' messages
            # (e.g. a MAVROS heartbeat) arrive here too: keep the autopilot's only.
            if (msg.get_srcSystem(), msg.get_srcComponent()) != (self.m.target_system, 1):
                msg = self.m.recv_match(blocking=False)
                continue
            self.last[ty] = msg
            if ty == "STATUSTEXT":
                self.log(f"  ArduPilot: {msg.text}")
            if on_msg:
                on_msg(ty, msg)
            msg = self.m.recv_match(blocking=False)

    def wait(self, cond, timeout, what, on_msg=None):
        end = time.time() + timeout
        while time.time() < end:
            self.pump(on_msg=on_msg)
            if cond():
                return True
        raise TimeoutError(f"timed out after {timeout} s waiting for {what}")

    def run_for(self, seconds, on_msg):
        end = time.time() + seconds
        while time.time() < end:
            self.pump(on_msg=on_msg)

    def armed(self):
        hb = self.last.get("HEARTBEAT")
        return bool(hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def rel_alt(self):
        g = self.last.get("GLOBAL_POSITION_INT")
        return g.relative_alt / 1000 if g else None

    def get_param(self, name):
        self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component, name.encode(), -1)
        end = time.time() + 5
        while time.time() < end:
            msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
            if msg and msg.param_id == name:
                return msg.param_value
        return None


def main():
    if "RS_PROJECT_ROOT" not in os.environ:
        sys.exit("Run `source env.sh` first.")
    cfg = yaml.safe_load(open(ROOT / "config/tests/phase2.yaml"))
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    drone = cfg["drone"]
    dcfg = sim["drones"][drone]
    d = Drone()
    pmin, pmax = d.cfg["propulsion"]["pwm_min_us"], d.cfg["propulsion"]["pwm_max_us"]
    tmo = cfg["timeouts_s"]
    out = ROOT / "results" / "phase2" / time.strftime("acceptance_%Y%m%d_%H%M%S")
    out.mkdir(parents=True)
    rep = open(out / "report.txt", "w")
    t_start = time.time()

    def log(msg):
        line = f"[{time.time() - t_start:6.1f}s] {msg}"
        print(line, flush=True)
        rep.write(line + "\n")

    log(f"Phase 2 acceptance, {drone}: AUW {d.auw} kg, datasheet hover throttle {d.hover_t * 100:.1f} % -> {out}")
    procs = sim_gazebo.start(drone, out)
    samples = {"hover": [], "step": []}
    summary = {"passed": False}
    try:
        time.sleep(2)
        f = Flight(f"tcp:127.0.0.1:{dcfg['gcs_tcp_port']}", int(sim["mavros"]["stream_rate_hz"]), log)
        log("MAVLink connected")
        f.wait(lambda: "SIM_STATE" in f.last and f.rel_alt() is not None, tmo["gazebo_start"], "telemetry")

        # --- take off --------------------------------------------------------
        end = time.time() + tmo["ready_to_arm"]
        while not f.armed():
            if time.time() > end:
                raise TimeoutError("could not arm")
            f.m.set_mode("GUIDED")
            f.m.arducopter_arm()
            try:
                f.wait(f.armed, 3, "armed")
            except TimeoutError:
                pass
            if f.armed():
                # ArduPilot disarms again if no takeoff follows soon; retry if refused.
                f.last.pop("COMMAND_ACK", None)
                f.m.mav.command_long_send(f.m.target_system, f.m.target_component,
                                          mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, cfg["hover_alt_m"])
                try:
                    f.wait(lambda: "COMMAND_ACK" in f.last and f.last["COMMAND_ACK"].command ==
                           mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 3, "takeoff ack")
                    if f.last["COMMAND_ACK"].result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                        log(f"takeoff refused (result {f.last['COMMAND_ACK'].result}), retrying")
                        f.wait(lambda: not f.armed(), 15, "auto-disarm")
                except TimeoutError:
                    pass
        log("armed in GUIDED, takeoff accepted")
        f.wait(lambda: f.rel_alt() >= cfg["hover_alt_m"] - 0.5, tmo["climb"], f"{cfg['hover_alt_m']} m")
        log(f"at {f.rel_alt():.1f} m, settling {cfg['hover_settle_s']} s")
        f.run_for(cfg["hover_settle_s"], None)

        # --- 60 s hover ------------------------------------------------------
        def truth():
            # lat_int/lon_int: degrees x 1e7 as integers (~1 cm). The float
            # lat/lon fields only resolve ~0.4 m, too coarse for a 1 m test.
            s = f.last["SIM_STATE"]
            return s.lat_int / 1e7, s.lon_int / 1e7, s.alt

        lat0, lon0, alt0 = truth()
        m_per_deg_lon = M_PER_DEG_LAT * math.cos(math.radians(lat0))

        def ne(lat, lon):
            return (lat - lat0) * M_PER_DEG_LAT, (lon - lon0) * m_per_deg_lon

        t0 = time.time()

        def on_hover(ty, msg):
            if ty == "SIM_STATE":
                lat, lon, alt = truth()
                n, e = ne(lat, lon)
                samples["hover"].append({"t": time.time() - t0, "n": n, "e": e, "up": alt - alt0})
            elif ty == "SERVO_OUTPUT_RAW":
                samples.setdefault("pwm", []).append([msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw])

        log(f"hover check {cfg['hover_check_s']} s")
        f.run_for(cfg["hover_check_s"], on_hover)
        h = samples["hover"]
        horiz = max(math.hypot(s["n"], s["e"]) for s in h)
        vert = max(abs(s["up"]) for s in h)
        pwm = np.array(samples["pwm"], dtype=float)
        hover_t = (pwm.mean() - pmin) / (pmax - pmin) * 100
        per_motor = ((pwm.mean(axis=0) - pmin) / (pmax - pmin) * 100).round(1).tolist()
        log(f"hover throttle {hover_t:.1f} % (motors {per_motor}) vs datasheet {d.hover_t * 100:.1f} %; "
            f"drift max horizontal {horiz:.3f} m, vertical {vert:.3f} m ({len(h)} samples; "
            f"position resolution {M_PER_DEG_LAT * 1e-7 * 100:.1f} cm)")

        # --- 5 m step north --------------------------------------------------
        lp = f.last["LOCAL_POSITION_NED"]
        target_n = lp.x + cfg["step_m"]
        lat_s, lon_s, _ = truth()
        n_start, _ = ne(lat_s, lon_s)
        t0 = time.time()

        def on_step(ty, msg):
            if ty == "SIM_STATE":
                lat, lon, alt = truth()
                n, e = ne(lat, lon)
                samples["step"].append({"t": time.time() - t0, "n": n - n_start, "e": e, "up": alt - alt0,
                                        "est_n": f.last["LOCAL_POSITION_NED"].x - (target_n - cfg["step_m"])
                                        if "LOCAL_POSITION_NED" in f.last else None})

        mask = 0b0000111111111000  # use position only (ignore velocity, accel, yaw, yaw rate)
        f.m.mav.set_position_target_local_ned_send(0, f.m.target_system, f.m.target_component,
                                                   mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
                                                   target_n, lp.y, lp.z, 0, 0, 0, 0, 0, 0, 0, 0)
        log(f"step: {cfg['step_m']} m {cfg['step_direction']} (GUIDED position target)")
        f.run_for(cfg["step_record_s"], on_step)
        st = samples["step"]
        tt = np.array([s["t"] for s in st])
        nn = np.array([s["n"] for s in st])
        err = cfg["step_m"] - nn
        overshoot = max(0.0, float(nn.max() - cfg["step_m"]))
        band = cfg["step_settle_band_m"]
        inside = np.abs(err) <= band
        first_in = int(np.argmax(inside)) if inside.any() else None
        stays = bool(first_in is not None and inside[first_in:].all())
        settle_s = float(tt[first_in]) if first_in is not None else None
        final_err = float(err[-20:].mean())
        after_peak = nn[int(nn.argmax()):]
        undershoot = max(0.0, float(cfg["step_m"] - after_peak.min()))
        log(f"step: overshoot {overshoot:.3f} m, then undershoot {undershoot:.3f} m; enters +-{band} m band at "
            f"{settle_s:.2f} s, stays inside: {stays}, final error {final_err:+.3f} m")

        # --- land ------------------------------------------------------------
        f.m.set_mode("LAND")
        f.wait(lambda: not f.armed(), tmo["land"], "landing and disarm")
        log("landed and disarmed")
        learned = f.get_param("MOT_THST_HOVER")
        log(f"ArduPilot learned MOT_THST_HOVER {learned:.3f} (generated {d.ardupilot_curve(d.cfg['propulsion']['spin_min'], d.cfg['propulsion']['spin_max'])['hover']:.3f})")

        # --- plots -------------------------------------------------------------
        fig, ax = plt.subplots(figsize=(8, 4.5))
        ax.axhspan(cfg["step_m"] - band, cfg["step_m"] + band, color="0.9", label=f"settle band ±{band} m")
        ax.axhline(cfg["step_m"], color="0.4", lw=1, ls="--", label="target")
        ax.plot(tt, nn, lw=2, label="true position (Gazebo)")
        est = [(s["t"], s["est_n"]) for s in st if s["est_n"] is not None]
        if est:
            ax.plot(*zip(*est), lw=1, label="ArduPilot estimate (EKF)")
        ax.set(xlabel="time since step command (s)", ylabel="distance north (m)",
               title=f"5 m step, {drone}: overshoot {overshoot:.2f} m, settled at {settle_s:.1f} s"
               if settle_s is not None else "5 m step: never settled")
        ax.legend(loc="lower right", frameon=False)
        ax.spines[["top", "right"]].set_visible(False)
        fig.tight_layout()
        fig.savefig(out / "step_response.png", dpi=120)
        fig, ax = plt.subplots(figsize=(5, 5))
        # Markers, not just a line: a near-perfect hover is a single point.
        ax.plot([s["e"] * 100 for s in h], [s["n"] * 100 for s in h], "o-", ms=3, lw=1,
                label=f"true position, max {horiz * 100:.1f} cm from start")
        ax.legend(loc="upper right", frameon=False)
        lim = max(cfg["max_hover_drift_m"] * 100, horiz * 110)
        ax.add_patch(plt.Circle((0, 0), cfg["max_hover_drift_m"] * 100, fill=False, ls="--", color="0.5"))
        ax.set(xlim=(-lim, lim), ylim=(-lim, lim), aspect="equal", xlabel="east (cm)", ylabel="north (cm)",
               title=f"{cfg['hover_check_s']} s hover, true track (limit circle {cfg['max_hover_drift_m']} m)")
        ax.spines[["top", "right"]].set_visible(False)
        fig.tight_layout()
        fig.savefig(out / "hover_track.png", dpi=120)

        checks = {k: bool(v) for k, v in {
            f"hover throttle within {cfg['max_hover_throttle_error_pp']} pp of datasheet":
                abs(hover_t - d.hover_t * 100) <= cfg["max_hover_throttle_error_pp"],
            f"{cfg['hover_check_s']} s hover drift under {cfg['max_hover_drift_m']} m":
                max(horiz, vert) < cfg["max_hover_drift_m"],
            f"5 m step overshoot under {cfg['step_max_overshoot_m']} m": overshoot < cfg["step_max_overshoot_m"],
            "5 m step settles and stays in band (no oscillation)": stays,
        }.items()}
        summary = {"checks": checks, "hover_throttle_pct": round(hover_t, 2), "hover_throttle_per_motor_pct": per_motor,
                   "datasheet_hover_throttle_pct": round(d.hover_t * 100, 2), "hover_drift_horizontal_m": round(horiz, 3),
                   "hover_drift_vertical_m": round(vert, 3), "step_overshoot_m": round(overshoot, 3), "step_undershoot_after_peak_m": round(undershoot, 3),
                   "step_settle_s": round(settle_s, 2) if settle_s is not None else None, "step_final_error_m": round(final_err, 3),
                   "learned_mot_thst_hover": learned, "auw_kg": d.auw}
    except Exception as e:  # report, then still clean up
        log(f"FAILED: {e!r}")
        summary = {"checks": {"test ran to the end": False}, "error": repr(e)}
    finally:
        sim_gazebo.stop(procs)
        json.dump(samples, open(out / "samples.json", "w"))

    # Nothing we started may be left: every process group must be gone.
    left = []
    for name, p in procs:
        try:
            os.killpg(p.pid, 0)
            left.append(name)
        except ProcessLookupError:
            pass
    summary["checks"]["no process left from this test"] = not left
    bins = sorted(str(p.relative_to(out)) for p in out.glob("sitl/logs/*.BIN"))
    summary["checks"]["ArduPilot logs saved"] = bool(bins)
    summary["ardupilot_logs"] = bins
    summary["passed"] = all(summary["checks"].values())
    json.dump(summary, open(out / "summary.json", "w"), indent=2)
    print(f"\n{'criterion':58} result")
    for k, v in summary["checks"].items():
        print(f"{k:58} {'PASS' if v else 'FAIL'}")
    print(f"RESULT: {'PASS' if summary['passed'] else 'FAIL'}  ({out})")
    rep.close()
    sys.exit(0 if summary["passed"] else 1)


if __name__ == "__main__":
    main()
