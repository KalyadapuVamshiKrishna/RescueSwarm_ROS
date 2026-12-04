"""Phase 1 test node: arm, take off, hover, land, through MAVROS only.

Run it inside the drone's namespace so the relative names below resolve to
/drone1/mavros/...:

    ros2 run rs_drone takeoff_land --ros-args -r __ns:=/drone1 \
        -p takeoff_alt_m:=20.0 -p hover_s:=10.0 -p repeats:=3

Every number is a ROS parameter. The runner (tools/phase1_acceptance.py) fills
them from config/tests/phase1.yaml, so nothing is hard-coded here. The
defaults below are deliberately invalid, so a missing value fails loudly.

Sim/real boundary: this node uses only MAVROS (what the Jetson will have on
the real drone), never Gazebo or SITL internals.

What it does, per cycle:
  1. wait for /mavros/state connected
  2. switch to GUIDED (ArduPilot's "follow commands from a computer" mode)
  3. arm, retrying while pre-arm checks still fail (EKF/GPS settling)
  4. MAV_CMD_NAV_TAKEOFF to takeoff_alt_m, wait until within alt_tolerance_m
  5. hover hover_s seconds, recording the altitude band
  6. switch to LAND, wait until ArduPilot disarms by itself on the ground
"""
import json
import sys
import time

import rclpy
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode, StreamRate
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64


class TakeoffLand(Node):
    def __init__(self):
        super().__init__("takeoff_land")
        p = self.declare_parameter
        self.alt = p("takeoff_alt_m", -1.0).value
        self.hover = p("hover_s", -1.0).value
        self.repeats = p("repeats", 0).value
        self.tol = p("alt_tolerance_m", -1.0).value
        self.t_connect = p("timeout_connect_s", -1.0).value
        self.t_arm = p("timeout_ready_to_arm_s", -1.0).value
        self.t_climb = p("timeout_climb_s", -1.0).value
        self.t_land = p("timeout_land_s", -1.0).value
        self.stream_hz = p("stream_rate_hz", 0).value
        self.report_path = p("report_path", "").value
        bad = [n for n, v in [("takeoff_alt_m", self.alt), ("hover_s", self.hover), ("repeats", self.repeats),
                              ("alt_tolerance_m", self.tol), ("timeout_connect_s", self.t_connect),
                              ("timeout_ready_to_arm_s", self.t_arm), ("timeout_climb_s", self.t_climb),
                              ("timeout_land_s", self.t_land), ("stream_rate_hz", self.stream_hz)] if v <= 0]
        if bad:
            raise ValueError(f"missing parameters (set them from config/tests/phase1.yaml): {', '.join(bad)}")

        self.state = State()
        self.rel_alt = None
        # MAVROS publishes some topics best-effort; a best-effort subscriber accepts both kinds.
        self.create_subscription(State, "mavros/state", self._on_state, qos_profile_sensor_data)
        self.create_subscription(Float64, "mavros/global_position/rel_alt", self._on_alt, qos_profile_sensor_data)
        self.set_mode_cli = self.create_client(SetMode, "mavros/set_mode")
        self.arm_cli = self.create_client(CommandBool, "mavros/cmd/arming")
        self.takeoff_cli = self.create_client(CommandTOL, "mavros/cmd/takeoff")
        self.stream_cli = self.create_client(StreamRate, "mavros/set_stream_rate")

    # --- small helpers -------------------------------------------------------
    def _on_state(self, msg):
        if msg.mode != self.state.mode:
            self.get_logger().info(f"mode: {self.state.mode or '-'} -> {msg.mode}")
        self.state = msg

    def _on_alt(self, msg):
        self.rel_alt = msg.data

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, cond, timeout, what):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cond():
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().error(f"timed out after {timeout:.0f} s waiting for {what}")
        return False

    def call(self, client, request, timeout=10.0):
        if not client.wait_for_service(timeout_sec=timeout):
            self.get_logger().error(f"service {client.srv_name} not available")
            return None
        fut = client.call_async(request)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def set_mode(self, mode):
        res = self.call(self.set_mode_cli, SetMode.Request(custom_mode=mode))
        ok = bool(res and res.mode_sent) and self.wait_until(lambda: self.state.mode == mode, 10.0, f"mode {mode}")
        return ok

    # --- one cycle -----------------------------------------------------------
    def cycle(self, n):
        log = self.get_logger()
        r = {"cycle": n, "ok": False}
        t0 = time.monotonic()
        if not self.wait_until(lambda: self.state.connected, self.t_connect, "MAVROS connected"):
            r["fail"] = "not connected"; return r
        # ArduPilot sends position/attitude only when asked; without this,
        # mavros/global_position/rel_alt never publishes.
        if self.call(self.stream_cli, StreamRate.Request(stream_id=0, message_rate=int(self.stream_hz), on_off=True)) is None:
            r["fail"] = "set_stream_rate failed"; return r
        if not self.wait_until(lambda: self.rel_alt is not None, 10.0, "altitude telemetry"):
            r["fail"] = "no altitude telemetry"; return r
        if not self.set_mode("GUIDED"):
            r["fail"] = "GUIDED refused"; return r

        # Arming fails while pre-arm checks fail (e.g. EKF has no origin yet): retry.
        # ArduPilot may also switch itself back to STABILIZE while it finishes
        # booting, so make sure we are in GUIDED before every attempt.
        end = time.monotonic() + self.t_arm
        tries = 0
        while time.monotonic() < end and not self.state.armed:
            tries += 1
            if self.state.mode != "GUIDED" and not self.set_mode("GUIDED"):
                self.spin_for(2.0)
                continue
            res = self.call(self.arm_cli, CommandBool.Request(value=True))
            if res and res.success:
                self.wait_until(lambda: self.state.armed, 5.0, "armed")
            else:
                self.spin_for(2.0)
        if not self.state.armed:
            r["fail"] = f"could not arm in {self.t_arm:.0f} s"; return r
        r["arm_tries"] = tries
        log.info(f"cycle {n}: armed after {tries} attempt(s)")
        if self.state.mode != "GUIDED":  # takeoff is only accepted in GUIDED
            r["fail"] = f"armed but in {self.state.mode}, not GUIDED"; return r

        res = self.call(self.takeoff_cli, CommandTOL.Request(altitude=float(self.alt)))
        if not (res and res.success):
            r["fail"] = "takeoff command refused"; return r
        t_climb = time.monotonic()
        if not self.wait_until(lambda: self.rel_alt is not None and self.rel_alt >= self.alt - self.tol,
                               self.t_climb, f"altitude {self.alt - self.tol:.1f} m"):
            r["fail"] = "did not reach altitude"; return r
        r["climb_s"] = round(time.monotonic() - t_climb, 1)
        log.info(f"cycle {n}: reached {self.rel_alt:.2f} m in {r['climb_s']} s, hovering {self.hover:.0f} s")

        lo, hi = self.rel_alt, self.rel_alt
        end = time.monotonic() + self.hover
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            lo, hi = min(lo, self.rel_alt), max(hi, self.rel_alt)
        r["hover_alt_min_m"], r["hover_alt_max_m"] = round(lo, 2), round(hi, 2)

        if not self.set_mode("LAND"):
            r["fail"] = "LAND refused"; return r
        if not self.wait_until(lambda: not self.state.armed, self.t_land, "landing and auto-disarm"):
            r["fail"] = "did not land and disarm"; return r
        r["final_alt_m"] = round(self.rel_alt, 2)
        r["cycle_s"] = round(time.monotonic() - t0, 1)
        r["ok"] = True
        log.info(f"cycle {n}: landed and disarmed ({r['cycle_s']} s total)")
        return r

    def run(self):
        results = []
        for n in range(1, self.repeats + 1):
            r = self.cycle(n)
            results.append(r)
            if not r["ok"]:
                self.get_logger().error(f"cycle {n} FAILED: {r['fail']}")
                break
            self.spin_for(2.0)  # let ArduPilot settle on the ground before the next cycle
        passed = len(results) == self.repeats and all(r["ok"] for r in results)
        summary = {"passed": passed, "takeoff_alt_m": self.alt, "hover_s": self.hover,
                   "repeats": self.repeats, "cycles": results}
        print(json.dumps(summary, indent=2), flush=True)
        if self.report_path:
            with open(self.report_path, "w") as f:
                json.dump(summary, f, indent=2)
        return passed


def main():
    rclpy.init()
    try:
        node = TakeoffLand()
    except ValueError as e:
        print(f"takeoff_land: {e}", file=sys.stderr)
        rclpy.shutdown()
        sys.exit(2)
    ok = node.run()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
