"""Small pymavlink helper shared by the sim test tools (not drone code).

Keeps the latest message of each type from the autopilot only: SITL forwards
traffic between its ports, so other clients' messages would arrive too.
"""
import time

from pymavlink import mavutil


class Flight:
    """Thin pymavlink wrapper that keeps the latest of each message we use."""

    def __init__(self, url, rate_hz, log, source_system=250):
        # 255 = the ground-station id ArduPilot accepts RC overrides from (default).
        self.m = mavutil.mavlink_connection(url, source_system=source_system)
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

    def param_list(self, timeout=60):
        """All parameters as {name: value} (like MAVProxy `param fetch`)."""
        self.m.mav.param_request_list_send(self.m.target_system, self.m.target_component)
        params, end = {}, time.time() + timeout
        while time.time() < end:
            msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=3)
            if msg is None:
                break
            params[msg.param_id] = msg.param_value
            if len(params) >= msg.param_count:
                break
        return params

    def set_mode(self, name, timeout=10):
        num = self.m.mode_mapping()[name]
        end = time.time() + timeout
        while time.time() < end:
            self.m.set_mode(num)
            try:
                self.wait(lambda: self.last.get("HEARTBEAT") and self.last["HEARTBEAT"].custom_mode == num, 2, name)
                return
            except TimeoutError:
                pass
        raise TimeoutError(f"mode {name} refused")

    def takeoff(self, alt, arm_timeout, climb_timeout, log):
        """GUIDED, arm, MAV_CMD_NAV_TAKEOFF to alt (m above home); retries when
        ArduPilot refuses or auto-disarms (same steps as the Phase 2 test)."""
        end = time.time() + arm_timeout
        while not self.armed():
            if time.time() > end:
                raise TimeoutError("could not arm")
            self.m.set_mode("GUIDED")
            self.m.arducopter_arm()
            try:
                self.wait(self.armed, 3, "armed")
            except TimeoutError:
                pass
            if self.armed():
                self.last.pop("COMMAND_ACK", None)
                self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                             mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt)
                try:
                    self.wait(lambda: "COMMAND_ACK" in self.last and self.last["COMMAND_ACK"].command ==
                              mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 3, "takeoff ack")
                    if self.last["COMMAND_ACK"].result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
                        log(f"takeoff refused (result {self.last['COMMAND_ACK'].result}), retrying")
                        self.wait(lambda: not self.armed(), 15, "auto-disarm")
                except TimeoutError:
                    pass
        log("armed in GUIDED, takeoff accepted")
        self.wait(lambda: self.rel_alt() >= alt - 0.5, climb_timeout, f"{alt} m")

    def goto_local(self, north, east, alt):
        """GUIDED position target in the EKF's local NED frame (z down)."""
        self.m.mav.set_position_target_local_ned_send(
            0, self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            0b0000111111111000, north, east, -alt, 0, 0, 0, 0, 0, 0, 0, 0)

    def set_speed(self, ms):
        """MAV_CMD_DO_CHANGE_SPEED (ground speed) for GUIDED/AUTO legs."""
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, 0, 1, ms, -1, 0, 0, 0, 0)
