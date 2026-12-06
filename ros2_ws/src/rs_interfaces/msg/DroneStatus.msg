# One drone's state for the GCS (SIM_SPEC Section 4: /droneN/status).
# Small enough for the telemetry radio: no images, no truth.
std_msgs/Header header
string drone
string task              # e.g. waiting, takeoff, search, deliver, align, return, reload, done, failed
string detail            # human-readable: which line / target, or why it failed
string mode              # ArduPilot flight mode
bool armed
float32 battery_pct      # -1 when unknown
uint8 kits_left
uint16 lines_done
uint16 lines_total
uint16 targets_confirmed
uint16 targets_served
