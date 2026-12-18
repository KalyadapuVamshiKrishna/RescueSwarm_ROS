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
# Added in Phase 6: what a real GCS also gets over telemetry (MAVLink position) or
# from the drone's own report.
float64 lat               # degrees, from the drone's own position (NaN when unknown)
float64 lon               # degrees
float32 height_agl_m      # above the launch spot, metres
bool search_done          # the drone finished (or has no) search area
int32 current_target      # GCS id of the delivery in progress, -1 = none
float32 heading_deg       # compass heading of the nose: 0 = north, 90 = east (NaN when unknown)
float32 battery_v         # pack voltage, volts (NaN when unknown)
bool pad_request          # wants to take off from / land at the launch pad (waits for Assignment.pad_clear)
