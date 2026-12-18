# What the GCS tells ONE drone to do (SIM_SPEC Section 4: /gcs/assignments).
# Published on the shared topic /gcs/assignments; a drone ignores other drones' messages.
# A newer assignment (higher seq) replaces the older one. Small enough for the
# telemetry radio: a polygon, a short list, no images, no truth.
std_msgs/Header header
string drone              # who this is for: drone1 / drone2
uint32 seq                # increases with every new assignment to this drone

uint8 COMMAND_NONE = 0    # carry on with the work below
uint8 COMMAND_ABORT = 1   # stop the mission: hold position, release nothing, wait for a recall
uint8 COMMAND_RECALL = 2  # fly to the launch spot, land, stop
uint8 command

# Search: the polygon to cover (vertices in order; empty = nothing to search).
float64[] area_lat
float64[] area_lon
# Altitude to search at, metres above the launch spot. The GCS staggers the two
# drones' altitudes to keep them apart. 0 = use mission.yaml search.altitude_m.
float32 search_alt_m

# Deliveries: people to serve, in this drone's service order of preference
# (the drone picks the nearest one first). Empty = none (yet).
DeliveryTarget[] deliveries

# Launch pad (Phase 6 step 6): both drones share one take-off/landing spot, so only one
# may climb out of it or come down into it at a time. True = this drone may take off or
# land now; a drone asks with DroneStatus.pad_request and waits for this.
bool pad_clear
