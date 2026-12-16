# What the operator can tell the GCS (SIM_SPEC Section 2: start, abort, recall; nothing else).
# Topic /gcs/operator_cmd. Tiny on purpose: it is typed on a laptop, not computed.
std_msgs/Header header
uint8 CMD_START = 1       # begin the mission: the GCS splits the area and assigns the drones
uint8 CMD_ABORT = 2       # stop the mission now: every drone holds where it is, no more kits
uint8 CMD_RECALL = 3      # every drone returns to its launch spot and lands
uint8 cmd
