# A person one drone has confirmed (seen in enough camera frames), reported to the GCS
# on /droneN/targets. The GCS merges these from both drones into one list (a person
# seen by both counts once). The drone sends them again every few seconds, so a lost
# message costs nothing. Position and size only: no images.
std_msgs/Header header
string drone
uint32 id                 # this drone's own number for the target (not the GCS's)
float64 lat               # degrees
float64 lon               # degrees
float32 size_m            # 0 = unknown
uint16 frames             # in how many frames it was seen
