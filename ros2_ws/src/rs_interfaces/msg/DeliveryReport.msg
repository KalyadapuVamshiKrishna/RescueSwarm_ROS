# What happened to one assigned delivery, on /droneN/deliveries (drone -> GCS).
std_msgs/Header header
string drone
uint32 target_id          # the GCS's id from the DeliveryTarget
uint8 STATE_SERVED = 1    # kit released after a visual lock
uint8 STATE_FAILED = 2    # no release: no visual lock, or not aligned in time (kit kept)
uint8 state
float32 image_error_m     # alignment error at release, estimated from the image
uint8 kits_left
