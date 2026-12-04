# Everything one drone's detector found in one camera frame (Phase 4).
# Published for every processed frame, also when empty: "looked, saw nobody".
std_msgs/Header header    # stamp = image time; frame_id = camera frame
string drone              # drone1 / drone2
float32 height_agl_m      # camera height above flat ground used for geotagging
float32 tilt_deg          # camera axis angle from straight down at that time
Detection[] detections
