# One person seen in one camera frame, geotagged onto flat ground (Phase 4).
# Only what a real drone has: no ground-truth names or positions.
float64 lat               # degrees
float64 lon               # degrees
float32 confidence        # 0..1 (oracle mode: 1.0)
float32 u                 # pixel column of the person's ground point
float32 v                 # pixel row
# Box around the person in the image, as YOLO gives it (axis-aligned, pixels).
float32 box_w
float32 box_h
# Longer box side on the ground, metres (box px x camera height / fx); 0 = unknown.
# Lets the drone tell a lying person (long) from a standing one (Phase 5 aiming).
float32 size_m
