# One person seen in one camera frame, geotagged onto flat ground (Phase 4).
# Only what a real drone has: no ground-truth names or positions.
float64 lat               # degrees
float64 lon               # degrees
float32 confidence        # 0..1 (oracle mode: 1.0)
float32 u                 # pixel column of the person's ground point
float32 v                 # pixel row
