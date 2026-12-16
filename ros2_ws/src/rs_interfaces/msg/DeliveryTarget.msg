# One person a drone is asked to deliver a kit to (part of an Assignment).
# id is the GCS's number for this person (the GCS merges what both drones saw).
uint32 id
float64 lat               # degrees
float64 lon               # degrees
float32 size_m            # longer side of the person on the ground, m; 0 = unknown (lying = long)
