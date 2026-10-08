#!/usr/bin/env python3
# Lawnmower survey -> ArduPilot mission file (QGC WPL 110).
# Usage: survey_plan.py [area_ha=5] [alt_m=20] [lane_m=30] [speed_ms=8]
import sys, math, os
HOME_LAT, HOME_LON = -35.363262, 149.165237   # SITL home = Gazebo world origin
area = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
alt  = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
lane = float(sys.argv[3]) if len(sys.argv) > 3 else 30.0
spd  = float(sys.argv[4]) if len(sys.argv) > 4 else 8.0
half = math.sqrt(area * 10000) / 2
R = 6378137.0
def ll(x, y):   # local ENU metres -> lat, lon
    return (HOME_LAT + math.degrees(y / R),
            HOME_LON + math.degrees(x / (R * math.cos(math.radians(HOME_LAT)))))
rows = [f"0\t1\t0\t16\t0\t0\t0\t0\t{HOME_LAT:.7f}\t{HOME_LON:.7f}\t0\t1",   # home
        f"1\t0\t3\t22\t0\t0\t0\t0\t0\t0\t{alt}\t1",                         # takeoff
        f"2\t0\t3\t178\t1\t{spd}\t-1\t0\t0\t0\t0\t1"]                       # set speed
rows.append(f"{len(rows)}\t0\t3\t115\t90\t0\t0\t0\t0\t0\t0\t1")  # face east
n = int(2 * half // lane) + 1
y0 = -half + (2 * half - (n - 1) * lane) / 2                                # centre lanes
for i in range(n):
    y = y0 + i * lane
    for x in ((-half, half) if i % 2 == 0 else (half, -half)):
        lat, lon = ll(x, y)
        rows.append(f"{len(rows)}\t0\t3\t16\t0\t0\t0\t0\t{lat:.7f}\t{lon:.7f}\t{alt}\t1")
rows.append(f"{len(rows)}\t0\t3\t20\t0\t0\t0\t0\t0\t0\t0\t1")               # RTL
out = os.path.expanduser('~/rescueswarm_sim/survey.txt')
open(out, 'w').write("QGC WPL 110\n" + "\n".join(rows) + "\n")
L = n * 2 * half + (n - 1) * lane
print(f"{area} ha = {2*half:.0f} x {2*half:.0f} m | {n} lanes {lane:.0f} m apart | "
      f"{L/1000:.2f} km @ {spd} m/s ~ {L/spd/60:.1f} min -> {out}")
