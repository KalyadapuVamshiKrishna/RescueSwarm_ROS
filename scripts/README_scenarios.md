# RescueSwarm scenario tools

Random search areas, random survivors, and a one-word switch to fly them in the two-drone simulation.

## The switch

    ~/rescueswarm_sim/scripts/start_swarm.sh [params] [streamrate] [mode] [scenario]

| scenario | Meaning |
| --- | --- |
| `default` | The original fixed world (10 survivors, 340 m box). Uses `rescue_mission_v2.py`. |
| `random:7` | A random 10 ha polygon with random survivors, seed 7. Generated on first use, reused after. |
| `mytest` | The folder `scenarios/mytest/` (made with the two scripts below, or copied from a teammate). |
| `path/to/area.kml` | Any polygon drawn in Google Earth or Mission Planner. Survivors are placed inside it. |

Example: `start_swarm.sh rescueswarm_12s.parm 20 mission random:7`

## The two scripts

    python3 make_area.py --seed 7                      # random polygon -> scenarios/rand_7/area.kml
    python3 place_humans.py scenarios/rand_7/area.kml --seed 3      # survivors + world + previews

| make_area.py option | Default | Meaning |
| --- | --- | --- |
| `--seed N` | random | Same seed = same polygon |
| `--area-ha` | 10 | Exact area in hectares |
| `--irregularity` | 0.8 | 0 = near-circle, 1.3 = very lumpy |
| `--stretch` | 1.3 | Largest aspect ratio applied |
| `--offset M --bearing DEG` | 0 | Move the area centre away from the launch point (bearing clockwise from north) |
| `--max-extent` | 400 | Largest bounding-box side, m |

| place_humans.py option | Default | Meaning |
| --- | --- | --- |
| `--n` | 10 | Number of survivors |
| `--seed` | 1 | Same seed = same positions |
| `--layout` | uniform | `clustered` puts them in 2-3 groups: loads one drone far more than the other |
| `--min-spacing` | 10 | Minimum distance between survivors, m |
| `--edge-margin` | 3 | Minimum distance from the area edge, m (use 0 to test edge cases) |
| `--home-clear` | 20 | Minimum distance from both launch points, m |
| `--lane` | 30 | Survey lane spacing, m (the planner reports coverage; 36 m already drops it to about 95%) |
| `--drones` | 2 | Drones sharing the survey |
| `--recenter` | auto | A polygon drawn far from the simulator home (Canberra) is moved onto it, keeping its true size |
| `--out` | KML's folder | Output folder |

## What a scenario folder holds

| File | Use |
| --- | --- |
| `scenario.kml` | Area, survivors, launch points, planned lanes: open in Mission Planner or Google Earth |
| `plan_uav1.waypoints`, `plan_uav2.waypoints` | Planned lanes as waypoints: Mission Planner, Flight Plan tab, Load WP File |
| `area.poly` | Mission Planner polygon file |
| `preview.svg` | Picture of it all: open in a browser |
| `scenario.json` | Everything, machine-readable; the mission and scoring read this |
| `world.sdf` | The Gazebo world with these survivors |

The planner prints its own checks: planned coverage of the area, survey length per drone, survivors per drone,
and how much of the path lies outside the polygon (lane overshoot and turns count; concave shapes add to it).

## Live view (browser dashboard)

`start_swarm.sh` starts it with every run and prints the address:

    == live view: http://localhost:8090   (another machine on the network: http://<ip>:8090)

It shows the search area, the planned lanes per drone, each drone's flown track and live camera footprint,
coverage building up, detections coloured by the drone that found them, the target being served (amber ring),
deliveries (black ring), and the true survivors (grey rings, sim only; switch off under Layers).
Per drone: mode and armed state, mission phase and lane, altitude, ground speed, climb, heading, throttle,
battery, GPS satellites, targets found and kits left. Top bar: mission clock (from first arming, stops when
every drone has landed, bar against the 30 min limit), coverage, found, delivered, kits. Event log on the right.

The arrow points along the direction of travel (the drones hold their nose east for the whole survey, so the
arrow flips on west-bound lanes); the dark tick is the nose. The mission clock stops when both drones report all
deliveries done (also if they land, or if the data stops for 10 s), and the cards then read "Run ended".
A page left open across runs reloads itself when a new run starts.

It is read-only: it only listens to ROS topics. It stays up with the final state after a run ends, until the
next run (stop it with `pkill -f swarm_view`). Each run folder gets `viz.jsonl`, a recording of the feed.

Without the simulator (for a quick look, or to show someone):

    python3 swarm_view.py --scenario ~/rescueswarm_sim/scenarios/rand_7 --demo --speed 5

Synthetic drones fly the real plan; nothing is simulated physically.

## Seeing it in Mission Planner

Mission Planner shows the drones live (UDP 14551), a polygon loaded from a file, and one waypoint file at a time.

    python3 mp_export.py ~/rescueswarm_sim/scenarios/rand_7      # survivors.waypoints + area.poly, in <folder>/mp/
    python3 mp_export.py ~/rescueswarm_sim/runs/<a run folder>    # + found_uav1/2 and released_uav1/2

1. Flight Plan tab, right-click the map: Polygon > Load Polygon > `area.poly`.
2. Flight Plan tab, Load WP File > `survivors.waypoints`. Marker N is human_N.
3. To see the planned lanes instead, load `plan_uav1.waypoints` or `plan_uav2.waypoints`.
4. After a run, load `found_uav1.waypoints` / `released_uav1.waypoints` (marker N is that drone's Nth detection or release).

Never press Write WPs: it would send the loaded points to a drone. `scenario.kml` and `results.kml` also open directly in Google Earth.

## After a run

The run folder gets `score.txt` (found, duplicates, false positives, delivery error) and `results.kml`
(true survivors, each drone's detections, each release point): open it next to `scenario.kml` to compare.

## Many maps at once

    ~/rescueswarm_sim/scripts/batch.sh 5 6 14 21               # random:5, random:6, ...  (10-15 min each)
    ~/rescueswarm_sim/scripts/batch.sh 5 concave9 concave12    # numbers are random seeds; names are scenario folders

Writes `runs/batch_<time>.csv` with found / false positives / duplicates / kits used per drone / delivery error per map.
A drone with more than 6 kits used is a map that will need the reload logic once kits are counted.

## Which maps stress what

The default outline (irregularity 0.8) is only mildly concave (solidity 0.93-0.97, where 1.0 = convex). To test lanes that
cross bays, and the survey leaving the polygon, build a lumpier map:

    python3 make_area.py --seed 9 --irregularity 1.6 --min-compact 0.3 --stretch 1.4 --max-extent 400 --out ~/rescueswarm_sim/scenarios/concave9
    python3 place_humans.py ~/rescueswarm_sim/scenarios/concave9/area.kml --seed 9

Seeds worth flying with the default settings (survivors in each drone's lanes, uniform layout):

| Seed | uav1 / uav2 | Why |
| --- | --- | --- |
| 15, 22, 25 | 5 / 5 | Balanced control |
| 7 | 6 / 4 | Already flown: 10/10, 0.03 m |
| 5, 9, 14, 17 | 3-2 / 7-8 | uav2 would need more than 6 kits |
| 6, 19, 21 | 7-8 / 3-2 | uav1 would need more than 6 kits |

## Limits worth knowing

- Survivors are still red cylinders. The detector is a colour filter, so this tests the mission, not the detector.
- Lanes run east-west with the drone facing east; that keeps the wide side of the camera across the lane spacing.
- Survey legs cross concavities in a straight line, so the drone can leave a non-convex polygon. There is no fence.
  About 20% of the planned path lies outside the area even on convex maps (lane overshoot and the turns at the ends).
- Each drone surveys its own share (split by path length) and delivers to what it finds. No sharing yet.
