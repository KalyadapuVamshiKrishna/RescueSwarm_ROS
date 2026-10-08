# RescueSwarm GCS coordinator + scenario controls (tools v6)

Install (same as every tools update): commit first, then unpack over the scripts folder.

    cd ~/rescueswarm_sim && git add -A && git commit -qm "before tools v5"
    tar xzf ~/Downloads/scenario_tools_v5.tar.gz -C ~/rescueswarm_sim/scripts/
    chmod +x ~/rescueswarm_sim/scripts/*.sh ~/rescueswarm_sim/scripts/*.py
    python3 ~/rescueswarm_sim/scripts/test_gcs_core.py          # must end with "0 failure(s)"

Run (scenario maps only; `default` still uses the old v2 mission):

    start_swarm.sh rescueswarm_12s.parm 20 mission random:7
    start_swarm.sh rescueswarm_12s.parm 20 mission random:7 uav2:mission@150    # companion-computer crash on uav2, 150 s after missions start
    start_swarm.sh rescueswarm_12s.parm 20 mission random:7 uav2:mavros@150     # MAVROS of uav2 killed (position feed lost)

## What v6 adds: three independent scenario controls (launch ALWAYS outside the area, 10 survivors)

| Axis | Control | Meaning |
| --- | --- | --- |
| Area shape | `shape=SEED` (+ `irr=`, `stretch=`, `area_ha=`) | the outline of the 10 ha search area |
| Launch point | `launch=SEED` (+ `dist=`, `bearing=`, `dist_min=`, `dist_max=`) | metres from the launch grid to the nearest edge, and the direction from the launch point to the area (0 = north, clockwise); also the drones' spots in the 12 ft grid |
| People | `people=SEED` (+ `layout=uniform|clustered`, `min_spacing=`, `edge_margin=`, `n=10`) | where the survivors are |

Each seed drives only its own axis. Change `people` and the area and launch point stay put; change `launch` and the same area and
survivors simply sit at a different place relative to the launch point; change `shape` for a new outline with the same launch
distance and direction. Anything you pin (`dist=120,bearing=270`) overrides what the seed would draw. Unpinned launch distance is
drawn from 10-300 m (placeholder range: set `dist_min`/`dist_max` to your real one).

    start_swarm.sh rescueswarm_12s.parm 20 mission "gen:shape=3,launch=7,people=2"
    start_swarm.sh rescueswarm_12s.parm 20 mission "gen:shape=3,launch=7,people=2,dist=120,bearing=270,layout=clustered"
    make_scenario.py --shape 3 --launch 7 --people 2 --out ~/rescueswarm_sim/scenarios/s3_l7_p2     # build a folder by hand
    sweep_scenarios.py --vary people --count 8 --base "shape=3,launch=7,dist=150,bearing=270" --predict   # change ONE axis only
    must_test.py                                                                                          # the automatic must-test set

`must_test.py` builds a pairwise covering set over shape (compact / elongated E-W / elongated N-S / lumpy) x launch distance
(15 / 100 / 250 m) x launch direction (area N / E / S / W of the launch) x people (uniform / clustered / one-sided): 18 cases instead
of the 144-case product, with every pair of levels covered, plus the 3 slowest scenarios from a screen of random draws. It writes
`must_test.csv` and `must_test_batch.sh` (`./must_test_batch.sh 1` smoke, `2` all pairs, `3` plus worst cases, `faults`).
Legacy `random:N` maps (launch near the middle) are NOT part of this: use `gen:`.

## What v5.2 changed

- **Drop height 15 m** (was 5 m). The re-observation before a drop is also at 15 m now (was 8 m): descending to 8 m and
  climbing back to 15 m would waste time. Override per run: `DROP_ALT=10 REFINE_ALT=10 start_swarm.sh ...` (use `8` and `5`
  to get the old profile). The kit's swing and drift under the drone are NOT simulated: the scored release point is the
  drone's position.
- **Random launch inside a 12 ft x 12 ft grid.** The grid is centred on the simulator origin; `place_humans.py` now draws both
  drones' launch positions inside it (each drone must fit wholly inside, prop tips at least 0.3 m apart), writes them to
  `scenario.json` AND `world.sdf`, and `start_swarm.sh` reads the homes from `scenario.json`. Where the search area lies
  relative to the grid is set with `make_area.py --offset M --bearing DEG` (0 = launch in the middle, 330 = outside the area).
  Same seed, same positions. `--fixed-launch` restores the old (0,0) / (5,0). Existing cached maps (rand_N) keep their old launch points.
- The old `scenario_matrix.py` (launch inside the area allowed) is replaced by `must_test.py`.

## What it does

1. Survey: the GCS gives each drone its lanes (same planner as before). Drones report confirmed targets.
2. Barrier: nothing is delivered until every LIVING drone has finished its lanes.
3. Delivery: the GCS fuses both drones' detections (merge radius 4 m), then allocates ALL targets across both
   drones to minimise the time the last drone finishes. Reload trips are inserted automatically after 6 kits.
   A new detection during delivery, or a dead drone, triggers a re-allocation; a delivery in progress is kept.
4. Failover: a drone is declared dead if its mission program is silent, or its position feed stops, for
   `dead_after_s`. Its unflown lanes (the current one restarts ~24 m behind its last position) go to the
   survivor; its undelivered targets are re-allocated; the GCS sends RTL to the dead drone's flight controller.
5. Final: all targets delivered -> both drones return to launch.

## Files

| File | Role |
| --- | --- |
| `gcs_core.py` | All the logic, no ROS. Fusion, allocation, failover, state machine |
| `gcs_coordinator.py` | ROS 2 node on the GCS laptop. Topics below |
| `rescue_mission_v4.py` | Drone side. Executes the plan; enforces kits; reload = land, wait, relaunch |
| `coord_report.py` | Added to `score.txt` at the end of a run: barrier time, predicted vs actual delivery time, deaths, takeovers |
| `inject_fault.sh` | Fault injection used by the 5th argument of `start_swarm.sh` |
| `sim_harness.py`, `test_gcs_core.py` | Run without ROS or Gazebo: unit tests and a kinematic two-drone model |
| `scn.py`, `make_scenario.py` | The three-axis scenario builder and its command-line tool |
| `must_test.py` | Automatic must-test selection; `must_test.csv` and `must_test_batch.sh` are pre-generated |
| `sweep_scenarios.py` | Vary one axis, hold the other two |
| `swarm_lib.py`, `place_humans.py` | Updated: launch grid, world rewrite |
| `start_swarm.sh` | Starts the coordinator and v4 missions on scenario maps; 5th argument = fault; refuses to start while another run is active |
| `swarm_view.html` | Two new phase labels: Holding for GCS plan, Reloading kits |

Topics: `/uavN/gcs/plan` (GCS to drone, latched JSON), `/gcs/status` (1 Hz JSON). Drones keep publishing
`/uavN/mission/status`, `/uavN/mission/events` and `/uavN/ai/targets` exactly as in v3.

## Settings (gcs_core.py, CFG; override with --name on gcs_coordinator.py)

Delivery cycle (without travel) = `deliver_fixed_s` 10.5 s + vertical metres / `vertical_ms` 2.0. Both numbers were fitted to
the two measured cycles of the OLD 8 m / 5 m profile (25.5 s at 20 m, 30.5 s at 25 m) and are EXTRAPOLATED to the 15 m profile
(15.5 s at 20 m, 20.5 s at 25 m): the first v5.2 runs will show how good that is (coord_report prints predicted vs actual).
Travel is added at `cruise_ms` 8.9 (Phase 3 T6). Still placeholders: `reload_s` 60, `land_s` 10, `takeoff_s` 10,
`dead_after_s` 10, `start_timeout_s` 240, `stall_abort_s` 90, drone `--gcs-timeout` 120, launch clearance 0.3 m.

## Failure handling

A drone is declared dead only if it is stale WHILE ITS PEER IS FRESH. If every living drone goes stale at once the
GCS logs a `stall` and waits (abort after `stall_abort_s`): a frozen simulator or a laptop hiccup must not look like
two lost aircraft. After a stall clears there is a short grace period.
Do not inject a flight-controller kill (SITL): Gazebo steps in lockstep with both SITL instances, so killing one
freezes the other drone too. Use `mission` (companion crash) and `mavros` (position feed lost) instead.

## Known limits

- The harness is kinematic (8.9 m/s, fixed delivery time, ideal perception). It tests the logic, not the physics.
- Reload (land, wait, re-arm, take off) and fault injection have not been run in Gazebo yet. The mission/mavros
  faults and the stall logic are covered by unit tests only.
- The ai_node target JSON key for the sighting count is not documented; `gcs_core.sightings()` tries n, count,
  sightings, hits and falls back to equal weights.
- The survivor merge radius is 4 m, like ai_node. Survivors closer than that merge into one target.
- The survey barrier makes the drone that finishes first wait. A balanced lane split keeps that short.
