# RescueSwarm GCS coordinator (tools v5)

Install (same as every tools update): commit first, then unpack over the scripts folder.

    cd ~/rescueswarm_sim && git add -A && git commit -qm "before tools v5"
    tar xzf ~/Downloads/scenario_tools_v5.tar.gz -C ~/rescueswarm_sim/scripts/
    chmod +x ~/rescueswarm_sim/scripts/*.sh ~/rescueswarm_sim/scripts/*.py
    python3 ~/rescueswarm_sim/scripts/test_gcs_core.py          # must end with "0 failure(s)"

Run (scenario maps only; `default` still uses the old v2 mission):

    start_swarm.sh rescueswarm_12s.parm 20 mission random:7
    start_swarm.sh rescueswarm_12s.parm 20 mission random:7 uav2:mission@150    # companion-computer crash on uav2, 150 s after missions start
    start_swarm.sh rescueswarm_12s.parm 20 mission random:7 uav2:mavros@150     # MAVROS of uav2 killed (position feed lost)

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
| `start_swarm.sh` | Starts the coordinator and v4 missions on scenario maps; 5th argument = fault; refuses to start while another run is active |
| `swarm_view.html` | Two new phase labels: Holding for GCS plan, Reloading kits |

Topics: `/uavN/gcs/plan` (GCS to drone, latched JSON), `/gcs/status` (1 Hz JSON). Drones keep publishing
`/uavN/mission/status`, `/uavN/mission/events` and `/uavN/ai/targets` exactly as in v3.

## Settings (gcs_core.py, CFG; override with --name on gcs_coordinator.py)

Measured on the first Gazebo run (rand_21, wall-clock): delivery cycle without travel = 25.5 s at 20 m (uav1) and
30.5 s at 25 m (uav2), modelled as `deliver_base_s` 5.5 + `deliver_s_per_m` 1.0 x altitude; travel is added at
`cruise_ms` 8.9 (Phase 3 T6). Still placeholders: `reload_s` 60, `land_s` 10, `takeoff_s` 10, `dead_after_s` 10,
`start_timeout_s` 240, `stall_abort_s` 90, and the drone's `--gcs-timeout` 120. `coord_report.py` prints predicted vs
actual delivery time after every run, so each run keeps calibrating the model.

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
