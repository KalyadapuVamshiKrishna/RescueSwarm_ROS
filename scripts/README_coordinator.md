# RescueSwarm: GCS coordinator, scenario controls, test tools (tools v7.2)

## Install, check, run

    cd ~/rescueswarm_sim && git add -A && git commit -qm "before tools v7"
    tar xzf ~/Downloads/scenario_tools_v7*.tar.gz -C ~/rescueswarm_sim/scripts/
    chmod +x ~/rescueswarm_sim/scripts/*.sh ~/rescueswarm_sim/scripts/*.py
    cd ~/rescueswarm_sim/scripts
    python3 test_gcs_core.py            # 78 checks, seconds, no ROS:  must end "0 failure(s)"
    python3 test_mission_sil.py         # real mission code, both drones, virtual time: about 2 min, "0 failure(s)"
    ./start_swarm.sh rescueswarm_12s.parm 20 mission "gen:shape=3,launch=7,people=2,dist=120,bearing=270"

Never run two `start_swarm.sh` at once (the script refuses). `STAGGER=5` (default) delays the second drone's take-off.

## How a run works now (no barrier)

1. **Plan.** `plan_blocks` splits the area into two contiguous blocks (south/north) with lane spacing set by each drone's own altitude,
   lane ends trimmed to what the camera sees, and the split chosen so both drones' predicted survey times (including transit from the
   launch point) are equal. Every lane carries the altitude it was planned for.
2. **Each drone** flies its lanes (as a moving carrot, so it can react at once), then goes straight on to its delivery queue, then
   reports `idle`. Nobody waits for the other drone.
3. **Immediate delivery.** A drone that confirms a survivor inside its `auto_zone` (the rows only its camera covers, with a 3 m margin)
   claims it (`auto_serve`, with position), delivers, and resumes its lane. The GCS binds the claim to the fused target and never
   queues it for anyone else. A target inside its finder's zone is held back `claim_grace_s` (2.5 s) so the claim can arrive first.
4. **Everything else** (targets seen from the shared rows, targets whose finder has no spare kit, targets of a dead drone) is
   assigned by the GCS: `allocate` minimises the time the last drone finishes (24 random-restart greedy insertions, then relocate /
   swap / 2-opt), costed with travel at `cruise_ms`, the delivery cycle, and a reload trip after 6 kits. It re-plans whenever a target,
   a drone state or a lane changes; a delivery in progress is kept.
5. **Lane stealing** is a safety net: an IDLE drone takes an unstarted lane from the busier one if that helps by more than 8 s. A lane
   is never moved twice and keeps its planned altitude (so the coverage guarantee holds).
6. **Verification.** Before releasing, the drone looks from the refine altitude: it needs one of ITS OWN tracks within 3 m whose
   sighting count keeps rising. Otherwise it refuses (`rejected`), uses no kit, and the GCS drops the target.
7. **Failure.** A drone silent while its peer is fresh is declared dead; its lanes and targets go to the survivor and the GCS sends
   RTL. If everyone goes stale at once it is treated as a stall (wait, abort after 90 s), not as two losses.
8. **Stop early.** With the survivor count known (10), the survey stops the moment 10 are found: unflown lanes are withdrawn, the drones leave the lane
   they are on, and the remaining deliveries are re-balanced over both. If a target is then refused as false, the lanes come back. (`--total-survivors 0` turns it off)
9. **Finish.** All targets delivered or refused, all lanes flown, all drones idle: `final`, everyone returns to launch.

## Uneven people (survivors concentrated in one drone's rows)

`uneven_test.py` builds 28 cases (5/5, 7/3, 9/1, 10/0 and the mirrors, across four shapes; the split is measured on the blocks the planner
really flies) and flies them through the harness; `uneven_batch.sh` runs them in Gazebo. Model results with the current design:
5/5 about 4.2 min, 7/3 about 5.1, 9/1 about 5.7, 10/0 about 6.1 (the real mission code in the end-to-end test: 10/0 5.66, 9/1 5.27).
Why they are slower: the drone that finds everything also does the delivering, and with only 6 kits its late finds go to the other
drone, which delivers them one after another. Adopted: a drone keeps 1 kit out of its immediate claims (`reflex_reserve`, at most 5 claims),
so the GCS can place late finds: uneven mean 5.46 to 5.31, worst 6.66 to 6.28, random worst 6.65 to 6.08.
Tried and rejected (measured worse or no better): serving GCS-assigned deliveries at lane boundaries, density-aware stealing by a busy drone
(59 steals, 5.46 to 5.51 uneven and 4.86 to 5.59 random), withdrawing a drone's claims while the other is idle, and parking the idle drone near
the busier one's next lane (5.30 to 5.29). The density / busy-steal / gate switches remain in `gcs_core.py` CFG, off, for further experiments.

## Measured and modelled results (kinematic harness, 60 random scenarios, launch outside, 10 survivors)

| Design | Mean | Under 5 min |
| --- | --- | --- |
| Old: barrier, legacy lanes, deliver after the survey | 7.45 min | 0/60 |
| v7 at the measured 8.9 m/s | 5.05 min | 24/60 |
| v7 at 10 m/s / 11 m/s / 12 m/s | 4.68 / 4.39 / 4.18 min | 42 / 54 / 58 of 60 |

Speeds above 8.9 m/s have NOT been measured on the aircraft (needs a cruise test at higher WP_SPD). The real mission code agrees
with the harness within about 0.2 min on the scenarios compared. Nothing has run in Gazebo yet.

**Known weak spot.** When the survivors are concentrated in one drone's rows (splits like 10/0 or 1/9) that drone does the work
alone, runs out of kits and reloads while the other idles: 6 to 7 min in the must-test set. `survivors=10` (foresight) helps those
cases and hurts the balanced ones, so it is off by default (`--survivors 10`).

## Tools

| Tool | What it does |
| --- | --- |
| `gcs_core.py` | All the logic (fusion, allocation, planner, flows, failover). No ROS |
| `gcs_coordinator.py` | ROS 2 node for the GCS laptop. `--survey-alts 30,35`, `--cruise-ms 10`, any CFG key as `--name value` |
| `rescue_mission_v4.py` | Drone side: unified loop, carrot lanes, reflex, verification, reload, `--start-delay` |
| `scn.py`, `make_scenario.py`, `sweep_scenarios.py`, `must_test.py` | Three independent scenario controls (shape, launch point, people; launch always OUTSIDE the area, 10 survivors) and the automatic must-test set |
| `sim_harness.py` | Fast kinematic model (a scenario in about a second) used to compare designs |
| `mission_sil.py`, `test_mission_sil.py`, `ros_stubs/` | Run the REAL mission programs and coordinator in virtual time without ROS or Gazebo |
| `test_gcs_core.py` | 78 unit and model checks |
| `run_timeline.py` | Per-drone timeline from the mission logs (lanes, claims, drops, refusals), measured from the first plan and from each drone's first lane |
| `coord_report.py` | Added to `score.txt`: releases per drone, immediate deliveries, steals, rejections, deaths |
| `inject_fault.sh` | `uavN:mission@S` or `uavN:mavros@S` as the 5th argument of `start_swarm.sh` (not SITL: lockstep stalls both drones) |

Scenario controls: `gen:shape=SEED,launch=SEED,people=SEED[,dist=M,bearing=DEG,layout=clustered,...]`. `must_test_batch.sh 1|2|3|faults`
runs the generated set in Gazebo.

## Settings not measured yet (gcs_core.py CFG)

`reload_s` 60, `land_s` 10, `takeoff_s` 10, `dead_after_s` 10, `stall_abort_s` 90, `claim_grace_s` 2.5, `zone_margin_m` 3, `steal_margin_s` 8,
launch clearance 0.3 m, and the delivery cycle at 15 m (extrapolated from the 8 m / 5 m measurements: 10.5 s + vertical metres / 2 m/s).
The sighting-count key of `ai_node` (tried: n, count, sightings, hits) decides whether verification can judge freshness; if the key is
missing the drone falls back to "any own track within 3 m".

## Not covered

Wind (the sim's wind does not reach the airframe), GPS error, battery, kit swing at 15 m, a real detector, the real camera at height,
two drones landing together in the 12 ft grid, link loss to the GCS in flight.
