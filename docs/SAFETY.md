# Safety layer: who does what when something goes wrong

Written 2026-12-18, after the critical review (`REVIEW_2026-12-18.md`, items 2 and 3).

The rule behind every row below: the drones must stay apart and must never fight over a
drone. That holds even when our software is gone (the Jetson crashed, the GCS laptop died,
the radio dropped).

**Three layers, from the bottom up:**

1. **ArduPilot**, on the Pixhawk, always running: failsafes and RTL (return to launch).
2. **rs_drone**, on the Jetson: flies the mission in GUIDED mode and reacts to the GCS.
3. **rs_gcs**, on the GCS laptop: keeps the drones apart with altitude layers, the launch
   pad and the separation monitor.

**What each layer may rely on:** a lower layer must be safe on its own. A higher layer may
add coordination, but must never undo a lower layer's decision.

## The failsafe table

All heights are above the launch spot. Layer = `search.altitude_m` + drone index ×
`coordination.search_altitude_stagger_m`: 50 m for drone1, 65 m for drone2.

| Trigger | Who acts | Action | Height on the way home | Launch pad | Tested |
|---|---|---|---|---|---|
| Battery ≤ `battery.low_voltage_v` (19 V) for 10 s (`BATT_LOW_TIMER` default) | ArduPilot (`BATT_FS_LOW_ACT 2`) | RTL | Climbs straight up to `RTL_ALT_M` = own layer, then flies home on it. RTL never descends on the way (4.7.3 `mode_rtl.cpp`). `RTL_CONE_SLOPE 0`, so it climbs fully even near home | Lands without asking. rs_gcs sees mode RTL or task `override` and clears nobody else for the pad until it has landed | `tools/safety_check.py --case battery` |
| Battery critical | — | **not set**: `BATT_CRT_VOLT` and `BATT_FS_CRT_ACT` are To confirm | — | — | no |
| The pilot flips the RC mode switch, or the EKF failsafe (`FS_EKF_ACTION` default 1 = LAND) | ArduPilot / the pilot | whatever mode was chosen | RTL: as above. LAND: straight down where it is | rs_gcs holds the pad, as above | the same path as the battery case (mode leaves GUIDED) |
| The autopilot leaves GUIDED without rs_drone asking (any of the rows above) | rs_drone | **Hands off:** stops sending setpoints, reports task `override`, waits until landed. Never switches back to GUIDED | — | — | unit test + battery case |
| GCS link lost: no assignment for `coordination.gcs_lost_s` (15 s) while flying | rs_drone | Stops the current step (a descent to a person is abandoned, nothing is released), climbs straight up to its layer and holds in place. Carries on where it was when the link is back | Stays on its own layer | Never takes off or lands without the GCS (the pad needs it). Holding in place, not over the pad, so the other drone can still land | `tools/safety_check.py --case link` |
| GCS link lost: what the GCS does | rs_gcs | After `coordination.status_timeout_s` (5 s) without status, logs "link lost". While that drone was last seen in the air, clears nobody else for the pad (it may be landing under a failsafe) | — | Held | unit test + link case |
| rs_drone fails (an error, a timeout) | rs_drone | Flies home on its own layer itself: straight up first, then across. Lands through the pad (asks the GCS). If that fails, or the GCS link is down: ArduPilot RTL, then hands off | Own layer | Asks for it. The RTL fallback lands without asking, and rs_gcs then holds the pad | unit test only |
| rs_drone or the Jetson is dead | ArduPilot | Nothing, until the battery failsafe. **No companion-loss failsafe yet** (see open items) | RTL on own layer (`RTL_ALT_M` is in the params file, not only set at run time) | rs_gcs sees no status → pad held | no |
| RC link lost | ArduPilot (`FS_THR_ENABLE` default 1) | RTL | Own layer | Held, as above | no (SITL has no RC loss) |
| Operator ABORT, then the GCS link is lost | rs_drone | GCS-lost rule: holds on its layer. If the operator cannot recall: battery failsafe RTL | Own layer | — | no |
| Operator RECALL | rs_drone | Straight up to its layer, home, waits for the pad, lands | Own layer | One drone at a time | web check |

## Live results (2026-12-18)

- **Link cut, `results/safety/link_20261218_113855/`: PASS 9/9.**
  - The link to drone1 was cut for 40 s as it started descending to a person.
  - drone1 noticed after 15 s, at 28 m on the way down. It climbed back to 49.7 m, released
    nothing, and held.
  - The GCS logged "link lost" after 5 s and held the launch pad. When the link came back,
    drone1 went back to the same person.
  - The mission still served 10/10 (max error 0.564 m, 0 wasted, 751 s). The drones were
    never closer than 22.5 m.
- **Battery failsafe, `results/safety/battery_20261218_122944/`: PASS 12/12.**
  - drone2's battery read 18.5 V as it started descending to a person.
  - ArduPilot switched it to RTL 16 s later. It climbed back to its 65 m layer and flew home
    on it: no point below 60 m away from the pad. rs_drone kept its hands off.
  - The GCS held the launch pad for 108 s, until drone2 had landed, and cleared nobody else.
  - The RECALL reached the GCS, and drone1 landed. Closest distance 101 m.
  - `RTL_ALT_M` read back from both autopilots: 65 m and 50 m.
  - The first run passed 11/11, but its RECALL never reached the GCS: `operator_cli` sent
    one message, and it was lost while the connection was being set up. The check that
    needed the RECALL passed for the wrong reason: drone1 simply served everyone.
  - Fixed: the CLI now sends each command 3 times, the GCS node treats repeats within 5 s
    as one command, and the check now requires "operator: RECALL" in the GCS log.
  - The web page's buttons were never affected; they call the GCS directly.
  - Side result: drone2 failed after finishing its search, and the GCS gave its people to
    drone1, which served all 10 with one reload. Failover of deliveries already works when
    the failed drone's search is done. Failover of an unfinished search is step 5.

## Where the settings live

| Setting | Value | Source |
|---|---|---|
| `RTL_ALT_M` per drone | its layer | `tools/gen_params.py` → `generated/params/rs_<drone>.parm` (load on that drone's Pixhawk too); rs_drone sets it again before take-off from the layer the GCS gives |
| `RTL_CONE_SLOPE` | 0 | `config/mission.yaml` `safety.rtl_cone_slope` (proposed) |
| `BATT_LOW_VOLT`, `BATT_FS_LOW_ACT` | 19 V, RTL | `config/drone.yaml` `battery.low_voltage_v` (Vamshi 2026-12-17) |
| `coordination.gcs_lost_s` | 15 s | `config/mission.yaml`, derived 3 × `resend_s` (proposed) |
| `coordination.status_timeout_s` | 5 s | `config/mission.yaml` (proposed) |

## Why FS_GCS_ENABLE stays off

ArduPilot's own GCS failsafe triggers when the Pixhawk stops hearing MAVLink heartbeats
from a ground station.

In our design the GCS never talks MAVLink to the Pixhawks; it talks to rs_drone. The only
MAVLink peer is MAVROS on the Jetson, so ArduPilot's GCS failsafe would watch the wrong
link.

The GCS-loss rule is therefore in rs_drone, which knows when the GCS goes quiet. This
changes if a direct GCS ↔ Pixhawk MAVLink link is added (review item 4).

## Remaining risks (not solved by this layer)

1. **Two failsafe landings at once.** If both drones are under autopilot control at the
   same moment (both batteries low, or both Jetsons dead), both RTL to homes 2.5 m apart.
   They arrive on different layers, but their final descents are not coordinated.
   - Mitigation today: the pilot takes over by RC.
   - Possible fix: different `RTL_ALT_FINAL_M` per drone (hover, don't land), or rally
     points 20 m apart. Both need the venue layout.
2. **No companion-loss failsafe.** If the Jetson dies, the drone hovers in GUIDED until the
   battery failsafe fires. ArduPilot's `GUID_TIMEOUT` and `FS_OPTIONS` don't cover a
   position target that simply stops changing.
   - Options: a watchdog on the Pixhawk (Lua script: no setpoint for N s → RTL), or a
     direct GCS ↔ Pixhawk link.
3. **No geofence:** `geofence.margin_m` is To confirm. Once given, the fence is uploaded as
   an ArduPilot inclusion polygon with action RTL.
4. **The GCS keeps its mission only in memory.** If the laptop crashes and the GCS is
   restarted, it starts a new mission. The drones hold on their layers (GCS-lost rule), but
   the new GCS doesn't know what was served.
5. **A drone lost for good** (crashed, or silent until the battery fails) is not yet
   replaced. Its area and its people stay with it. That is Phase 6 step 5.
6. **The sim's radio is perfect apart from the injected cut:** no delay, no partial loss,
   no bandwidth limit.

## Values to confirm (Vamshi)

- `coordination.gcs_lost_s` = 15 s, proposed: how long the drone waits before holding.
- `safety.rtl_cone_slope` = 0, proposed.
- Battery critical voltage and action (`BATT_CRT_VOLT`, `BATT_FS_CRT_ACT`).
- `geofence.margin_m`.
- Whether the real drones fly with an RC transmitter on (it decides the RC-loss row, and
  who can take over).
