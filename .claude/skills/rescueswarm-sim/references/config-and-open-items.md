# Config source of truth and To-confirm values (SIM_SPEC.md Sections 2 and 7)

`config/drone.yaml` and `config/mission.yaml` start from the Section 2 tables.
A value marked **To confirm** is never guessed: ask Vamshi, then write the
answer into the YAML, the spec's Section 2 table (status → Confirmed), and
PROGRESS.md. In YAML, leave an unconfirmed value as `null` with a
`# TO CONFIRM: <what is needed>` comment so code fails loudly instead of
running with a made-up number.

## Confirmed (as of spec rev 10, 2026-12-04)

- X quadcopter; Pixhawk 6C, ArduPilot Copter
- Hobbywing X6-SE 280KV integrated motor+ESC, 2270 prop, DroneCAN
- Revogreen 6S 22000 mAh solid-state Li-ion, 22.8 V, XT90
- Centre plate 220×220 mm carbon; Jetson Orin Nano 8 GB (JetPack 6.2)
- Arducam IMX477, 6 mm CS lens, pointing down; also guides kit drop
- ZED-F9P RTK rover via GCS corrections; HM30 video link not simulated
- 6 kits per drone, 20×10×5 cm each, pod ≤2.5 kg
- Limits: ≤10 kg per drone, ≤25 kg both
- Mission: 10 ha area, shape unknown; 12×12 ft launch grid outside the area;
  exactly 10 people; 30 min cap, team target <5 min (clock stops at landing);
  delivery ≤1 m; drop only with RTK Fixed or visual lock; search ≥30 m
  (detector trained 15–40 m); star topology via one GCS, no drone-to-drone,
  no cellular/public Wi-Fi; operator: start/abort/recall only, manual
  override by RC/GCS/RTL; early finisher starts delivering at once,
  deliveries balanced; failover to the surviving drone

## To confirm (Section 7) — phase that blocks on it

| Item | Blocks |
|---|---|
| All-up weight per drone, with 6 kits and without | Phase 2 |
| Motor-to-motor diagonal and arm length (old notes say 1000 mm: not confirmed) | Phase 2 |
| Hobbywing X6-SE thrust vs throttle table, 6S, 2270 prop | Phase 2 |
| Battery pack mass | Phase 2 |
| Speed limits (don't reuse 12 m/s from the hexacopter internship) | Phase 2 |
| Camera resolution + frame rate, measured FOV of 6 mm lens, mount position | Phase 4 |
| YOLO26s-P2 weights path on the lab PC | Phase 4 |
| Search altitude and delivery height | Phase 5 |
| Kit mass, release/lowering method, timing | Phase 5 |
| Reload procedure and reload time | Phase 5 |
| May drones fly outside the polygon while searching? | Phase 5 |
| Minimum separation between drones | Phase 6 |
| Venue location (sim origin) and expected wind | Phases 3, 7 |
| Wind speed for M9 | Phase 7 |
| Sample KML areas, if any | Phase 3 |

## When a value arrives

1. Update the YAML (with units in the key or comment, e.g. `auw_kg`).
2. Update the Section 2 table in the Claude doc (Vamshi) and re-export
   `docs/SIM_SPEC.md`, or note the pending change in PROGRESS.md.
3. Tick it off in PROGRESS.md "To confirm".
4. If any phase already used a placeholder for it, re-run that phase's check.
