# Scenarios, must-test cases, metrics (SIM_SPEC.md Section 6)

A scenario is one YAML file in `config/scenarios/`. Changing a test = editing
that file or using the panel, never editing code.

## Format (values are examples only, not defaults to copy)

```yaml
id: lshape-seed07-wind
seed: 7
area: {shape: l_shape, area_ha: 10}          # rectangle | strip | l_shape | irregular
launch: {placement: random_outside, min_dist_m: 20, max_dist_m: 150}
survivors: {count: 10, poses: [standing, sitting, lying]}
drones: {count: 2, kits_per_drone: 6}
detector: {mode: oracle, miss_rate: 0.05, false_pos_per_ha: 0.1, geo_noise_m: 0.5}
faults:
  wind: {speed_ms: 5, dir_deg: 270, turbulence: 1}
  drone_loss: {drone: drone2, at_s: 120}
limits: {timeout_s: 1800}
```

Name files `mNN-<short-case>.yaml` for must-test cases and
`<shape>-seedNN-<fault>.yaml` for others; `id` matches the file name.

## Must-test cases (run by `runner/batch.py` on every change)

| ID | Case | Passes when |
|---|---|---|
| M1 | Rectangle, launch beside the long side, no faults | All 10 served ≤1 m; time logged vs 5 min target |
| M2 | Long narrow strip, launch at far end | Same as M1 |
| M3 | L-shape (concave) | Search covers 100% of polygon |
| M4 | Irregular polygon, launch at a corner | Same as M1 |
| M5 | People <3 m apart | Each counted once and served |
| M6 | Person on edge or in a corner | Detected and served |
| M7 | One drone lost mid-search | Other finishes search + all deliveries |
| M8 | One drone lost mid-delivery | Its targets reassigned; all served |
| M9 | Strong wind + gusts (speed To confirm) | All ≤1 m, or a clear failure report |
| M10 | RTK Fixed lost, no visual lock | No kit released until the gate is met |
| M11 | Detector false positives | No kit wasted on a false target |
| M12 | Operator abort, then recall | Both drones stop and return safely |
| M13 | GCS link lost to one drone for N s | Drone follows link-loss behaviour; mission recovers |
| M14 | Reload: 10 people, 6 kits/drone | Reload without operator input |

The batch list lives in one place (e.g. `config/scenarios/must_test.yaml` or a
list inside `runner/batch.py`, whichever Phase 8 builds). Adding a case = new
YAML + one line in that list.

## metrics.json (every run)

| Metric | Unit |
|---|---|
| Mission time, start to last landing | s |
| Search coverage of polygon | % |
| Time until all 10 detected | s |
| Delivery error per person + max + mean | m |
| Kits wasted or not delivered | count |
| Minimum distance between drones | m |
| Battery used per drone | % |
| Distance flown per drone | m |
| Failsafes and mode changes | list |
| Detector recall and precision | ratio |

## Summarising a run

Report a short table: criterion from the case's "Passes when" | measured |
PASS/FAIL. Then the other metrics in one line each. Always compare mission time
to both the 30 min rule cap and the 5 min team target. If a run failed, say
which criterion, the likely cause in plain words, and where the evidence is
(`results/<run_id>/...`).
