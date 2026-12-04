# Phase 3: World generator

Finished 2026-12-04. Acceptance test passed; waiting for Vamshi's OK.

## What we built

| File | What it does |
|---|---|
| `config/mission.yaml` | Mission numbers: origin, 10 ha area and shape families, launch grid size and distance, 10 survivors, rules |
| `config/scenarios/base_{rect,strip,lshape,irregular}.yaml` | One scenario per shape (spec Section 6 format) |
| `config/sim.yaml` → `people_models` | The three Gazebo Fuel person models, licences, footprints |
| `tools/fetch_assets.sh` | Downloads those models into `third_party/fuel` (inside the project, gitignored) |
| `tools/geo.py` | Polygon maths and metres ↔ latitude/longitude |
| `tools/gen_world.py` | Scenario → `generated/worlds/<id>/` world.sdf, area.kml, truth.json, topdown.png |
| `tools/render_people.py` | Renders the three person models (top and side) to check them |
| `tools/phase3_acceptance.py` | The acceptance test (104 worlds) |

    source env.sh
    bash tools/fetch_assets.sh                                  # once per PC
    python tools/gen_world.py config/scenarios/base_lshape.yaml # one world
    gz sim generated/worlds/base_lshape/world.sdf               # look at it (GUI)
    python tools/phase3_acceptance.py                           # the test, ~1.5 min

To add a test world, copy a scenario file, change `id`, `seed` or `area.shape`, and run
`gen_world.py` on it. No code changes are needed.

## Decisions (Vamshi, 2026-12-04)
- **Origin:** venue unknown, so the ArduPilot test field (CMAC) is a placeholder, marked provisional in mission.yaml.
- **Launch-grid distance:** 20–150 m from the area edge (proposed).
- **People:** Gazebo Fuel models: standing = "Standing person" (CC0), sitting = "Rescue
  Randy Sitting" (CC0), lying = "Rescue Randy" (CC-BY 4.0, credit Open Robotics).

## New concepts, in plain words

### Seeds and repeatable randomness
A **random number generator** isn't really random. It's a formula that produces a
long, random-looking sequence from a starting number, the **seed**. Same seed, same
sequence. `gen_world.py` makes every random choice (shape proportions, rotation,
launch bearing and distance, person positions, poses and headings) from one generator
(numpy PCG64) seeded by the scenario's `seed`, always in the same order. So a seed
*is* a world: the test generates each world twice and checks the files are
byte-identical (sha256 hash).

### Shapes at exactly 10 ha
Each shape is first drawn at a convenient size, then scaled. Area grows with the
square of length, so scaling every point by k = √(target / current) gives the exact
area. Area is measured with the **shoelace formula**:

    A = ½ |Σ (xᵢ·yᵢ₊₁ − xᵢ₊₁·yᵢ)|

| Shape | How it's drawn (ranges in mission.yaml, proposed) |
|---|---|
| rectangle | long/short side ratio 1–2 |
| strip | ratio 6–10 (long and narrow) |
| L-shape | square box minus a corner; arm width 35–55% of the side; area = S²(1 − (1 − f)²) |
| irregular | 6–10 corners, one per equal angle sector, radius ±35% (a "star-shaped" polygon) |

Then each is centred on the origin and given a random heading.

### Inside or outside? (point in polygon)
**Ray casting:** from the point, imagine a ray going east. Count how many edges of the
polygon it crosses. An odd count means inside, even means outside. It works for concave shapes like the L.

### People inside, launch grid outside
- **People:** pick a random point in the area's bounding box. Keep it only if it's
  inside *and* at least footprint radius + 0.5 m from the edge, so the whole body is
  inside ("rejection sampling"). Footprint = the circle that holds the person seen from above.
- **Launch grid** (12 ft = 3.6576 m square): pick a random bearing and a random gap d
  in 20–150 m. Slide the square outward along that bearing until its distance to the
  area equals d, finding the spot by **bisection**: halve the search interval 60 times.
  Distance between two polygons = the smallest point-to-edge distance, or 0 if they overlap.

### Metres ↔ latitude/longitude (WGS84)
The world is built in metres (x east, y north) around the origin. The KML needs
degrees. Near a point, one degree of latitude and longitude are fixed lengths, from
the Earth ellipsoid (WGS84, the model GPS uses):

    M = a(1 − e²) / (1 − e²·sin²φ)^1.5    (north-south radius)
    N = a / √(1 − e²·sin²φ)               (east-west radius)
    lat = lat₀ + y / M,   lon = lon₀ + x / (N·cos φ₀)     (in radians)

At our latitude, the simple "111 320 m per degree" would be 0.34% off, which is 1.7 m
at 500 m. That's too much when deliveries must be within 1 m. The KML read back matches
the polygon to **0.7 mm**.

**Corrected in Phase 4:** WGS84 is right for the real Earth, but in the sim SITL makes
the GPS from Gazebo's metres with ArduPilot's spherical formula, so the sim's
KML/truth must use that same formula (phase-4.md, "One map for the whole sim").
`tools/geo.py` now does. Phase 3 acceptance re-run: PASS.

### KML
KML is the XML format Google Earth uses. A `Polygon` is a list of `lon,lat,alt` points,
with the first point repeated at the end. The competition gives the search area this way.
Their exact file layout is still To confirm (sample KMLs, Section 7).

### Ground truth stays with the judge
`truth.json` holds the exact positions of the people, the polygon and the grid. Only sim
tools and the judge may read it. Drone code gets only the KML and its camera, as in the real event.

### Using Fuel models safely
Fuel models can carry extras. "Rescue Randy Sitting" includes a SubT "Artifact Proximity
Detector" sub-model, downloaded from a retired server. Both Randys have a thermal-camera plugin.
`gen_world.py` copies each model into `generated/models/rs_person_<pose>/`, removes
plugins and nested includes, and points every file reference at the local copy. Worlds
then load with no internet.

**"Rescue Randy" actually stands** (arms out). The render showed it, so `link_pose`
in sim.yaml lays it on its back:
1. roll +90° turns its 1.82 m height into length on the ground;
2. lift it 0.18 m (half its depth) so it rests on the ground;
3. shift it 0.91 m so it's centred on its placement point.

Its footprint is √(0.91² + 0.68²) = **1.14 m**.

## How to tell it works (acceptance test)

104 worlds: the 4 base scenarios plus 25 extra seeds per shape (seeds 1000–1024).

| Criterion (spec) | Measured | Pass |
|---|---|---|
| Same seed gives an identical world | all 104 generated twice: identical sha256 | yes |
| Area 10 ha ± 1% | 9.99999–10.00001 ha | yes |
| All 10 people inside the polygon | 1040/1040, whole footprint inside (358 sitting, 343 standing, 339 lying) | yes |
| Launch grid outside | all 104; gap 23.7–149.0 m (range 20–150) | yes |
| Area KML written | read back: max 0.7 mm from the polygon | yes |
| Top-down image saved | 104 maps | yes |
| (extra) Worlds load in Gazebo | 4 base worlds, headless, no errors | yes |
| (extra) People render correctly | top and side renders, textures, footprints | yes |

Evidence: `results/phase3/acceptance_20261204_175410/` (summary.json, report.txt,
maps/*.png, gz_*.log) and `results/phase3/people_render_20261204_175014/top.png`, `side.png`.

## Not done yet (by design)
- The drones aren't in these worlds yet. Spawning them on the launch grid, with SITL's
  home set to the grid's latitude/longitude, comes with the mission in Phase 5.
- People are placed independently. The special placements in the must-test list
  (M5: people < 3 m apart; M6: on the edge) need scenario options, added with those tests.
- The area outline is drawn in yellow on the ground (`visual.area_outline`, default on).
  The real field may not have one; turn it off for camera tests if it helps detection unfairly.

## What went wrong and why
1. **numpy `True` in JSON again.** Converted with `bool()` (same as Phase 2).
2. **The render saved no pictures.** Gazebo only renders a camera while something
   subscribes to its images. The tool now asks each camera for one frame.
3. **A stray Gazebo after a manual test.** I started Gazebo with `setsid ... &`, which forks, so
   `kill` missed it. I stopped it by its PID. Tools start processes from Python
   (`start_new_session` + `killpg`) instead.
4. **"Rescue Randy" was standing**, not lying. Found on the render, fixed with `link_pose`.
