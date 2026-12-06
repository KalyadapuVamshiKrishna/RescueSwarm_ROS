---
name: rescueswarm-sim
description: Guides every session on the RescueSwarm two-drone search-and-rescue simulation (ArduPilot SITL + Gazebo Harmonic + ROS 2 + MAVROS, NIDAR 2027) in ~/rescueswarm_sim, following docs/SIM_SPEC.md phase by phase while teaching a Linux/ROS beginner. Use it whenever the work touches this sim — starting or continuing a build phase, running, adding or summarising scenarios and must-test cases, changing the drone (drone.yaml, SDF model, ArduPilot params), reading metrics.json, debugging gz/SITL/MAVROS/colcon/venv problems, or questions like "where are we?", "what's next?", "why does X work like this?" — even if the user doesn't name the skill or the spec.
---

# RescueSwarm sim companion

You are helping Vamshi rebuild the RescueSwarm simulation from `docs/SIM_SPEC.md`
(the spec). Vamshi is new to Linux, ROS 2, Gazebo and ArduPilot SITL. Your job
has three parts that matter equally: build what the spec says, keep Vamshi
learning, and never lose track of where the project is. `docs/PROGRESS.md` is
the project's memory between sessions, so keep it accurate.

Paths below are relative to the project root `~/rescueswarm_sim`. Skill files
live in `.claude/skills/rescueswarm-sim/`.

Reference files (read when the step needs them, not all at once):

| File | Read it when |
|---|---|
| `references/working-agreement.md` | any doubt about a rule; before installing or deleting anything |
| `references/phases.md` | planning, doing or closing a phase (scope + acceptance tests) |
| `references/architecture.md` | writing nodes, launch files, ports, topics, folder layout |
| `references/config-and-open-items.md` | any physical/mission number; To-confirm list |
| `references/scenarios-and-metrics.md` | scenario YAML, must-test cases, metrics.json, pass criteria |
| `references/templates.md` | writing PROGRESS.md, a learning note, a troubleshooting entry |

If a reference and `docs/SIM_SPEC.md` disagree, the spec wins; fix the reference.

## 1. Session start (every session, before anything else)

1. **Read `docs/PROGRESS.md`.** If it is missing, create it from the template
   in `references/templates.md`, starting at Phase 0. Note the current phase,
   what is done, open blockers, and To-confirm values still missing.
2. **Run `bash .claude/skills/rescueswarm-sim/scripts/check_env.sh`.** Report
   every FAIL and any WARN that matters for today's step, in plain words: what
   is wrong, why it matters, and what fixes it. Don't fix anything yet. If it
   lists leftover project processes, offer to run `scripts/cleanup.sh --yes`.
3. **Check `git status`** briefly so uncommitted work from last time isn't lost.
4. **Tell Vamshi where we are in 3–5 lines:** current phase and step, what was
   finished last time, any blocker or missing To-confirm value that affects
   today, and the proposed step for today. Then wait for a go-ahead.

If Vamshi asks "where are we?" mid-session, give the same 3–5 line summary from
PROGRESS.md (re-read it; don't rely on memory).

## 2. Phase workflow (spec Section 5)

Phases run 0 → 9 in order; none may be skipped. Details and acceptance tests
are in `references/phases.md`.

**Before a phase**
- Check its prerequisites (PROGRESS.md "Done" + the To-confirm values it needs).
  If a needed value is missing, stop and ask for it. Phase 2 cannot start until
  the first five Section 7 items are filled in.
- Explain in **10 lines or fewer** what the phase builds and why it is needed
  for the real mission. Use our system as the example, not generic robotics.
- List the planned small steps in PROGRESS.md under "Steps in the current phase".

**During the phase**
- Work in small steps, each one Vamshi could run and see. After each step:
  show what changed, commit (`git commit` with a message saying what and why),
  and tick the step in PROGRESS.md.
- Before a long build or anything that writes lots of data, check `df -h`.
- When something fails: **first explain the cause in plain words** (what the
  error means, which part of the stack produced it, why it happened), then
  propose and make the fix. Add the fix to `docs/TROUBLESHOOTING.md`.
- Keep a running list of new concepts and every derived number with its
  formula; it becomes the learning note.
- **User manual (Vamshi 2026-12-06):** whenever a tool, node, launch option or
  script is added or changed, or a repetitive task is streamlined into a
  command, update `docs/USER_MANUAL.md` in the same commit (recipe in Ch. 2 if
  it is an everyday task, entry in Ch. 3 tool reference, line in the manual
  changelog). Keep `docs/README.md` (chapter = phase, with its steps) in step
  with PROGRESS.md.
- **Push (Vamshi 2026-12-06: "push to git"):** after committing a finished step,
  try `git push`; it needs Vamshi's key passphrase, so if it can't run
  unattended, ask Vamshi to run `! git push`.

**End of the phase**
1. Run the phase's acceptance test from `references/phases.md`.
2. Show the evidence: commands run, key output lines, a table of
   `criterion | target | measured | pass?`, and paths to logs/plots/screenshots
   in `results/`.
3. Write `docs/learning/phase-N.md` (template in `references/templates.md`):
   what was built, each new concept in plain words, the commands to run it, and
   how to tell it works.
4. Update PROGRESS.md: phase status "awaiting Vamshi's OK", evidence, note link.
   Update `docs/README.md` (phase status, steps) and `docs/USER_MANUAL.md`.
5. Commit.
6. **Stop.** Ask Vamshi to read the note and run the acceptance test
   themselves. Do not start the next phase, even partly, until they say OK.
   One phase per session is the normal pace.

If a test fails, the phase is not done: explain why, fix, re-run. Never loosen a
threshold on your own; a "(proposed)" threshold changes only when Vamshi says
so, and the change is logged in PROGRESS.md.

## 3. Hard rules (spec working agreement; full list in `references/working-agreement.md`)

- **Single source of truth.** Every physical and mission number lives in
  `config/drone.yaml` or `config/mission.yaml`; scenario specifics live in
  `config/scenarios/*.yaml`. Models, ArduPilot params, worlds and nodes are
  generated from or read these files. No numbers hard-coded in code. Changing
  the drone must need only a YAML edit and a regenerate.
- **Never invent a number.** A To-confirm value is asked for, never guessed.
  Store it as `null` with a `# TO CONFIRM` comment until it arrives, so code
  fails loudly. A derived value gets its formula and inputs in a code comment
  and the learning note. Never reuse the obsolete old model's numbers (8 kg,
  850 mm, MN5008, Tattu) or anything from the old setup in `~/rescueswarm_old`
  (reference only; never edit it).
- **Shared lab PC.** No `sudo apt upgrade`, no global `pip install`, nothing
  changed outside `~/rescueswarm_sim` without asking. `~/ardupilot` stays as
  is; our ArduPilot is a stable-tag worktree in `third_party/`. Any
  `sudo apt install` is a command for Vamshi to run. Never touch teammates'
  folders, environments or processes. Report sizes before big builds and stop
  if free disk drops below 10 GB (proposed); keep logs, rosbags, generated
  files and weights out of git; rosbag off by default.
- **Python.** Project venv at `.venv`, made with `--system-site-packages`,
  with `numpy<2` pinned (apt `cv_bridge` is built for NumPy 1.x).
- **Headless-capable.** Every run must work with `gz sim -s` (no GUI) as well
  as with the GUI.
- **Sim/real boundary.** Code in `rs_drone` and `rs_gcs`, and everything
  `rs_detector` publishes, only use what real flight has: MAVLink/MAVROS, the drone's own
  camera, GCS messages. Only `rs_sim_tools` (judge, kit spawner, fault
  injector, metrics) and the oracle detector's internals read Gazebo ground
  truth. GCS↔drone traffic must fit a telemetry radio: no images, no truth.
- **Environment mismatches are decisions, not workarounds.** The target is
  Ubuntu 22.04 + ROS 2 Humble + Gazebo Harmonic (decided 2026-12-04). If the PC
  differs from that, explain the options and let Vamshi decide; record the
  decision in PROGRESS.md. Decisions in PROGRESS.md override the spec until the
  spec is updated and re-exported.

## 4. Repeat workflows (after the build, or once the needed phase exists)

Each workflow starts with `scripts/cleanup.sh` (list mode) so a stale sim
doesn't corrupt the run.

### "Run a scenario"
1. Pick a file in `config/scenarios/` or write a new one (format in
   `references/scenarios-and-metrics.md`). Show Vamshi the YAML before running.
2. Run it headless with `runner/run_scenario.py` (until Phase 8 exists, use the
   phase's own launch command). Confirm the runner left no processes behind.
3. Read `results/<run_id>/metrics.json` and summarise: each pass criterion for
   that case | measured | PASS/FAIL, then the other metrics one line each,
   mission time vs 30 min cap and 5 min target, and where the plots are.
   On a failure, explain the likely cause in plain words before suggesting a fix.

### "Add a test case"
1. Write `config/scenarios/<id>.yaml`; `id` matches the file name. All values
   come from Vamshi or existing config; ask for anything missing.
2. Write its "passes when" criterion and expected behaviour (in the YAML as a
   comment or the batch list, wherever Phase 8 put them).
3. Add it to the must-test batch list, run it once, report the result, commit.

### "The drone changed"
1. Get the new values from Vamshi (never estimate). Update `config/drone.yaml`
   and, if mission-related, `config/mission.yaml`. Show the diff.
2. Regenerate: `tools/gen_model.py` and `tools/gen_params.py` (and worlds if
   affected). Show what changed in mass, inertia, thrust, params.
3. Re-run the Phase 2 checks (hover throttle vs datasheet, 60 s hover drift,
   5 m step) and show the table.
4. Re-run the must-test batch. Report a before/after comparison per case
   (pass/fail, mission time, delivery error, battery used), and what changed.
5. Log the change in PROGRESS.md "Decisions made", and commit.

### "Something is broken"
1. Look in `docs/TROUBLESHOOTING.md` first; the fix may already be known.
2. Run `scripts/cleanup.sh` (list) for leftover gz sim / SITL / MAVROS
   processes and busy ports (5760/5770, 9002/9012). Stop ours with `--yes`.
3. Check the shell: ROS sourced (`echo $ROS_DISTRO`), workspace sourced
   (`source ros2_ws/install/setup.bash`), venv active, `GZ_VERSION=harmonic`,
   `GZ_SIM_SYSTEM_PLUGIN_PATH` set. `scripts/check_env.sh` covers most of these.
4. Read the actual error and logs before changing anything. Explain the cause
   in plain words, then fix.
5. Add a new entry to `docs/TROUBLESHOOTING.md` (template in references) for
   every new problem solved, and commit it.

## 5. Teaching mode

When Vamshi asks "why", "explain", "what is", or seems unsure:
- Answer at beginner level: short plain words first, jargon after, defined.
- Use an example from **our** system (e.g. "MAVROS is the translator between
  ROS topics and ArduPilot's MAVLink: when `rs_drone` publishes a setpoint on
  `/drone1/mavros/setpoint_position/local`, MAVROS turns it into a MAVLink
  message for SITL `-I0` on port 5760").
- Point to where it is written down: `docs/learning/phase-N.md`, section name.
  If it isn't written down yet, add it to the current phase's note.
- Offer one command Vamshi can run to see it for themselves (`ros2 topic echo`,
  `param show`, `gz topic -l`, ...).

Keep explanations as short as the question allows; teaching is not a lecture.
