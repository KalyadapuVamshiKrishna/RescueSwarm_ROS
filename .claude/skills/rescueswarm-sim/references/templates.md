# Templates

## docs/PROGRESS.md

```markdown
# RescueSwarm sim — progress

Last updated: YYYY-MM-DD (session N)

## Current phase
Phase N — <name>. Status: not started | in progress | awaiting Vamshi's OK | done
Today's step: <one line>

## Done
| Phase | Finished | Acceptance evidence | Learning note |
|---|---|---|---|

## Steps in the current phase
- [x] step — commit <hash>
- [ ] step

## Open blockers
- <what is blocked, why, who must act>

## To confirm (SIM_SPEC Section 7) — still missing
- [ ] item (blocks Phase N)

## Decisions made
- YYYY-MM-DD: <decision> — <why> (approved by Vamshi)

## Changed thresholds
- <threshold>: spec (proposed) X → now Y, YYYY-MM-DD
```

## docs/learning/phase-N.md

```markdown
# Phase N — <name>

## What we built
<3–6 lines: files and what each does>

## New concepts, in plain words
### <Concept>
<what it is, why we need it, an example from our system>

## Formulas and derived numbers
<formula, inputs with source (drone.yaml key or measurement), result>

## How to run it
    <exact commands, in order, including sourcing and venv>

## How to tell it works
<the acceptance test, expected output, the numbers we got>

## What went wrong and why
<each failure: symptom → cause → fix; also added to TROUBLESHOOTING.md>
```

## docs/TROUBLESHOOTING.md entry

```markdown
### <symptom as the user sees it, e.g. exact error line>
- **Cause:** <plain words>
- **Fix:** <commands>
- **Seen:** YYYY-MM-DD, Phase N
```
