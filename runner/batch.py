#!/usr/bin/env python3
"""Many runs: scenarios x seeds x detector settings, several at once (SIM_SPEC Phase 8).

    source env.sh && python runner/batch.py config/batches/core.yaml
    python runner/batch.py config/batches/core.yaml --dry-run      # list the runs only
    python runner/batch.py config/batches/core.yaml --parallel 2

A batch file (config/batches/*.yaml):
    id: core
    scenarios: [config/scenarios/base_rect.yaml, ...]
    seeds: [11, 21, 31]                 # optional: replaces each scenario's seed
    detector_variants:                  # optional: name -> detector settings over the scenario's
      perfect: {}
      noisy: {miss_rate: 0.05, false_pos_per_ha: 0.1, geo_noise_m: 0.5}
    parallel: 3                         # optional, default config/sim.yaml batch.max_parallel

Each run is a scenario copy with its own id (<id>-s<seed>-<variant>, so worlds never collide)
run by runner/run_scenario.py in its own port block (1..parallel). Output:
results/batch/<id>_<time>/
    scenarios/            the generated scenario copies
    <run id>/             each run's folder (metrics.json, summary.json, logs)
    summary.csv / .md     one row per run, then totals; summary.json (everything)
"""
import argparse
import csv
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent

COLUMNS = [("run", "run"), ("shape", "shape"), ("seed", "seed"), ("variant", "detector"), ("result", "result"),
           ("served", "served"), ("err_max", "max err m"), ("wasted", "wasted"), ("mission_s", "mission s"),
           ("coverage", "coverage %"), ("all_found_s", "all found s"), ("recall", "recall"),
           ("precision", "precision"), ("min_sep", "min sep m"), ("failsafes", "failsafes"), ("wall_s", "wall s"),
           ("note", "note")]


def expand(batch):
    """The run list: [(run id, scenario dict, variant name)]."""
    runs = []
    variants = batch.get("detector_variants") or {"default": {}}
    for path in batch["scenarios"]:
        base = yaml.safe_load(open(ROOT / path))
        for seed in batch.get("seeds") or [base["seed"]]:
            for vname, det in variants.items():
                sc = json.loads(json.dumps(base))
                sc["seed"] = int(seed)
                sc["detector"] = {**(sc.get("detector") or {}), **(det or {})}
                sc["id"] = f"{base['id']}-s{seed}-{vname}"
                runs.append((sc["id"], sc, vname))
    ids = [r[0] for r in runs]
    if len(ids) != len(set(ids)):
        raise ValueError("two runs would get the same id: check scenario ids, seeds and variant names")
    return runs


def cleanup(out, sim, block):
    """Kill anything left from a run: its SITL instances and any process naming its folder."""
    per = int(sim["batch"]["instances_per_block"])
    pats = [f"-I {sim['drones'][d]['sitl_instance'] + block * per}$" for d in sim["drones"]] + [str(out)]
    killed = []
    for pat in pats:
        r = subprocess.run(["pgrep", "-f", "--", pat], capture_output=True, text=True)
        for pid in r.stdout.split():
            if int(pid) == os.getpid():
                continue
            try:
                os.kill(int(pid), signal.SIGKILL)
                killed.append(pid)
            except ProcessLookupError:
                pass
    return killed


def row_of(rid, vname, out, rc, wall):
    m = json.load(open(out / "metrics.json")) if (out / "metrics.json").exists() else {}
    s = json.load(open(out / "summary.json")) if (out / "summary.json").exists() else {}
    err = (m.get("delivery_error_m") or {}).get("max") if isinstance(m.get("delivery_error_m"), dict) else None
    fs = sum(len(v) for v in (m.get("failsafes") or {}).values())
    failed = [k for k, v in (s.get("checks") or {}).items() if not v]
    note = s.get("refused") or m.get("stopped") or "; ".join(failed)[:120] or ""
    if m.get("errors"):
        note = (note + " | " if note else "") + "; ".join(f"{d}: {e}" for d, e in m["errors"].items())[:160]
    return {"run": rid, "shape": m.get("shape"), "seed": m.get("seed"), "variant": vname,
            "result": "PASS" if s.get("passed") else ("REFUSED" if s.get("refused") else ("CRASH" if not m else "FAIL")),
            "served": None if not m else f"{m.get('people_served')}/{m.get('people_total')}", "err_max": err,
            "wasted": m.get("kits_wasted"), "mission_s": m.get("mission_time_s"), "coverage": m.get("search_coverage_pct"),
            "all_found_s": m.get("time_all_detected_s"), "recall": m.get("detector_recall"),
            "precision": m.get("detector_precision"), "min_sep": m.get("min_separation_m"), "failsafes": fs,
            "wall_s": round(wall), "note": note, "exit": rc}


def write_summary(bdir, batch, rows, started):
    with open(bdir / "summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=[k for k, _ in COLUMNS] + ["exit"])
        w.writeheader()
        w.writerows(rows)
    fmt = lambda v: "" if v is None else (f"{v:.2f}" if isinstance(v, float) else str(v))  # noqa: E731
    lines = [f"# Batch {batch['id']} ({time.strftime('%Y-%m-%d %H:%M', time.localtime(started))})", "",
             f"{len(rows)} runs, {sum(r['result'] == 'PASS' for r in rows)} PASS. "
             f"Wall time {(time.time() - started) / 60:.0f} min.", "",
             "| " + " | ".join(h for _, h in COLUMNS) + " |", "|" + "---|" * len(COLUMNS)]
    lines += ["| " + " | ".join(fmt(r[k]) for k, _ in COLUMNS) + " |" for r in rows]
    done = [r for r in rows if r["mission_s"] is not None]
    if done:
        ms = [r["mission_s"] for r in done]
        cov = [r["coverage"] for r in done if r["coverage"] is not None]
        errs = [r["err_max"] for r in done if r["err_max"] is not None]
        lines += ["", "Totals over runs that produced metrics:",
                  f"- mission time: mean {sum(ms) / len(ms):.0f} s, min {min(ms):.0f} s, max {max(ms):.0f} s "
                  f"(target 300 s, cap 1800 s)",
                  f"- coverage: min {min(cov):.2f} %" if cov else "- coverage: n/a",
                  f"- worst delivery error: {max(errs):.3f} m" if errs else "- delivery error: n/a"]
    (bdir / "summary.md").write_text("\n".join(lines) + "\n")
    (bdir / "summary.json").write_text(json.dumps({"batch": batch, "rows": rows}, indent=1))


def main():
    if "RS_PROJECT_ROOT" not in os.environ:
        sys.exit("source env.sh first")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("batch", type=Path)
    ap.add_argument("--parallel", type=int)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    sim = yaml.safe_load(open(ROOT / "config/sim.yaml"))
    batch = yaml.safe_load(open(args.batch))
    runs = expand(batch)
    par = int(args.parallel or batch.get("parallel") or sim["batch"]["max_parallel"])
    if args.dry_run:
        for rid, sc, v in runs:
            print(f"{rid:40s} shape {sc['area']['shape']:10s} detector {sc['detector']}")
        print(f"{len(runs)} runs, {par} at a time")
        return
    bdir = ROOT / "results/batch" / f"{batch['id']}_{time.strftime('%Y%m%d_%H%M%S')}"
    (bdir / "scenarios").mkdir(parents=True)
    started = time.time()
    plog = open(bdir / "progress.log", "w")

    def log(msg):
        line = f"[{time.strftime('%H:%M:%S')}] {msg}"
        print(line, flush=True)
        plog.write(line + "\n")
        plog.flush()

    log(f"batch {batch['id']}: {len(runs)} runs, {par} at a time -> {bdir}")
    queue = list(runs)
    free = list(range(1, par + 1))
    active = {}                      # block -> (run id, variant, out, Popen, start)
    rows = []
    try:
        while queue or active:
            while queue and free:
                rid, sc, vname = queue.pop(0)
                block = free.pop(0)
                spath = bdir / "scenarios" / f"{rid}.yaml"
                spath.write_text(yaml.safe_dump(sc, sort_keys=False))
                out = bdir / rid
                p = subprocess.Popen([sys.executable, str(HERE / "run_scenario.py"), str(spath), "--block", str(block),
                                      "--out", str(out)], stdout=open(bdir / f"{rid}.out", "w"),
                                     stderr=subprocess.STDOUT, start_new_session=True)
                active[block] = (rid, vname, out, p, time.time())
                log(f"start {rid} (block {block})")
                time.sleep(20)       # stagger start-ups: generation and SITL boot are the heavy part
            for block in list(active):
                rid, vname, out, p, t = active[block]
                if p.poll() is None and time.time() - t < float(sim["batch"]["wall_timeout_s"]) + 300:
                    continue
                if p.poll() is None:
                    log(f"{rid}: runner did not stop; killing it")
                    os.killpg(p.pid, signal.SIGKILL)
                killed = cleanup(out, sim, block)
                row = row_of(rid, vname, out, p.returncode, time.time() - t)
                if killed:
                    row["note"] = (row["note"] + " | " if row["note"] else "") + f"killed {len(killed)} leftovers"
                rows.append(row)
                write_summary(bdir, batch, rows, started)
                log(f"done  {rid}: {row['result']} served {row['served']} mission {row['mission_s']} s "
                    f"coverage {row['coverage']} % ({row['wall_s']} s wall) {row['note']}")
                del active[block]
                free.append(block)
            time.sleep(5)
    except KeyboardInterrupt:
        log("interrupted: stopping the active runs")
        for block, (rid, vname, out, p, t) in active.items():
            os.killpg(p.pid, signal.SIGINT)
        time.sleep(30)
        for block, (rid, vname, out, p, t) in active.items():
            cleanup(out, sim, block)
    write_summary(bdir, batch, rows, started)
    log(f"batch done: {sum(r['result'] == 'PASS' for r in rows)}/{len(rows)} PASS -> {bdir / 'summary.md'}")


if __name__ == "__main__":
    main()
