#!/usr/bin/env python3
"""Summarise the GCS coordinator's decisions for one run.   coord_report.py RUN_FOLDER [--rtf 0.8]
Reads RUN/gcs_log.jsonl (written by gcs_coordinator.py). Times are wall-clock; --rtf converts to
sim time (sim seconds = wall seconds x rtf; the Rev 11 doc measured about 0.8 with no Gazebo window)."""
import json, os, sys
D = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith('--') else '.'
rtf = float(sys.argv[sys.argv.index('--rtf') + 1]) if '--rtf' in sys.argv else 0.8
p = os.path.join(D, 'gcs_log.jsonl')
if not os.path.exists(p):
    print('no gcs_log.jsonl in', D); sys.exit(0)
R = [json.loads(l) for l in open(p) if l.strip()]
t0 = next((r['t'] for r in R if r['kind'] == 'plan'), R[0]['t'])
m = lambda s: '%.1f min wall / %.1f min sim' % (s / 60, s * rtf / 60)
print('== GCS COORDINATOR')
bar = next((r for r in R if r['kind'] == 'barrier'), None)
alloc = [r for r in R if r['kind'] == 'allocated']
rel = [r for r in R if r['kind'] == 'release']
if bar:
    print('survey phase (start -> every living drone done): %s, %d targets fused' % (m(bar['t'] - t0), bar['targets']))
if alloc:
    a = alloc[0]
    print('first allocation: predicted delivery makespan %.1f s  routes %s' % (a['makespan_s'], a['routes']))
if rel and bar:
    act = rel[-1]['t'] - bar['t']
    print('delivery phase actual: %s  (predicted %.1f s sim = %.1f s wall)' % (m(act), alloc[0]['makespan_s'], alloc[0]['makespan_s'] / rtf))
    print('   -> if actual sim time >> predicted, revise deliver_base_s / deliver_s_per_m / cruise_ms in gcs_core.py')
    print('mission (start -> last release): %s' % m(rel[-1]['t'] - t0))
for u in sorted({r['uav'] for r in rel}):
    print('  %s: %d releases' % (u, sum(1 for r in rel if r['uav'] == u)))
for r in R:
    if r['kind'] == 'dead':
        print('DEAD  %s at +%.0f s wall (%s) during the %s phase' % (r['uav'], r['t'] - t0, r['why'], r['phase']))
    elif r['kind'] == 'survey_taken_over':
        print('TAKEOVER  %s took %d extra survey lane(s)' % (r['uav'], r['extra_lanes']))
    elif r['kind'] == 'replan':
        print('REPLAN  at +%.0f s: %s' % (r['t'] - t0, r['why']))
    elif r['kind'] == 'stall':
        print('STALL  at +%.0f s: %s' % (r['t'] - t0, r['why']))
    elif r['kind'] == 'stall_cleared':
        print('STALL CLEARED  after %.0f s' % r['after_s'])
    elif r['kind'] == 'abort':
        print('ABORT  %s' % r['why'])
n_re = sum(q == 'reload' for a in alloc[-1:] for v in a['routes'].values() for q in v)
print('reload trips in the last allocation:', n_re, '| allocations made:', len(alloc), '| final state:', 'done' if any(r['kind'] == 'done' for r in R) else 'NOT done')
