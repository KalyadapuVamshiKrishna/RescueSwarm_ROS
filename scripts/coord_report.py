#!/usr/bin/env python3
"""Summarise the GCS coordinator's decisions for one run.   coord_report.py RUN_FOLDER [--rtf 0.8]
Reads RUN/gcs_log.jsonl (written by gcs_coordinator.py). Times are wall-clock; --rtf converts to sim time
(sim seconds = wall seconds x rtf; the Rev 11 doc measured about 0.8 with no Gazebo window)."""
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
rel = [r for r in R if r['kind'] == 'release']
claims = [r for r in R if r['kind'] == 'claimed']
alloc = [r for r in R if r['kind'] == 'allocated']
bar = next((r for r in R if r['kind'] == 'barrier'), None)
if bar:                                                       # old barrier flow
    print('FLOW: barrier (search, then deliver). Survey phase %s, %d targets fused' % (m(bar['t'] - t0), bar['targets']))
else:
    print('FLOW: no barrier (each drone goes on to deliveries when its own lanes are done; immediate delivery inside its own rows)')
if rel:
    print('mission (start -> last release): %s' % m(rel[-1]['t'] - t0))
    first = rel[0]['t'] - t0
    print('first release at +%.0f s wall; releases per drone: %s' % (first, ', '.join('%s %d' % (u, sum(1 for r in rel if r['uav'] == u)) for u in sorted({r['uav'] for r in rel}))))
    lanes = [x for x in R if x['kind'] == 'lane_done']
    busy = {}
    for u in {x['uav'] for x in rel}:
        last_rel = max(x['t'] for x in rel if x['uav'] == u)
        last_lane = max([x['t'] for x in lanes if x['uav'] == u], default=0.0)
        busy[u] = (last_rel - t0, last_lane - t0 if last_lane else None)
    for u, (a, b) in sorted(busy.items()):
        print('  %s: last release +%.0f s, last lane finished %s' % (u, a, ('+%.0f s' % b) if b else 'n/a'))
    print('  (a drone is only idle once BOTH its lanes and its deliveries are finished: compare the two columns)')
print('immediate deliveries (a drone claimed its own detection): %d of %d releases' % (len(claims), len(rel)))
steals = [r for r in R if r['kind'] == 'lane_stolen']
if steals:
    print('lane steals: %d  %s' % (len(steals), ', '.join('%s took %s from %s' % (r['by'], r['lane'], r['from']) for r in steals)))
for x in R:
    if x['kind'] == 'search_stopped':
        print('SURVEY STOPPED at +%.0f s: all %d survivors found, %d unflown lane(s) skipped' % (x['t'] - t0, x['found'], x['lanes_skipped']))
    elif x['kind'] == 'search_resumed':
        print('SURVEY RESUMED at +%.0f s: a target was refused as false, only %d real survivors accounted for' % (x['t'] - t0, x['found']))
n_re = sum(q == 'reload' for a in alloc[-1:] for v in a['routes'].values() for q in v)
print('reload trips in the last allocation: %d | allocations made: %d | final state: %s' % (n_re, len(alloc), 'done' if any(r['kind'] == 'done' for r in R) else 'NOT done'))
if bar and alloc and rel:
    act = rel[-1]['t'] - bar['t']
    print('delivery phase actual %s (predicted %.1f s sim = %.1f s wall)' % (m(act), alloc[0]['makespan_s'], alloc[0]['makespan_s'] / rtf))
for r in R:
    if r['kind'] == 'dead':
        print('DEAD  %s at +%.0f s wall (%s) during the %s phase' % (r['uav'], r['t'] - t0, r['why'], r['phase']))
    elif r['kind'] == 'survey_taken_over':
        print('TAKEOVER  %s took %d extra survey lane(s)' % (r['uav'], r['extra_lanes']))
    elif r['kind'] == 'rejected':
        print('REJECTED  target %s refused by %s: %s' % (r.get('gid'), r['uav'], r['why']))
    elif r['kind'] == 'stall':
        print('STALL  at +%.0f s: %s' % (r['t'] - t0, r['why']))
    elif r['kind'] == 'stall_cleared':
        print('STALL CLEARED  after %.0f s' % r['after_s'])
    elif r['kind'] == 'abort':
        print('ABORT  %s' % r['why'])
