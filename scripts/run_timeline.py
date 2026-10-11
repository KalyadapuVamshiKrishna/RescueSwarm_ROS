#!/usr/bin/env python3
"""Per-drone timeline of a run, read from its mission logs.   run_timeline.py [RUN_FOLDER]   (default: the newest run)
Times are wall-clock seconds from each drone's own first survey lane (take-off + transit are before that), and also from
the first GCS plan, which is what coord_report's 'mission' time is measured from. Shows lanes, immediate deliveries,
GCS-assigned deliveries, refusals, reloads and idle time, so the late drone and the reason are visible."""
import glob, os, re, sys

run = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob(os.path.expanduser('~/rescueswarm_sim/runs/*_swarm_mission_*')))[-1]
pat = re.compile(r'\[(uav\d)\] \[(?:INFO|WARN|ERROR)\] \[(\d+\.\d+)\] \[[^\]]+\]: (.*)')
ev = {}
for p in sorted(glob.glob(os.path.join(run, 'mission_uav*.log'))):
    for line in open(p, errors='ignore'):
        m = pat.search(line)
        if m:
            ev.setdefault(m.group(1), []).append((float(m.group(2)), m.group(3)))
if not ev:
    sys.exit('no mission_uav*.log lines found in %s' % run)
plan0 = min(t for v in ev.values() for t, msg in v if msg.startswith('plan seq'))
print('run:', os.path.basename(run))
print('first GCS plan = t0; each drone also shown from its own first lane\n')
ends = {}
for u in sorted(ev):
    first_lane = next((t for t, m in ev[u] if m.startswith('survey lane')), plan0)
    print('== %s   first lane at +%.0f s from the first plan (pre-flight, arming, climb, stagger, transit)' % (u, first_lane - plan0))
    last_rel, n_rel, n_auto = None, 0, 0
    for t, m in ev[u]:
        r = t - first_lane
        if m.startswith('survey lane'):
            print('  %+6.0f s  LANE   %s' % (r, m[len('survey lane '):][:60]))
        elif m.startswith('claimed own detection'):
            n_auto += 1
            print('  %+6.0f s  claim  %s' % (r, m.replace('claimed own detection ', '')[:60]))
        elif 'payload released' in m:
            n_rel += 1
            last_rel = t
            print('  %+6.0f s  DROP   %s' % (r, m.split('payload released')[0].strip()[:30] + ' released'))
        elif 'withdrawn' in m or 'REJECTED' in m or 'reloaded' in m or 'staggered' in m or 'nothing left' in m or m == 'RTL' or 'plan seq' in m and 'final' in m:
            print('  %+6.0f s  note   %s' % (r, m[:70]))
    ends[u] = last_rel
    last_lane = [t for t, m in ev[u] if m.startswith('survey lane')]
    if last_lane:
        print('  (last lane started at +%.0f s from this drone\'s first lane)' % (last_lane[-1] - first_lane))
    print('  -> %d releases (%d immediate), last at +%.0f s from the first plan\n' % (n_rel, n_auto, (last_rel or plan0) - plan0))
if len(ends) == 2 and all(ends.values()):
    a, b = sorted(ends.values())
    print('mission end (last release) +%.0f s from the first plan; the earlier drone was done %.0f s before the later one' % (b - plan0, b - a))
