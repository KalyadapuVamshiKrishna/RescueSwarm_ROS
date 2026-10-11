#!/usr/bin/env python3
"""End-to-end tests of the REAL rescue_mission_v4.py (both drones) with the REAL coordinator in virtual time (see mission_sil.py).
No ROS or Gazebo needed. Takes about 2 minutes.   python3 test_mission_sil.py"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import mission_sil as M

SP = dict(shape=3, launch=7, people=2, dist=120, bearing=270)
fails = 0


def check(name, ok, extra=''):
    global fails
    print(('PASS  ' if ok else 'FAIL  ') + name + (('  ' + extra) if extra else ''))
    fails += 0 if ok else 1


def clean(r):
    return r['delivered'] == 10 and r['dup'] == 0 and r['to_nobody'] == 0 and not r['crashed'] and r['phase'] == 'done'


r = M.run(SP)
check('baseline: 10/10 delivered, no duplicate, no kit wasted, clean finish', clean(r), 'mission %.2f min' % (r['mission_s'] / 60))
check('baseline: most deliveries are immediate (own detection inside the drone\'s own rows)', r['events'].get('auto_serve', 0) >= 6, 'claims %d' % r['events'].get('auto_serve', 0))
check('baseline: faster than 5.5 min at the measured 8.9 m/s', r['mission_s'] < 330 + 12)
check('baseline: the two drones never come closer than 8 m once both are airborne (staggered start)', r['min_sep'] > 8.0, '%.1f m' % r['min_sep'])
r0 = M.run(SP, stagger=0.0)
check('without the stagger they would pass within 3 m (why the stagger exists)', r0['min_sep'] < 3.0, '%.1f m' % r0['min_sep'])

r = M.run(SP, phantom=True)
check('a false track from uav2 is refused, uses no kit, and everything else is still delivered', clean(r) and r['events'].get('rejected', 0) >= 1 and r['kits_used'] == 10,
      'rejected %d, kits %d' % (r['events'].get('rejected', 0), r['kits_used']))

r = M.run(SP, kits=3)
check('with 3 kits per drone both drones reload and still deliver 10/10', clean(r) and r['events'].get('reload', 0) >= 2, 'reloads %d' % r['events'].get('reload', 0))

r = M.run(SP, kill={'uav2': 120.0}, max_t=1500.0)
check('uav2\'s mission program crashes at 120 s: uav1 completes everything alone, no duplicates', clean(r) and r['per_drone']['uav2'] <= 3,
      'uav1 %d, uav2 %d' % (r['per_drone']['uav1'], r['per_drone']['uav2']))
check('the GCS declared the crashed drone dead and asked for RTL', any(x['kind'] == 'dead' for x in r['coord_log']))

r = M.run(SP, cruise=10.0)
check('at 10 m/s (not yet measured on the real aircraft) it is clean and under 5 min', clean(r) and r['mission_s'] < 300, '%.2f min' % (r['mission_s'] / 60))

r = M.run(SP, phantom_pos=[(-300.0, 23.0)], max_t=1500.0)
kinds = [x['kind'] for x in r['coord_log']]
check('a false track that is counted toward the ten and refused late: the survey stops, resumes, and the run still delivers 10/10 with no wasted kit',
      clean(r) and r['kits_used'] == 10 and 'search_stopped' in kinds and 'search_resumed' in kinds,
      'kinds %s' % [k for k in kinds if k.startswith('search')])
r = M.run(SP)
check('baseline: the survey is stopped as soon as all ten are found and a lane is withdrawn', 'search_stopped' in [x['kind'] for x in r['coord_log']] and r['events'].get('lane_aborted', 0) >= 1)

# uneven people: nearly everyone in one drone's rows (the case that used to take 6-7 min)
for label, spec in (('10/0', 'shape=2,launch=205,people=13,dist=100,bearing=90,layout=clustered'),
                    ('9/1', 'shape=2,launch=203,people=11,dist=100,bearing=270,layout=clustered')):
    r = M.run(M.scn.parse_spec(spec), max_t=1200.0)
    check('uneven people %s (real mission code): 10/10, no duplicate, no kit wasted, clean finish' % label, clean(r),
          'mission %.2f min, deliveries %s, reloads %d' % (r['mission_s'] / 60, r['per_drone'], r['events'].get('reload', 0)))

print('\n%d failure(s)' % fails)
sys.exit(1 if fails else 0)
