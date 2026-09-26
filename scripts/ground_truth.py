#!/usr/bin/env python3
import re, csv, os
text = open(os.path.expanduser('~/ardupilot_gazebo/worlds/iris_runway.sdf')).read()
OUT = os.path.expanduser('~/rescueswarm_sim/ground_truth.csv')
rows = [(m.group(1), float(m.group(2).split()[0]), float(m.group(2).split()[1]))
        for m in re.finditer(r'<name>(human_\d+)</name>.*?<pose>([^<]+)</pose>', text, re.S)]
with open(OUT, 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['name','x','y'])
    for r in rows: w.writerow(r)
print(f'{len(rows)} humans -> {OUT}')
