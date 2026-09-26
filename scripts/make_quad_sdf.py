#!/usr/bin/env python3
"""Regenerate both RescueSwarm drone models from BOM Rev 11.
Starts from the flight-proven rescueswarm_quad_2 SDF (plugins, sensors, lift geometry) and writes
rescueswarm_quad (port 9002, topics rescueswarm/...) and rescueswarm_quad_2 (port 9012, rescueswarm_2/...).
Usage: make_quad_sdf.py [liftdrag_area_m2]"""
import math, os, re, shutil, sys, xml.etree.ElementTree as ET
H = os.path.expanduser('~')
MODELS, WORLD = f'{H}/ardupilot_gazebo/models', f'{H}/ardupilot_gazebo/worlds/iris_runway.sdf'
REPO = f'{H}/rescueswarm_sim'

# ------------------------- BOM Rev 11 inputs -------------------------
AUW_KG      = 10.165          # Aircraft BOM total (incl. 6 x 200 g kits)
DIAG_M      = 1.000           # item 1.02: ~1000 mm motor-to-motor
PROP_D_M    = 23 * 0.0254     # items 2.01/2.02: MF23P-M 23 in
MODULE_KG   = 0.390           # items 2.01/2.02: motor + ESC + prop
PROP_KG     = 0.065           # ASSUMPTION: prop share of the 390 g module
ARM_KG      = 0.055           # item 1.01: CF tube
KV, V_NOM   = 160, 44.4       # A6-M-12S KV160, GenX 12S nominal
LOADED      = 0.72            # loaded-RPM rule from the Simulation Guide
BODY_BOX    = (0.30, 0.30, 0.20)   # ASSUMPTION: central mass envelope
GEAR_Y, GEAR_Z, GEAR_LEN = 0.22, -0.28, 0.50   # item 1.06 tall gear (ASSUMED dims)
SENSOR_LINKS_KG = 0.035       # imu + camera + lidar links, modelled separately
# LiftDrag area: scaled from the flight-validated quad_2 (0.0045 @ cp 0.16, 565 rad/s, ~8 kg).
# Corrected by the rotor-speed check in phase3_tests.py -> pass its suggestion as argv[1].
AREA = float(sys.argv[1]) if len(sys.argv) > 1 else 0.00236
# ---------------------------------------------------------------------

L = DIAG_M / 2; XY = L / math.sqrt(2); R = PROP_D_M / 2; CP = 0.70 * R
OMEGA = KV * V_NOM * LOADED * 2 * math.pi / 60
motor_kg = MODULE_KG - PROP_KG
central = AUW_KG - 4 * MODULE_KG - 4 * ARM_KG
base_mass = AUW_KG - 4 * PROP_KG - SENSOR_LINKS_KG
r1, r2 = 0.06, L
arm_i = ARM_KG * (r2**3 - r1**3) / (3 * (r2 - r1))
W, D, Hh = BODY_BOX
ixx = central * (D*D + Hh*Hh) / 12 + 4 * motor_kg * XY*XY + 2 * arm_i
izz = central * (W*W + D*D) / 12 + 4 * motor_kg * L*L + 4 * arm_i
p_izz = PROP_KG * PROP_D_M**2 / 12
p_ixx = 0.55 * p_izz   # thin disc = izz/2 exactly; +10% for hub thickness keeps ixx+iyy > izz (Gazebo rejects equality)
for nm, a, c in (('prop', p_ixx, p_izz), ('base_link', ixx, izz)):
    if not (a > 0 and c > 0 and 2*a > c*1.001 and a + c > a):
        raise SystemExit(f'invalid inertia for {nm}: ixx=iyy={a}, izz={c}')
SPAWN_Z = -GEAR_Z + 0.018 + 0.02
sgn = lambda v: -1.0 if float(v) < 0 else 1.0

bak = f'{REPO}/snapshots/models_pre_rev11'
if not os.path.exists(bak):
    os.makedirs(bak)
    for n in ('rescueswarm_quad', 'rescueswarm_quad_2'):
        shutil.copytree(f'{MODELS}/{n}', f'{bak}/{n}')
    shutil.copy(WORLD, f'{bak}/iris_runway.sdf')

tree = ET.parse(f'{bak}/rescueswarm_quad_2/model.sdf'); root = tree.getroot(); model = root.find('model')
link = lambda n: model.find(f"link[@name='{n}']")
b = link('base_link')
b.find('inertial/mass').text = f'{base_mass:.3f}'
I = b.find('inertial/inertia')
I.find('ixx').text, I.find('iyy').text, I.find('izz').text = f'{ixx:.4f}', f'{ixx:.4f}', f'{izz:.4f}'
for el in b.findall('collision') + b.findall('visual'):
    nm = el.get('name', ''); size = el.find('geometry/box/size')
    if size is not None: size.text = ' '.join(f'{v:.2f}' for v in BODY_BOX)
    if nm.startswith('arm_'):
        t = el.find('pose').text.split()
        t[0], t[1] = f'{sgn(t[0])*XY/2:.4f}', f'{sgn(t[1])*XY/2:.4f}'
        el.find('pose').text = ' '.join(t); el.find('geometry/cylinder/length').text = f'{L:.3f}'
    if nm.startswith('skid_'):
        t = el.find('pose').text.split()
        t[1], t[2] = f'{sgn(t[1])*GEAR_Y:.3f}', f'{GEAR_Z:.3f}'
        el.find('pose').text = ' '.join(t); el.find('geometry/cylinder/length').text = f'{GEAR_LEN:.2f}'
for i in range(4):
    r = link(f'rotor_{i}'); t = r.find('pose').text.split()
    t[0], t[1] = f'{sgn(t[0])*XY:.4f}', f'{sgn(t[1])*XY:.4f}'; r.find('pose').text = ' '.join(t)
    r.find('inertial/mass').text = f'{PROP_KG:.3f}'
    ri = r.find('inertial/inertia')
    ri.find('ixx').text, ri.find('iyy').text, ri.find('izz').text = f'{p_ixx:.3e}', f'{p_ixx:.3e}', f'{p_izz:.3e}'
    for c in r.iter('cylinder'): c.find('radius').text = f'{R:.4f}'
for p in model.findall('plugin'):
    if 'lift' in p.get('filename', '').lower():
        t = p.find('cp').text.split(); t[0] = f'{sgn(t[0])*CP:.4f}'; p.find('cp').text = ' '.join(t)
        p.find('area').text = f'{AREA:.5f}'
for c in model.iter('control'):
    m = c.find('multiplier'); m.text = f'{sgn(m.text)*OMEGA:.1f}'

for name, port, pref in (('rescueswarm_quad', 9002, 'rescueswarm/'), ('rescueswarm_quad_2', 9012, 'rescueswarm_2/')):
    model.set('name', name); model.find('.//fdm_port_in').text = str(port)
    for t in model.iter('topic'): t.text = re.sub(r'^rescueswarm(_2)?/', pref, t.text)
    txt = ('<?xml version="1.0" ?>\n<!-- GENERATED by make_quad_sdf.py from BOM Rev 11. Do not hand-edit. -->\n'
           + ET.tostring(root, encoding='unicode') + '\n')
    for d in (f'{MODELS}/{name}', f'{REPO}/models/{name}'):
        os.makedirs(d, exist_ok=True); open(f'{d}/model.sdf', 'w').write(txt)

w = open(f'{bak}/iris_runway.sdf').read()
w = re.sub(r'(<uri>model://rescueswarm_quad(?:_2)?</uri>\s*<pose[^>]*>)\s*(\S+)\s+(\S+)\s+\S+',
           lambda m: f'{m.group(1)}{m.group(2)} {m.group(3)} {SPAWN_Z:.2f}', w)
open(WORLD, 'w').write(w); os.makedirs(f'{REPO}/worlds', exist_ok=True); open(f'{REPO}/worlds/iris_runway.sdf', 'w').write(w)

print(f"AUW {AUW_KG} kg | base_link {base_mass:.3f} kg + 4 props x {PROP_KG} kg")
print(f"rotors at +-{XY:.4f} m | prop R {R:.4f} m | cp {CP:.4f} m | max {OMEGA:.1f} rad/s | area {AREA:.5f} m^2")
print(f"inertia Ixx=Iyy {ixx:.4f}  Izz {izz:.4f} kg m^2 | prop Izz {p_izz:.2e}")
print(f"prop clearance: {L*math.sqrt(2)*1000:.0f} mm between hubs vs {2*R*1000:.0f} mm needed "
      f"(margin {(L*math.sqrt(2)-2*R)*1000:.0f} mm) | spawn z {SPAWN_Z:.2f} m")
print("wrote both models + world (backup of old ones in snapshots/models_pre_rev11)")
