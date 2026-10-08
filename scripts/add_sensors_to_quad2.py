import re, pathlib
H = pathlib.Path.home()
src = (H/'ardupilot_gazebo/models/rescueswarm_quad/model.sdf').read_text()
dstp = H/'ardupilot_gazebo/models/rescueswarm_quad_2/model.sdf'
d = dstp.read_text()
if 'camera_link' in d: raise SystemExit('quad_2 already has sensors, nothing done')
INERTIAL = '<inertial><mass>0.01</mass><inertia><ixx>1e-6</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1e-6</iyy><iyz>0</iyz><izz>1e-6</izz></inertia></inertial>'
blocks = []
for n in ['camera_link', 'lidar_link']:
    b = re.search(r'<link name="%s">.*?</link>' % n, src, re.S).group(0)
    blocks.append(b.replace('<link name="%s">' % n, '<link name="%s">%s' % (n, INERTIAL), 1))
for n in ['camera_joint', 'lidar_joint']:
    blocks.append(re.search(r'<joint name="%s" type="fixed">.*?</joint>' % n, src, re.S).group(0))
add = '\n    '.join(blocks).replace('<topic>rescueswarm/', '<topic>rescueswarm_2/')
i = d.rfind('</model>')
dstp.write_text(d[:i] + '    ' + add + '\n  ' + d[i:])
print('added camera + lidar to quad_2 (topics rescueswarm_2/...)')
