#!/usr/bin/env python3
# Usage: sensor_probe.py [duration_s=15] [save_every_sim_s=0]
import time, os, sys, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float64
from cv_bridge import CvBridge

DUR  = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0
SAVE = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
OUT  = os.path.expanduser('~/rescueswarm_sim/frames')

class Probe(Node):
    def __init__(s):
        super().__init__('sensor_probe')
        rel = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        s.br, s.cam, s.lid, s.alt, s.last = CvBridge(), [], [], None, -1e9
        s.create_subscription(Image, '/camera/image_raw', s.on_img, rel)
        s.create_subscription(LaserScan, '/lidar/scan', s.on_scan, rel)
        s.create_subscription(Float64, '/mavros/global_position/rel_alt', s.on_alt, qos_profile_sensor_data)
        os.makedirs(OUT, exist_ok=True)
    def ts(s, m): return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    def on_alt(s, m): s.alt = m.data
    def on_scan(s, m): s.lid.append(s.ts(m))
    def on_img(s, m):
        t = s.ts(m); s.cam.append(t)
        if SAVE and t - s.last >= SAVE:
            s.last = t
            a = f'{s.alt:05.1f}m' if s.alt is not None else 'noalt'
            cv2.imwrite(f'{OUT}/f_{t:07.1f}s_{a}.jpg', s.br.imgmsg_to_cv2(m, 'bgr8'),
                        [cv2.IMWRITE_JPEG_QUALITY, 90])

def rate(t): return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 1 and t[-1] > t[0] else 0.0
rclpy.init(); n = Probe(); t0 = time.time()
while time.time() - t0 < DUR: rclpy.spin_once(n, timeout_sec=0.1)
w = time.time() - t0
print(f'camera: {len(n.cam):4d} msgs | {len(n.cam)/w:5.1f} Hz wall | {rate(n.cam):5.1f} Hz sim (target 15)')
print(f'lidar : {len(n.lid):4d} msgs | {len(n.lid)/w:5.1f} Hz wall | {rate(n.lid):5.1f} Hz sim (target 5)')
if SAVE: print('frames saved:', len(os.listdir(OUT)), 'in', OUT)
n.destroy_node(); rclpy.shutdown()
