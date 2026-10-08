#!/usr/bin/env python3
# Save N camera frames, 1 sim-second apart.  Usage: snap.py LABEL [N=3]
import sys, os, time, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
LABEL = sys.argv[1]; N = int(sys.argv[2]) if len(sys.argv) > 2 else 3
OUT = os.path.expanduser('~/rescueswarm_sim/frames'); os.makedirs(OUT, exist_ok=True)
class Snap(Node):
    def __init__(s):
        super().__init__('snap'); s.br = CvBridge(); s.last = -1e9; s.n = 0
        s.create_subscription(Image, '/camera/image_raw', s.cb,
                              QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE))
    def cb(s, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t - s.last < 1.0 or s.n >= N: return
        s.last = t; s.n += 1
        p = f'{OUT}/{LABEL}_{s.n}.jpg'
        cv2.imwrite(p, s.br.imgmsg_to_cv2(m, 'bgr8'), [cv2.IMWRITE_JPEG_QUALITY, 92])
        print('saved', p)
rclpy.init(); n = Snap(); t0 = time.time()
while rclpy.ok() and n.n < N and time.time() - t0 < 20: rclpy.spin_once(n, timeout_sec=0.5)
if n.n < N: print(f'only {n.n}/{N} frames - is the bridge running?')
n.destroy_node(); rclpy.shutdown()
