#!/usr/bin/env python3
"""Stand-in survivor detector: red blob -> ground position via nadir camera + drone pose.
Same output contract a trained YOLO+geolocation node will use later (pixel centroid ->
world position), so swapping in the real detector later only replaces the `on_image`
detection step, not this projection/dedup logic.
CALIBRATION: SWAP_UV / FWD_SIGN / RIGHT_SIGN are unverified until the first real run."""
import math, csv, atexit, os
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
import cv2
from cv_bridge import CvBridge

W, H, HFOV = 640, 480, 1.5
FX = FY = (W/2) / math.tan(HFOV/2)
CX, CY = W/2, H/2

SWAP_UV, FWD_SIGN, RIGHT_SIGN = False, 1.0, 1.0   # fix after first run
MIN_AREA_PX, DEDUP_RADIUS_M = 30, 3.0
OUT_CSV = os.path.expanduser('~/rescueswarm_sim/detections.csv')

class Detector(Node):
    def __init__(s):
        super().__init__('red_pole_detector')
        s.br, s.pose, s.targets = CvBridge(), None, []
        rel = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        s.create_subscription(Image, '/camera/image_raw', s.on_image, rel)
        s.create_subscription(PoseStamped, '/mavros/local_position/pose', s.on_pose, qos_profile_sensor_data)
        atexit.register(s.dump_csv)
        s.get_logger().info('red_pole_detector up, waiting for pose + images')

    def on_pose(s, msg): s.pose = msg

    def on_image(s, msg):
        if s.pose is None: return
        frame = s.br.imgmsg_to_cv2(msg, 'bgr8')
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.bitwise_or(cv2.inRange(hsv, (0,100,80), (10,255,255)),
                               cv2.inRange(hsv, (170,100,80), (180,255,255)))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts: return
        c = max(cnts, key=cv2.contourArea)
        area = cv2.contourArea(c)
        if area < MIN_AREA_PX: return
        M = cv2.moments(c)
        s.project(M['m10']/M['m00'], M['m01']/M['m00'], area)

    def project(s, u, v, area):
        p, q = s.pose.pose.position, s.pose.pose.orientation
        if p.z < 0.5: return
        if SWAP_UV: u, v = v, u
        du, dv = u - CX, v - CY
        fwd_m   = FWD_SIGN   * p.z * math.tan(math.atan2(dv, FY))
        right_m = RIGHT_SIGN * p.z * math.tan(math.atan2(du, FX))
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))
        east  = fwd_m*math.cos(yaw) - right_m*math.sin(yaw)
        north = fwd_m*math.sin(yaw) + right_m*math.cos(yaw)
        s.add_target(p.x + east, p.y + north, area)

    def add_target(s, x, y, area):
        for t in s.targets:
            if math.hypot(t[0]-x, t[1]-y) < DEDUP_RADIUS_M:
                t[0] = (t[0]*t[2]+x)/(t[2]+1); t[1] = (t[1]*t[2]+y)/(t[2]+1); t[2] += 1
                return
        s.targets.append([x, y, 1])
        s.get_logger().info(f'NEW target #{len(s.targets)} @ ({x:.1f}, {y:.1f}) area={area:.0f}px')

    def dump_csv(s):
        with open(OUT_CSV, 'w', newline='') as f:
            w = csv.writer(f); w.writerow(['id','x','y','hits'])
            for i, t in enumerate(s.targets): w.writerow([i, round(t[0],2), round(t[1],2), t[2]])
        print(f'\nWrote {len(s.targets)} targets -> {OUT_CSV}')

def main():
    rclpy.init(); n = Detector()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    n.dump_csv(); n.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
