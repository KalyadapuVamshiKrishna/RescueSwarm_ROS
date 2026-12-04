#!/usr/bin/env python3
"""ai_node - survivor detection + geolocation + deduplication.

Detector: red-blob colour threshold (PLACEHOLDER - replace detect() with a trained
model later; everything downstream stays the same).
Geolocation: pixel -> ray through the nadir camera -> rotated by the drone's full
attitude -> intersected with flat ground. Uses only the drone's own pose.

Publishes:
  /ai/detection           String   'PERSON_DETECTED' | 'NO_DETECTION'  (every frame)
  /ai/confidence          Float32  best blob roundness 0..1            (every frame)
  /ai/target_coordinates  Point    latest sighting, local ENU m (x=east, y=north)
  /ai/targets             String   JSON list of CONFIRMED targets (latched, 1 Hz)
  /ai/warnings            String   camera-stale warnings
"""
import json, math, os, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, NavSatFix
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import String, Float32
from cv_bridge import CvBridge
import cv2

# Camera model: must match the camera block in the drone SDF
W, H, HFOV = 640, 480, 1.5
FX = FY = (W / 2) / math.tan(HFOV / 2)
CX, CY = W / 2, H / 2
CAM_OFFSET = (0.10, 0.0, -0.05)   # camera_link pose in the SDF, body frame (fwd, left, up)

MIN_AREA_PX  = 15    # 0.5 m pole at 20 m is ~9 px across (~60 px^2)
DEDUP_M      = 4.0   # sightings closer than this = same survivor
CONFIRM_HITS = 3     # sightings before a target is trusted
MAX_TILT_DEG = 25.0  # ignore frames taken during hard manoeuvres
MIN_ALT_M    = 2.0
HOME_EXCLUDE_M = 8.0  # ignore detections this close to home (launch pad, parked drones)
CSV = os.path.expanduser('~/rescueswarm_sim/detections.csv')

def rotate(q, v):
    """Rotate vector v by unit quaternion q = (x, y, z, w)."""
    x, y, z, w = q; vx, vy, vz = v
    tx, ty, tz = 2*(y*vz - z*vy), 2*(z*vx - x*vz), 2*(x*vy - y*vx)
    return (vx + w*tx + (y*tz - z*ty), vy + w*ty + (z*tx - x*tz), vz + w*tz + (x*ty - y*tx))

class AINode(Node):
    def __init__(s):
        super().__init__('ai_node')
        s.csv = s.declare_parameter('csv', CSV).value   # per-drone results file
        s.br, s.pose, s.fix, s.last_img, s.tracks = CvBridge(), None, None, time.time(), []
        img_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        s.create_subscription(Image, '/camera/image_raw', s.on_image, img_qos)
        s.create_subscription(PoseStamped, '/mavros/local_position/pose',
                              lambda m: setattr(s, 'pose', m), qos_profile_sensor_data)
        s.create_subscription(NavSatFix, '/mavros/global_position/global',
                              lambda m: setattr(s, 'fix', m), qos_profile_sensor_data)
        s.det_pub  = s.create_publisher(String,  '/ai/detection', 10)
        s.conf_pub = s.create_publisher(Float32, '/ai/confidence', 10)
        s.pt_pub   = s.create_publisher(Point,   '/ai/target_coordinates', 10)
        s.warn_pub = s.create_publisher(String,  '/ai/warnings', 10)
        s.tgt_pub  = s.create_publisher(String,  '/ai/targets', latched)
        s.create_timer(1.0, s.publish_targets)
        s.create_timer(2.0, s.check_camera)
        s.get_logger().info('ai_node up: red-blob detector (placeholder) + geolocation')

    # ---- detection (the only placeholder part) ----
    def detect(s, frame):
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (0, 120, 80), (10, 255, 255)) | \
               cv2.inRange(hsv, (170, 120, 80), (180, 255, 255))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        out = []
        for c in cnts:
            a = cv2.contourArea(c)
            if a < MIN_AREA_PX: continue
            _, r = cv2.minEnclosingCircle(c)
            m = cv2.moments(c)
            out.append((m['m10']/m['m00'], m['m01']/m['m00'], a, min(1.0, a/(math.pi*r*r + 1e-6))))
        return out

    def on_image(s, msg):
        s.last_img = time.time()
        dets = s.detect(s.br.imgmsg_to_cv2(msg, 'bgr8'))
        s.det_pub.publish(String(data='PERSON_DETECTED' if dets else 'NO_DETECTION'))
        s.conf_pub.publish(Float32(data=float(max((d[3] for d in dets), default=0.0))))
        if s.pose is None: return
        for u, v, _, _ in dets:
            g = s.geolocate(u, v)
            if g:
                s.add(*g)
                s.pt_pub.publish(Point(x=g[0], y=g[1], z=0.0))

    # ---- geolocation ----
    def geolocate(s, u, v):
        p, o = s.pose.pose.position, s.pose.pose.orientation
        if p.z < MIN_ALT_M: return None
        q = (o.x, o.y, o.z, o.w)
        if rotate(q, (0, 0, 1))[2] < math.cos(math.radians(MAX_TILT_DEG)): return None
        # Camera pitched +90 deg in the SDF: image up = body forward, image right = body right.
        # Ray in body frame (x fwd, y left, z up):
        a, b = (u - CX) / FX, (v - CY) / FY
        d = rotate(q, (-b, -a, -1.0))          # ray in ENU
        if d[2] > -1e-3: return None
        o = rotate(q, CAM_OFFSET)              # camera position relative to drone centre, ENU
        t = (p.z + o[2]) / -d[2]               # flat ground at the EKF origin height
        return p.x + o[0] + t*d[0], p.y + o[1] + t*d[1], p.z

    # ---- deduplication: altitude-weighted mean, low sightings count more ----
    def add(s, x, y, alt):
        if math.hypot(x, y) < HOME_EXCLUDE_M: return
        w = 1.0 / max(alt, 1.0) ** 2
        for tr in s.tracks:
            cx, cy = tr['sx']/tr['sw'], tr['sy']/tr['sw']
            if math.hypot(cx - x, cy - y) < DEDUP_M:
                tr['sw'] += w; tr['sx'] += w*x; tr['sy'] += w*y; tr['hits'] += 1
                if tr['hits'] == CONFIRM_HITS:
                    s.get_logger().info(f"CONFIRMED target #{tr['id']} @ ({cx:.1f}, {cy:.1f})")
                return
        s.tracks.append({'id': len(s.tracks), 'sw': w, 'sx': w*x, 'sy': w*y, 'hits': 1})

    def publish_targets(s):
        out = []
        for tr in s.tracks:
            if tr['hits'] < CONFIRM_HITS: continue
            x, y = tr['sx']/tr['sw'], tr['sy']/tr['sw']
            e = {'id': tr['id'], 'x': round(x, 2), 'y': round(y, 2), 'hits': tr['hits']}
            if s.fix and s.pose:   # approximate lat/lon, for reporting only
                p = s.pose.pose.position
                e['lat'] = s.fix.latitude + (y - p.y) / 111320.0
                e['lon'] = s.fix.longitude + (x - p.x) / (111320.0 * math.cos(math.radians(s.fix.latitude)))
            out.append(e)
        s.tgt_pub.publish(String(data=json.dumps(out)))
        with open(s.csv, 'w') as f:
            f.write('id,x,y,hits,confirmed\n')
            for tr in s.tracks:
                f.write(f"{tr['id']},{tr['sx']/tr['sw']:.2f},{tr['sy']/tr['sw']:.2f},"
                        f"{tr['hits']},{int(tr['hits'] >= CONFIRM_HITS)}\n")

    def check_camera(s):
        if time.time() - s.last_img > 3.0:
            s.warn_pub.publish(String(data='CAMERA_STALE: no image for >3 s'))

def main(args=None):
    rclpy.init(args=args); n = AINode()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    n.publish_targets(); n.destroy_node(); rclpy.shutdown()

if __name__ == '__main__':
    main()
