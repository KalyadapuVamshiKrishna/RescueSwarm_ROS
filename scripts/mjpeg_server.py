#!/usr/bin/env python3
# ROS image topic -> MJPEG over HTTP (same kind of stream as ustreamer on the real drone)
# Usage: mjpeg_server.py [topic=/camera/image_raw] [port=8081]
import sys, threading, cv2, rclpy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

TOPIC = sys.argv[1] if len(sys.argv) > 1 else '/camera/image_raw'
PORT  = int(sys.argv[2]) if len(sys.argv) > 2 else 8081
latest = {'jpg': None, 'n': 0}; cv = threading.Condition()

class Sub(Node):
    def __init__(s):
        super().__init__('mjpeg_server'); s.br = CvBridge()
        s.create_subscription(Image, TOPIC, s.cb, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
    def cb(s, m):
        ok, buf = cv2.imencode('.jpg', s.br.imgmsg_to_cv2(m, 'bgr8'), [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            with cv: latest['jpg'] = buf.tobytes(); latest['n'] += 1; cv.notify_all()

class H(BaseHTTPRequestHandler):
    def log_message(s, *a): pass
    def do_GET(s):
        if s.path.startswith('/snapshot'):
            with cv: j = latest['jpg']
            if j is None: s.send_error(503, 'no frame yet'); return
            s.send_response(200); s.send_header('Content-Type', 'image/jpeg')
            s.send_header('Content-Length', str(len(j))); s.end_headers(); s.wfile.write(j); return
        if not s.path.startswith('/stream'): s.send_error(404); return
        s.send_response(200)
        s.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        s.send_header('Cache-Control', 'no-cache'); s.end_headers()
        last = -1
        try:
            while True:
                with cv:
                    cv.wait_for(lambda: latest['n'] != last, timeout=5)
                    j, last = latest['jpg'], latest['n']
                if j is None: continue
                s.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(j))
                s.wfile.write(j); s.wfile.write(b'\r\n')
        except (BrokenPipeError, ConnectionResetError):
            pass

rclpy.init(); node = Sub()
srv = ThreadingHTTPServer(('0.0.0.0', PORT), H); srv.daemon_threads = True
threading.Thread(target=srv.serve_forever, daemon=True).start()
print(f'Streaming {TOPIC} -> http://localhost:{PORT}/stream  (single frame: /snapshot)', flush=True)
try: rclpy.spin(node)                      # returns when ROS shuts down (Ctrl+C / SIGTERM)
except (KeyboardInterrupt, Exception): pass
srv.shutdown()                             # ...and the web server goes with it
