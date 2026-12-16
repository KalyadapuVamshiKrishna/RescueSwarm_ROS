"""The GCS web page: HTTP server (standard library only, no ROS).

The operator opens the page, loads the search area (KML), and watches both drones:
a map with their positions and tracks, what each is doing, the people found and served,
the live camera of each drone, and an event log. START, ABORT and RECALL are buttons.

The server only talks to a `provider` (gcs_node.GcsNode in flight, a fake in the tests):
    provider.state()            -> dict, what /state.json shows
    provider.set_area_kml(text) -> dict (raises ValueError with a sentence for the operator)
    provider.command(name)      -> dict ("start" | "abort" | "recall"; raises ValueError)
    provider.frame(drone)       -> (frame_number, jpeg bytes) or (0, None) before the first frame

Routes:  GET /  /state.json  /video/<drone>.jpg  /video/<drone>.mjpg
         POST /api/area (body = KML text)   POST /api/cmd (body = {"cmd": "start"})

Safety. This page can start, abort and recall aircraft, so a web page the operator happens
to have open in another tab must not be able to press its buttons, and the server must not
be reachable under another name than the one it was started for:
- it binds to 127.0.0.1 unless told otherwise (nothing on the lab network can reach it);
- every request must carry a Host header the server was started for (stops DNS rebinding);
- every POST must carry `X-Requested-With: gcs-web`, which another site cannot add to a
  cross-origin request without a pre-flight this server never approves, and an Origin
  header, if there is one, must be this server's own.
There is no login: anyone who can reach the port can fly the drones. Keep it on localhost
or behind the GCS laptop's own firewall.
"""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

PAGE = Path(__file__).with_name("static") / "gcs.html"
MAX_KML_BYTES = 1_000_000
CMD_HEADER = ("X-Requested-With", "gcs-web")
MJPEG_PERIOD_S = 0.05


def make_handler(provider, allowed_hosts, stopping):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def send(self, code, body, ctype, extra=()):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            for k, v in extra:
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def send_json(self, code, obj):
            self.send(code, json.dumps(obj).encode(), "application/json")

        def host_ok(self):
            if allowed_hosts is None:
                return True
            if self.headers.get("Host", "") not in allowed_hosts:
                self.send_json(403, {"error": "unknown Host header"})
                return False
            return True

        def do_GET(self):
            if not self.host_ok():
                return
            path = urlparse(self.path).path
            try:
                if path in ("/", "/index.html"):
                    self.send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
                elif path == "/state.json":
                    self.send_json(200, provider.state())
                elif path.startswith("/video/") and path.endswith(".jpg"):
                    n, jpg = provider.frame(path[len("/video/"):-4])
                    if jpg is None:
                        self.send(404, b"no frame yet", "text/plain")
                    else:
                        self.send(200, jpg, "image/jpeg")
                elif path.startswith("/video/") and path.endswith(".mjpg"):
                    self.stream(path[len("/video/"):-5])
                else:
                    self.send(404, b"not found", "text/plain")
            except (BrokenPipeError, ConnectionResetError):
                pass

        def stream(self, drone):
            """Motion JPEG: the browser shows it in a plain <img>."""
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last = 0
            while not stopping.is_set():
                n, jpg = provider.frame(drone)
                if jpg is not None and n != last:
                    last = n
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                    self.wfile.flush()
                time.sleep(MJPEG_PERIOD_S)
            self.close_connection = True

        def do_POST(self):
            if not self.host_ok():
                return
            if self.headers.get(CMD_HEADER[0]) != CMD_HEADER[1]:
                return self.send_json(403, {"error": f"missing {CMD_HEADER[0]} header"})
            origin = self.headers.get("Origin")
            if origin and urlparse(origin).netloc != self.headers.get("Host", ""):
                return self.send_json(403, {"error": "cross-origin request refused"})
            try:
                n = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                n = -1
            if n < 0 or n > MAX_KML_BYTES:
                return self.send_json(413, {"error": f"body too large (limit {MAX_KML_BYTES} bytes)"})
            body = self.rfile.read(n)
            path = urlparse(self.path).path
            try:
                if path == "/api/area":
                    self.send_json(200, provider.set_area_kml(body.decode("utf-8", errors="replace")))
                elif path == "/api/cmd":
                    cmd = json.loads(body or b"{}").get("cmd")
                    if cmd not in ("start", "abort", "recall"):
                        raise ValueError("cmd must be start, abort or recall")
                    self.send_json(200, provider.command(cmd))
                else:
                    self.send_json(404, {"error": "not found"})
            except (ValueError, json.JSONDecodeError) as e:
                self.send_json(400, {"error": str(e)})
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *a):          # keep the ROS log clean
            pass

    return Handler


class _Server(ThreadingHTTPServer):
    def handle_error(self, request, client_address):
        # A browser closing a video stream is normal, not an error worth a traceback.
        import sys
        if not isinstance(sys.exc_info()[1], (BrokenPipeError, ConnectionResetError)):
            super().handle_error(request, client_address)


class WebServer:
    def __init__(self, provider, host="127.0.0.1", port=8780, allow_any_host=False):
        self.stopping = threading.Event()
        self.httpd = _Server((host, port), None)
        self.port = self.httpd.server_address[1]
        names = {host, "127.0.0.1", "localhost"} if host in ("127.0.0.1", "localhost") else {host}
        allowed = None if allow_any_host else {f"{n}:{self.port}" for n in names}
        self.httpd.RequestHandlerClass = make_handler(provider, allowed, self.stopping)
        self.httpd.daemon_threads = True
        self.thread = threading.Thread(target=self.httpd.serve_forever, daemon=True)

    def start(self):
        self.thread.start()
        return self

    def stop(self):
        self.stopping.set()
        self.httpd.shutdown()
        self.httpd.server_close()
