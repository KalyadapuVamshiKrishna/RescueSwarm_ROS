"""The GCS web server: routes, input limits and the guards against other web pages."""
import http.client
import json

import pytest

from rs_gcs.web import WebServer

HDR = {"X-Requested-With": "gcs-web"}


class Fake:
    def __init__(self):
        self.cmds, self.kml = [], None
        self.n = 0

    def state(self):
        return {"phase": "idle", "drones": {}}

    def set_area_kml(self, text):
        if "bad" in text:
            raise ValueError("the polygon crosses itself")
        self.kml = text
        return {"ok": True, "area_ha": 10.0}

    def command(self, name):
        if name == "abort" and self.cmds and self.cmds[-1] == "recall":
            raise ValueError("already recalled")
        self.cmds.append(name)
        return {"ok": True}

    def frame(self, drone):
        if drone != "drone1":
            return 0, None
        self.n += 1
        return self.n, b"\xff\xd8fake-jpeg\xff\xd9"


@pytest.fixture
def srv():
    fake = Fake()
    s = WebServer(fake, port=0).start()
    yield s, fake
    s.stop()


def req(s, method, path, body=None, headers=None):
    c = http.client.HTTPConnection("127.0.0.1", s.port, timeout=5)
    c.request(method, path, body=body, headers=headers or {})
    r = c.getresponse()
    data = r.read()
    c.close()
    return r.status, data


def test_page_state_and_video_routes(srv):
    s, _ = srv
    assert req(s, "GET", "/")[0] == 200
    code, data = req(s, "GET", "/state.json")
    assert code == 200 and json.loads(data)["phase"] == "idle"
    code, data = req(s, "GET", "/video/drone1.jpg")
    assert code == 200 and data.startswith(b"\xff\xd8")
    assert req(s, "GET", "/video/drone2.jpg")[0] == 404           # no frame yet
    assert req(s, "GET", "/nothing")[0] == 404


def test_mjpeg_stream_sends_frames(srv):
    s, _ = srv
    c = http.client.HTTPConnection("127.0.0.1", s.port, timeout=5)
    c.request("GET", "/video/drone1.mjpg")
    r = c.getresponse()
    assert r.status == 200 and "multipart/x-mixed-replace" in r.getheader("Content-Type")
    chunk = r.read(200)
    assert b"--frame" in chunk and b"image/jpeg" in chunk
    c.close()


def test_area_upload_and_command(srv):
    s, fake = srv
    assert req(s, "POST", "/api/area", b"<kml/>", HDR)[0] == 200 and fake.kml == "<kml/>"
    code, data = req(s, "POST", "/api/area", b"bad", HDR)
    assert code == 400 and "crosses itself" in json.loads(data)["error"]
    assert req(s, "POST", "/api/cmd", json.dumps({"cmd": "start"}).encode(), HDR)[0] == 200
    assert fake.cmds == ["start"]


def test_unknown_command_and_bad_json_are_refused(srv):
    s, fake = srv
    assert req(s, "POST", "/api/cmd", json.dumps({"cmd": "selfdestruct"}).encode(), HDR)[0] == 400
    assert req(s, "POST", "/api/cmd", b"{not json", HDR)[0] == 400
    assert fake.cmds == []


def test_post_without_the_custom_header_is_refused(srv):
    s, fake = srv
    code, _ = req(s, "POST", "/api/cmd", json.dumps({"cmd": "abort"}).encode())
    assert code == 403 and fake.cmds == []                       # a plain cross-site form post


def test_post_from_another_origin_is_refused(srv):
    s, fake = srv
    code, _ = req(s, "POST", "/api/cmd", json.dumps({"cmd": "abort"}).encode(),
                  {**HDR, "Origin": "http://evil.example"})
    assert code == 403 and fake.cmds == []
    code, _ = req(s, "POST", "/api/cmd", json.dumps({"cmd": "abort"}).encode(),
                  {**HDR, "Origin": f"http://127.0.0.1:{s.port}"})
    assert code == 200 and fake.cmds == ["abort"]


def test_unknown_host_header_is_refused_for_every_route(srv):
    s, _ = srv
    for method, path in (("GET", "/state.json"), ("GET", "/"), ("POST", "/api/cmd")):
        code, _ = req(s, method, path, b"{}", {**HDR, "Host": "rebind.example"})
        assert code == 403


def test_oversized_upload_is_refused(srv):
    s, fake = srv
    code, _ = req(s, "POST", "/api/area", b"x" * 1_000_001, HDR)
    assert code == 413 and fake.kml is None
