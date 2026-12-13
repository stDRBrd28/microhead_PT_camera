"""Recording and notification test against the simulator (about 1-2 minutes).
The camera looks at pan -60, where the simulated person walks into the picture for ~8 s every 40 s.
Notifications go to a fake server on 127.0.0.1 that records what the four channels would have received.
Run from software/pi:  python tests/test_recording.py"""
import json
import struct
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2                                                    # noqa: E402
from fastapi.testclient import TestClient                     # noqa: E402

from microptz.app import build                                # noqa: E402
from microptz.notify import Notifier, _in_window              # noqa: E402
from microptz.recorder import AviWriter, EventStore           # noqa: E402
from microptz.support import JsonStore, load_config           # noqa: E402

fails = 0


def check(cond, what):
    global fails
    print(("  ok    " if cond else "  FAIL  ") + what)
    if not cond:
        fails += 1


# ---------------------------------------------------------------------------------------------- fake services
received = []


class Fake(BaseHTTPRequestHandler):
    def _any(self):
        n = int(self.headers.get("Content-Length", 0))
        received.append({"method": self.command, "path": self.path, "headers": dict(self.headers),
                         "body": self.rfile.read(n)})
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(b'{"ok":true}')

    do_POST = do_PUT = _any

    def log_message(self, *a):
        pass


srv = ThreadingHTTPServer(("127.0.0.1", 0), Fake)
threading.Thread(target=srv.serve_forever, daemon=True).start()
FAKE = f"http://127.0.0.1:{srv.server_address[1]}"

# ---------------------------------------------------------------------------------------------- app
data = Path(tempfile.mkdtemp())
app = build(load_config(None), True, data)
ctl = app.state.ctl
ctl.notifier.telegram_api = FAKE

with TestClient(app) as c:
    time.sleep(1.0)
    print("settings and notification config")
    check(c.put("/api/settings", json={"rec_sensitivity": "bogus"}).status_code == 422, "bad sensitivity refused")
    r = c.put("/api/notify", json={"schedule": {"from": "25:00"}})
    check(r.status_code == 400, "bad time refused")
    r = c.put("/api/notify", json={"enabled": True, "cooldown": 0,
                                   "ntfy": {"enabled": True, "server": FAKE},
                                   "discord": {"enabled": True, "url": FAKE + "/discord/hook-secret-123"},
                                   "telegram": {"enabled": True, "token": "123:SECRETTOKEN", "chat_id": "42"},
                                   "webhook": {"enabled": True, "url": FAKE + "/hook"}})
    cfg = r.json()["config"]
    check(r.status_code == 200 and cfg["telegram"]["token"].startswith("••••") and "SECRET" not in json.dumps(cfg),
          "secrets are masked in the reply")
    topic = c.get("/api/notify/topic").json()["topic"]
    check(topic.startswith("microptz-") and len(topic) > 20, f"random ntfy topic ({len(topic)} chars)")
    r = c.put("/api/notify", json={"telegram": {"token": cfg["telegram"]["token"]}})       # masked -> kept
    check(ctl.notifier.cfg["telegram"]["token"] == "123:SECRETTOKEN", "masked value keeps the stored secret")
    check((data / "notify.json").exists(), "notify.json saved")

    print("test notification")
    r = c.post("/api/notify/test")
    res = r.json()["results"]
    check(r.status_code == 200 and all(v["ok"] for v in res.values()) and len(res) == 4, f"all 4 channels: {res}")
    received.clear()

    print("event recording (waiting for the person to walk into the picture, up to 60 s)")
    c.put("/api/settings", json={"rec_enabled": True, "rec_pre": 2, "rec_post": 3, "rec_fps": 10})
    c.post("/api/goto", json={"pan": -60, "tilt": 0, "speed": 60})
    ev = None
    t0 = time.monotonic()
    saw_recording = False
    while time.monotonic() - t0 < 75:
        time.sleep(0.5)
        st = c.get("/api/state").json()
        saw_recording |= bool(st["rec"]["recording"])
        evs = [e for e in c.get("/api/rec").json()["events"] if e["kind"] != "manual" and not e["open"]]
        if evs:
            ev = evs[0]
            break
    check(saw_recording, "state showed recording while the person was in view")
    check(ev is not None, f"event recorded after {time.monotonic() - t0:.0f} s: {ev}")
    if ev:
        check(ev["video"] and ev["duration"] > 4, f"clip has video, {ev['duration']} s (pre 2 + activity + post 3)")
        r = c.get(f"/api/rec/{ev['id']}/download")
        p = data / "dl.avi"
        p.write_bytes(r.content)
        cap = cv2.VideoCapture(str(p))
        n = 0
        while cap.read()[0]:
            n += 1
        check(r.status_code == 200 and n >= 40, f"downloaded AVI opens in OpenCV ({n} frames, "
                                                f"{cap.get(cv2.CAP_PROP_FPS)} fps)")
        cap.release()
        r = c.get(f"/api/rec/{ev['id']}/thumb")
        check(r.status_code == 200 and r.content[:2] == b"\xff\xd8", f"thumbnail ({len(r.content)} bytes)")
        r = c.get(f"/api/rec/{ev['id']}/frame", params={"t": 1.0})
        check(r.status_code == 200 and r.content[:2] == b"\xff\xd8", "single frame at 1 s")
        with c.stream("GET", f"/api/rec/{ev['id']}/play", params={"t": 0, "speed": 4}) as r:
            got = b""
            for chunk in r.iter_bytes():
                got += chunk
                if got.count(b"--frame") >= 5:
                    break
        check(got.count(b"\xff\xd8") >= 4, "playback stream delivers frames")

        names = {"ntfy": None, "discord": None, "telegram": None, "webhook": None}
        for q in received:
            if q["method"] == "PUT":
                names["ntfy"] = q
            elif q["path"].startswith("/discord"):
                names["discord"] = q
            elif "/sendPhoto" in q["path"]:
                names["telegram"] = q
            elif q["path"] == "/hook":
                names["webhook"] = q
        n = names["ntfy"]
        check(n is not None and n["body"][:2] == b"\xff\xd8" and n["path"] == "/" + topic and
              n["headers"].get("Message", "").startswith("=?UTF-8?B?"), "ntfy: picture to the topic, encoded text")
        check(names["discord"] is not None and b"image/jpeg" in names["discord"]["body"], "discord: picture attached")
        check(names["telegram"] is not None and names["telegram"]["path"] == "/bot123:SECRETTOKEN/sendPhoto",
              "telegram: sendPhoto")
        w = names["webhook"]
        check(w is not None and "動き" in json.loads(w["body"])["text"], "webhook: JSON with text")

    print("manual recording and privacy")
    c.put("/api/settings", json={"rec_enabled": False})
    c.put("/api/notify", json={"enabled": False})
    time.sleep(1.0)
    c.post("/api/rec/manual", json={"enabled": True})
    time.sleep(3.0)
    c.post("/api/rec/manual", json={"enabled": False})
    time.sleep(0.6)
    man = [e for e in c.get("/api/rec").json()["events"] if e["kind"] == "manual"]
    check(len(man) == 1 and not man[0]["open"] and man[0]["video"] and 3 <= man[0]["duration"] <= 7,
          f"manual clip: {man[0] if man else None}")
    c.post("/api/rec/manual", json={"enabled": True})
    time.sleep(1.0)
    c.post("/api/privacy", json={"enabled": True})
    time.sleep(0.8)
    st = c.get("/api/state").json()["rec"]
    check(not st["recording"] and not st["manual"], "privacy mode stops recording")
    check(c.post("/api/rec/manual", json={"enabled": True}).status_code == 409, "no manual recording in privacy")
    c.post("/api/privacy", json={"enabled": False})

    print("keep / delete")
    first = c.get("/api/rec").json()["events"][-1]
    check(c.put(f"/api/rec/{first['id']}", json={"keep": True}).json()["keep"], "mark as keep")
    victim = man[0]
    row = ctl.recorder.store.get(victim["id"])
    files = [data / "rec" / row["video"], data / "rec" / row["thumb"]]
    check(all(f.exists() for f in files), "clip and thumbnail exist before deleting")
    check(c.delete(f"/api/rec/{victim['id']}").status_code == 200, "delete")
    check(not any(f.exists() for f in files) and files, f"files removed ({len(files)})")
    check(c.get(f"/api/rec/{victim['id']}/thumb").status_code == 404, "deleted event is gone")

    print("automatic clean-up")
    rec = ctl.recorder
    old = time.time() - 20 * 86400
    for k in range(3):
        rel = f"old_{k}.jpg"
        (rec.dir / rel).write_bytes(b"x" * 1000)
        rec.store.add(start=old + k, end=old + k + 5, kind="motion", video=None, thumb=rel, size=1000, frames=0,
                      fps=10, pan=0, tilt=0, open=0, keep=1 if k == 2 else 0)
    rec.cleanup()
    left = [e for e in rec.store.query(old - 1, old + 10)]
    check(len(left) == 1 and left[0]["keep"] == 1, "events older than 14 days deleted, the kept one stays")

    usage = c.get("/api/rec").json()["usage"]
    check(usage["used"] > 0 and usage["limit"] == 4e9, f"usage {usage}")

# ---------------------------------------------------------------------------------------------- units
print("notification rules")
st = JsonStore(Path(tempfile.mkdtemp()) / "n.json", json.loads(json.dumps(
    {**__import__("microptz.notify", fromlist=["DEFAULT_NOTIFY"]).DEFAULT_NOTIFY})))
st.data.update({"enabled": True, "cooldown": 300})
st.data["webhook"].update({"enabled": True, "url": FAKE + "/hook"})
nt = Notifier(st)
received.clear()
check(nt.event(1, "motion", time.time(), b"\xff\xd8x"), "first event queued")
time.sleep(1.0)
n1 = len(received)
nt.event(2, "motion", time.time(), b"\xff\xd8x")
time.sleep(1.0)
check(n1 == 1 and len(received) == 1, f"cooldown: second event within 300 s not sent ({n1}, {len(received)})")
st.data["only_person"] = True
nt.last_sent = 0
check(nt.event(3, "motion", time.time(), b"") is False, "only_person: motion waits for a person")
check(nt.event(3, "person", time.time(), b"") is True, "only_person: person is sent")
lt = time.localtime()
hm = lambda m: "%02d:%02d" % divmod(m % 1440, 60)                     # noqa: E731
now_m = lt.tm_hour * 60 + lt.tm_min
check(_in_window({"enabled": True, "from": hm(now_m - 10), "to": hm(now_m + 10)}, time.time()), "inside window")
check(not _in_window({"enabled": True, "from": hm(now_m + 10), "to": hm(now_m + 20)}, time.time()), "outside window")
check(_in_window({"enabled": True, "from": hm(now_m - 10), "to": hm(now_m - 20)}, time.time()),
      "window across midnight")

print("crash recovery")
d = Path(tempfile.mkdtemp())
es = EventStore(d)
w = AviWriter(d / "x.avi", 10.0)
jpg = cv2.imencode(".jpg", cv2.UMat(120, 160, cv2.CV_8UC3).get() * 0)[1].tobytes()
for _ in range(30):
    w.write(jpg)
w.f.flush()
w.f.close()                                                    # "power cut": no index, header not finished
eid = es.add(start=time.time() - 3, end=None, kind="motion", video="x.avi", thumb=None, size=0, frames=0, fps=10.0,
             pan=0, tilt=0, open=1)
es.close()


class Dummy:
    def latest(self):
        return 0, b"", 0.0

    def acquire(self, u):
        pass

    def release(self, u):
        pass


class DummyWatch:
    fraction, enabled, last_activity, kind = 0.0, False, 0.0, "motion"

    def stop(self):
        pass


link = type("L", (), {"state": type("S", (), {"pan": 0.0, "tilt": 0.0})()})()
r2 = __import__("microptz.recorder", fromlist=["Recorder"]).Recorder(Dummy(), link, {}, d, DummyWatch())
ev = r2.store.get(eid)
cap = cv2.VideoCapture(str(d / "x.avi"))
n = 0
while cap.read()[0]:
    n += 1
check(ev["open"] == 0 and ev["frames"] == 30 and n == 30, f"unfinished clip repaired ({ev['frames']} frames, "
                                                          f"OpenCV reads {n})")
cap.release()
r2.close()
srv.shutdown()
print("recording tests:", "OK" if not fails else f"{fails} FAILED")
sys.exit(1 if fails else 0)
