"""H.264/WebRTC test (about 30-60 s).

A: the ffmpeg command and MediaMTX config this app generates.
B: supervision with a fake MediaMTX (unknown config keys are dropped and retried, restart on demand).
C: no MediaMTX installed: WebRTC reports itself unavailable, MJPEG keeps working.
D: with the real MediaMTX and ffmpeg (skipped if not found; set MICROPTZ_MEDIAMTX=path): the simulator runs on a
   real port behind a password, a WHEP offer goes through the relay, ffmpeg starts on demand and the H.264 that
   MediaMTX serves is checked with ffprobe; privacy mode cuts viewers off; a new bitrate restarts MediaMTX.
   (Video reaching a browser was checked by hand in the browser.)
Run from software/pi:  python tests/test_webrtc.py"""
import json
import os
import shlex
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import httpx                                                  # noqa: E402

from microptz.app import build                                # noqa: E402
from microptz.support import hash_password, load_config       # noqa: E402
from microptz.webrtc import WebRTC                            # noqa: E402

fails = 0


def check(cond, what):
    global fails
    print(("  ok    " if cond else "  FAIL  ") + what)
    if not cond:
        fails += 1


def wait_for(fn, timeout, step=0.2):
    t = time.monotonic() + timeout
    while time.monotonic() < t:
        if fn():
            return True
        time.sleep(step)
    return False


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


# ---------------------------------------------------------------------------------------------- A
print("A: generated ffmpeg command and MediaMTX config")
tmp = Path(tempfile.mkdtemp())
w = WebRTC({"encoder": "libx264", "fps": 15, "gop": 2.0}, "http://127.0.0.1:8080/stream?x=1&y=2", tmp,
           kbps=lambda: 1500)
w._ff, w.encoder = "/usr/bin/ffmpeg", "libx264"
cmd = w.ffmpeg_cmd()
check("-r" not in cmd, "no forced frame rate (it halved the frames browsers showed)")
check(cmd[cmd.index("-c:v") + 1] == "libx264" and "baseline" in cmd and cmd[cmd.index("-g") + 1] == "30",
      "libx264 baseline, key frame every 2 s at 15 fps")
check(cmd[cmd.index("-b:v") + 1] == "1500k", "bitrate from the setting")
check(cmd[-1] == "rtsp://127.0.0.1:8554/cam", "publishes to MediaMTX on localhost")
w.encoder = "h264_v4l2m2m"
check("h264_v4l2m2m" in w.ffmpeg_cmd() and "-preset" not in w.ffmpeg_cmd(), "Pi hardware encoder options")
w.cfg["encoder_args"] = "-c:v h264_v4l2m2m -b:v 3M"
check(w.ffmpeg_cmd()[w.ffmpeg_cmd().index("-an") + 1:][:4] == ["-c:v", "h264_v4l2m2m", "-b:v", "3M"],
      "encoder_args replaces the encoder options")
w.cfg["encoder_args"] = ""
conf = w.mediamtx_config()
check(conf["rtspAddress"] == "127.0.0.1:8554" and conf["webrtcAddress"] == "127.0.0.1:8889",
      "RTSP and WHEP listen on localhost only")
check(conf["webrtcLocalUDPAddress"] == ":8189" and conf["webrtcLocalTCPAddress"] == "", "ICE on UDP 8189, TCP off")
check(conf["hls"] is False and conf["rtmp"] is False and conf["srt"] is False and conf["moq"] is False,
      "unused servers off")
check(conf["authInternalUsers"][0]["ips"] == ["127.0.0.1", "::1"], "only this machine may read or publish")
check(shlex.split(conf["paths"]["cam"]["runOnDemand"]) == w.ffmpeg_cmd(), "runOnDemand quoting round-trips")
check(json.loads(json.dumps(conf)) == conf, "written as JSON (valid YAML)")
w2 = WebRTC({"bind": "127.0.0.1", "stun": ["stun:example.org:3478"], "tcp_port": 8190}, "x", tmp, kbps=lambda: 800)
w2._ff, w2.encoder = "ffmpeg", "libx264"
c2 = w2.mediamtx_config()
check(c2["webrtcLocalUDPAddress"] == "127.0.0.1:8189" and c2["webrtcIPsFromInterfaces"] is False
      and c2["webrtcAdditionalHosts"] == ["127.0.0.1"], "loopback bind offers only 127.0.0.1")
check(c2["webrtcICEServers2"] == [{"url": "stun:example.org:3478"}] and c2["webrtcLocalTCPAddress"] == "127.0.0.1:8190",
      "STUN server and ICE-TCP passed on")
w2._drop.add("moq")
check("moq" not in w2.mediamtx_config(), "dropped keys are left out")

# ---------------------------------------------------------------------------------------------- B
print("B: supervision with a fake MediaMTX")
fake_dir = Path(tempfile.mkdtemp())
fake_py = fake_dir / "fake_mtx.py"
fake_py.write_text('''import json, os, sys, threading, time
if sys.platform == "win32":          # started through a .cmd: leave when cmd.exe is terminated
    import ctypes
    k = ctypes.windll.kernel32
    h = k.OpenProcess(0x00100000, False, os.getppid())
    threading.Thread(target=lambda: (k.WaitForSingleObject(h, 0xFFFFFFFF), os._exit(0)), daemon=True).start()
conf = json.load(open(sys.argv[1]))
if "moq" in conf:
    print('ERR: json: unknown field "moq"', flush=True)
    sys.exit(1)
print("2026/01/01 00:00:00 INF MediaMTX fake", flush=True)
print("2026/01/01 00:00:00 INF [WebRTC] started with listeners on 127.0.0.1:1 (TCP/HTTP)", flush=True)
time.sleep(60)
''')
if sys.platform == "win32":
    fake = fake_dir / "mediamtx.cmd"
    py = getattr(sys, "_base_executable", sys.executable)    # not the venv launcher (it would outlive cmd.exe)
    fake.write_text(f'@"{py}" "{fake_py}" %*\n')
else:
    fake = fake_dir / "mediamtx"
    fake.write_text(f'#!/bin/sh\nexec "{sys.executable}" "{fake_py}" "$@"\n')
    fake.chmod(0o755)
ffmpeg = shutil.which("ffmpeg")
if not ffmpeg:
    print("  skip  (ffmpeg not found)")
else:
    w3 = WebRTC({"mediamtx": str(fake), "encoder": "libx264"}, "x", fake_dir, kbps=lambda: 1500)
    w3.start()
    check(wait_for(lambda: w3.running, 15), "started after dropping the unknown key")
    check(w3._drop == {"moq"} and w3.gen == 1, f"dropped {sorted(w3._drop)}, gen {w3.gen}")
    w3.restart()
    check(wait_for(lambda: w3.gen == 2 and w3.running, 15), "restart() brings up a new instance (gen 2)")
    w3.close()
    check(w3._proc.poll() is not None, "close() stops it")

# ---------------------------------------------------------------------------------------------- C
print("C: MediaMTX not installed")
cfg = load_config(None)
cfg["webrtc"] = {"mediamtx": str(tmp / "no-such-mediamtx"), "http_port": free_port()}
port = free_port()
cfg["server"]["port"] = port
from fastapi.testclient import TestClient                     # noqa: E402
with TestClient(build(cfg, True, Path(tempfile.mkdtemp()))) as c:
    wait_for(lambda: c.get("/api/webrtc").json()["error"], 10)
    st = c.get("/api/webrtc").json()
    check(not st["available"] and "not found" in st["error"], f"unavailable: {st['error']}")
    check(c.get("/api/info").json()["webrtc"]["available"] is False, "the page is told (it uses MJPEG)")
    r = c.post("/api/webrtc/whep", content=b"v=0", headers={"Content-Type": "application/sdp"})
    check(r.status_code == 503, f"offer refused with 503 ({r.status_code})")
    jpg = c.get("/api/snapshot")
    check(jpg.status_code == 200 and jpg.content[:2] == b"\xff\xd8", "snapshot (MJPEG side) still works")

# ---------------------------------------------------------------------------------------------- D
print("D: real MediaMTX + ffmpeg")
mtx = os.environ.get("MICROPTZ_MEDIAMTX") or shutil.which("mediamtx")
if not mtx or not ffmpeg:
    print("  skip  (set MICROPTZ_MEDIAMTX to the MediaMTX binary, and install ffmpeg)")
else:
    import uvicorn
    port, http_port, rtsp_port, udp_port = free_port(), free_port(), free_port(), free_port()
    cfg = load_config(None)
    cfg["server"]["port"] = port
    cfg["auth"]["password_hash"] = hash_password("test-pw")
    cfg["webrtc"] = {"mediamtx": mtx, "http_port": http_port, "rtsp_port": rtsp_port, "udp_port": udp_port,
                     "bind": "127.0.0.1"}
    app = build(cfg, True, Path(tempfile.mkdtemp()))
    ctl = app.state.ctl
    server = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port, log_level="warning"))
    th = threading.Thread(target=server.run, daemon=True)
    th.start()
    base = f"http://127.0.0.1:{port}"
    wait_for(lambda: server.started, 10)
    # a browser-like offer: receive one H.264 track
    fp = ":".join(["AB"] * 32)
    offer = ("v=0\r\no=- 1 2 IN IP4 127.0.0.1\r\ns=-\r\nt=0 0\r\na=group:BUNDLE 0\r\n"
             "m=video 9 UDP/TLS/RTP/SAVPF 102\r\nc=IN IP4 0.0.0.0\r\na=rtcp:9 IN IP4 0.0.0.0\r\n"
             "a=ice-ufrag:testufrag\r\na=ice-pwd:testpasswordtestpassword\r\na=ice-options:trickle\r\n"
             f"a=fingerprint:sha-256 {fp}\r\na=setup:actpass\r\na=mid:0\r\na=recvonly\r\na=rtcp-mux\r\n"
             "a=rtpmap:102 H264/90000\r\na=rtcp-fb:102 nack\r\na=rtcp-fb:102 nack pli\r\n"
             "a=fmtp:102 level-asymmetry-allowed=1;packetization-mode=1;profile-level-id=42e01f\r\n")
    sdp = {"Content-Type": "application/sdp"}
    with httpx.Client(base_url=base, timeout=30) as h:
        r = h.post("/api/webrtc/whep", content=offer, headers=sdp)
        check(r.status_code == 401, f"offer without login refused ({r.status_code})")
        r = h.get("/internal/source")
        check(r.status_code == 403, f"encoder source without its key refused ({r.status_code})")
        check(h.post("/login", json={"password": "test-pw"}).status_code == 200, "login")
        check(wait_for(lambda: h.get("/api/webrtc").json()["running"], 15), "MediaMTX running")
        t0 = time.monotonic()
        r = h.post("/api/webrtc/whep", content=offer, headers=sdp)
        loc = r.headers.get("location", "")
        check(r.status_code == 201 and loc.startswith("/api/webrtc/whep/") and r.text.startswith("v=0")
              and "H264" in r.text, f"answer through the relay in {time.monotonic() - t0:.1f} s ({r.status_code})")
        check(r.headers.get("content-type", "").startswith("application/sdp"), "answer is application/sdp")
        check(wait_for(lambda: h.get("/api/webrtc").json()["streaming"], 20), "ffmpeg started on demand")
        st = h.get("/api/webrtc").json()
        check(st["encoder"] == "libx264" and st["viewers"] >= 1 and not st["error"],
              f"status: encoder {st['encoder']}, viewers {st['viewers']}, error {st['error']!r}")
        ffprobe = shutil.which("ffprobe")
        if ffprobe:
            out = subprocess.run([ffprobe, "-v", "error", "-rtsp_transport", "tcp", "-select_streams", "v",
                                  "-show_entries", "stream=codec_name,profile,width,height", "-of", "json",
                                  f"rtsp://127.0.0.1:{rtsp_port}/cam"], capture_output=True, text=True, timeout=20)
            s = (json.loads(out.stdout or "{}").get("streams") or [{}])[0]
            check(s.get("codec_name") == "h264" and "Baseline" in (s.get("profile") or "") and s.get("width") == 960,
                  f"MediaMTX serves {s.get('codec_name')} {s.get('profile')} {s.get('width')}x{s.get('height')}")
        r = h.patch(loc, content="a=end-of-candidates\r\n", headers={"Content-Type": "application/trickle-ice-sdpfrag",
                                                                     "If-Match": "*"})
        check(r.status_code in (204, 200), f"trickle ICE PATCH relayed ({r.status_code})")
        check(h.patch("/api/webrtc/whep/..%2f..%2fx", content="").status_code == 404, "odd session ids refused")
        # privacy mode cuts viewers off and refuses new ones
        r2 = h.post("/api/webrtc/whep", content=offer, headers=sdp)
        n = len(ctl.webrtc.sessions)
        h.post("/api/privacy", json={"enabled": True})
        check(n >= 2 and not ctl.webrtc.sessions, f"privacy mode closed {n} sessions")
        check(h.post("/api/webrtc/whep", content=offer, headers=sdp).status_code == 409, "no new viewers in privacy mode")
        h.post("/api/privacy", json={"enabled": False})
        r = h.post("/api/webrtc/whep", content=offer, headers=sdp)
        check(r.status_code == 201, "viewers welcome again after privacy mode")
        check(h.delete(r.headers["location"]).status_code == 200, "DELETE ends the session")
        # new bitrate -> MediaMTX restarted with it
        gen = h.get("/api/webrtc").json()["gen"]
        check(h.put("/api/settings", json={"stream_kbps": 777}).status_code == 422, "odd bitrate refused")
        h.put("/api/settings", json={"stream_kbps": 2500})
        check(wait_for(lambda: (lambda s: s["gen"] > gen and s["running"])(h.get("/api/webrtc").json()), 20),
              "new bitrate restarts MediaMTX")
        conf = json.loads((ctl.webrtc.dir / "mediamtx.yml").read_text())
        check("-b:v 2500k" in conf["paths"]["cam"]["runOnDemand"], "...with 2500k in the ffmpeg command")
    proc = ctl.webrtc._proc
    server.should_exit = True
    th.join(timeout=15)
    check(proc.poll() is not None, "MediaMTX stops with the app")

print("webrtc tests:", "OK" if not fails else f"{fails} FAILED")
sys.exit(1 if fails else 0)
