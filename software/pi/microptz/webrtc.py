"""H.264 / WebRTC live view.

The camera's MJPEG (ustreamer) stays the source for tracking, recording and the MJPEG view. For the
WebRTC view, MediaMTX (a separate program) is started and supervised by this app. When the first viewer
arrives, MediaMTX starts ffmpeg, which reads the MJPEG, encodes H.264 (the Pi's hardware encoder) and
publishes it to MediaMTX over RTSP on localhost; after the last viewer leaves it is stopped again, so the
encoder only runs while someone watches.

Signalling (WHEP: the browser POSTs an SDP offer, gets an answer) goes through this app, so the login and
privacy mode apply. MediaMTX's HTTP and RTSP listen on 127.0.0.1 only. The video itself flows
MediaMTX -> browser over UDP (`udp_port`), encrypted with DTLS-SRTP."""
from __future__ import annotations

import collections
import json
import logging
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

log = logging.getLogger("microptz.webrtc")

DEFAULT_WEBRTC = {
    "enabled": True,
    "mediamtx": "mediamtx",       # path of the MediaMTX binary (or a name on PATH)
    "ffmpeg": "ffmpeg",
    "encoder": "auto",            # auto | h264_v4l2m2m (Pi hardware) | libx264 (software)
    "encoder_args": "",           # advanced: replaces the encoder options below
    "fps": 15,                    # match ustreamer --desired-fps
    "gop": 2.0,                   # s between key frames (a new viewer waits up to this long for a picture)
    "udp_port": 8189,             # the video goes to browsers from this UDP port (open it in a firewall)
    "tcp_port": 0,                # 0 = off. ICE over TCP, for networks that block UDP
    "bind": "",                   # address the UDP/TCP ports bind to ("" = all)
    "hosts": [],                  # extra addresses to offer the browser (a public IP or DNS name)
    "stun": [],                   # e.g. ["stun:stun.l.google.com:19302"]: only needed without a VPN
    "http_port": 8889,            # MediaMTX WHEP (127.0.0.1 only)
    "rtsp_port": 8554,            # ffmpeg -> MediaMTX (127.0.0.1 only)
}
KBPS_CHOICES = (800, 1500, 2500, 4000)
PATH = "cam"
SID_RE = re.compile(r"^[0-9A-Za-z-]{8,64}$")


def _which(name: str) -> str | None:
    if not name:
        return None
    p = Path(name)
    if p.is_absolute() or os.sep in name or "/" in name:
        return str(p) if p.exists() else None
    return shutil.which(name)


def _pdeathsig():                       # Linux: take the child down with us even if we are killed
    try:
        import ctypes
        ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, signal.SIGTERM)    # PR_SET_PDEATHSIG
    except Exception:
        pass


class WebRTC:
    def __init__(self, cfg: dict, source_url: str, data_dir: Path, kbps, fps: float | None = None):
        self.cfg = {**DEFAULT_WEBRTC, **(cfg or {})}
        self.source_url = source_url
        self.dir = Path(data_dir)
        self.kbps = kbps                                   # callable -> current bitrate setting
        self.fps = fps or float(self.cfg["fps"])
        self.encoder: str | None = None
        self.available = False
        self.running = False                               # MediaMTX is up
        self.gen = 0                                       # +1 each time MediaMTX (re)starts: viewers reconnect
        self.streaming = False                             # ffmpeg is publishing (someone is watching)
        self.viewers: set[str] = set()                     # MediaMTX WebRTC session ids (from its log)
        self.error = ""
        self.sessions: dict[str, float] = {}               # WHEP sessions created through us
        self.lines = collections.deque(maxlen=60)          # recent MediaMTX/ffmpeg output
        self._drop: set[str] = set()                       # config keys this MediaMTX version does not know
        self._proc: subprocess.Popen | None = None
        self._stop = threading.Event()
        self._restart = False
        self._thread: threading.Thread | None = None
        self._client = None

    # ---------------------------------------------------------------- lifecycle
    def start(self):
        if not self.cfg["enabled"]:
            self.error = "disabled in config"
            return
        self._thread = threading.Thread(target=self._run, name="webrtc", daemon=True)
        self._thread.start()

    def restart(self):
        """Apply a new bitrate: MediaMTX is restarted with a new config; viewers reconnect by themselves."""
        p = self._proc
        if p and p.poll() is None:
            self._restart = True
            self._terminate(p)

    def close(self):
        self._stop.set()
        p = self._proc
        if p and p.poll() is None:
            self._terminate(p)
        if self._thread:
            self._thread.join(timeout=6)

    @staticmethod
    def _terminate(p: subprocess.Popen):
        try:
            if sys.platform != "win32":
                p.send_signal(signal.SIGINT)               # lets MediaMTX stop ffmpeg cleanly
            else:
                p.terminate()
            p.wait(timeout=4)
        except subprocess.TimeoutExpired:
            p.kill()
        except OSError:
            pass

    def status(self) -> dict:
        return {"available": self.available, "running": self.running, "gen": self.gen, "streaming": self.streaming,
                "viewers": len(self.viewers), "encoder": self.encoder, "kbps": self.kbps(),
                "error": self.error}

    # ---------------------------------------------------------------- setup
    def _detect(self) -> bool:
        mtx, ff = _which(self.cfg["mediamtx"]), _which(self.cfg["ffmpeg"])
        if not mtx:
            self.error = f"MediaMTX not found ({self.cfg['mediamtx']})"
            return False
        if not ff:
            self.error = f"ffmpeg not found ({self.cfg['ffmpeg']})"
            return False
        self._mtx, self._ff = mtx, ff
        try:
            out = subprocess.run([ff, "-hide_banner", "-encoders"], capture_output=True, text=True,
                                 timeout=20).stdout
        except (OSError, subprocess.SubprocessError) as e:
            self.error = f"ffmpeg does not run: {e}"
            return False
        have = set(re.findall(r"^\s*V\S*\s+(\S+)", out, re.M))
        want = self.cfg["encoder"]
        if want == "auto":
            hw = sys.platform.startswith("linux") and Path("/dev/video11").exists()
            want = "h264_v4l2m2m" if hw and "h264_v4l2m2m" in have else "libx264"
        if want not in have:
            self.error = f"ffmpeg has no {want} encoder"
            return False
        self.encoder = want
        if want == "libx264" and sys.platform.startswith("linux"):
            log.warning("no hardware H.264 encoder found: using libx264 (heavy on a Pi Zero)")
        return True

    def ffmpeg_cmd(self) -> list[str]:
        k = int(self.kbps())
        g = max(1, round(self.fps * float(self.cfg["gop"])))
        if self.cfg["encoder_args"]:
            enc = shlex.split(self.cfg["encoder_args"])
        elif self.encoder == "h264_v4l2m2m":
            enc = ["-c:v", "h264_v4l2m2m", "-pix_fmt", "yuv420p", "-b:v", f"{k}k", "-g", str(g)]
        else:                                              # baseline: no B-frames (WebRTC cannot carry them)
            enc = ["-c:v", "libx264", "-preset", "ultrafast", "-tune", "zerolatency", "-profile:v", "baseline",
                   "-pix_fmt", "yuv420p", "-b:v", f"{k}k", "-maxrate", f"{k}k", "-bufsize", f"{k}k",
                   "-g", str(g)]
        return [self._ff, "-hide_banner", "-loglevel", "error", "-nostats",
                "-fflags", "nobuffer", "-flags", "low_delay", "-use_wallclock_as_timestamps", "1",
                # no -r: frames keep their arrival times. Forcing a constant rate made ffmpeg duplicate and drop
                # frames in pairs, and browsers then showed only about half of them.
                "-i", self.source_url, "-an", *enc,
                "-f", "rtsp", "-rtsp_transport", "tcp", "-pkt_size", "1200",
                f"rtsp://127.0.0.1:{int(self.cfg['rtsp_port'])}/{PATH}"]

    def mediamtx_config(self) -> dict:
        c = self.cfg
        bind = c["bind"] or ""
        conf = {
            "logLevel": "info", "logDestinations": ["stdout"],
            "api": False, "metrics": False, "pprof": False, "playback": False,
            "rtsp": True, "rtspTransports": ["tcp"], "rtspAddress": f"127.0.0.1:{int(c['rtsp_port'])}",
            "rtmp": False, "hls": False, "srt": False, "moq": False,
            "webrtc": True, "webrtcAddress": f"127.0.0.1:{int(c['http_port'])}",
            "webrtcLocalUDPAddress": f"{bind}:{int(c['udp_port'])}" if c["udp_port"] else "",
            "webrtcLocalTCPAddress": f"{bind}:{int(c['tcp_port'])}" if c["tcp_port"] else "",
            "webrtcAdditionalHosts": list(c["hosts"]),
            "webrtcICEServers2": [{"url": u} for u in c["stun"]],
            "authMethod": "internal",
            "authInternalUsers": [{"user": "any", "pass": "", "ips": ["127.0.0.1", "::1"],
                                   "permissions": [{"action": "publish"}, {"action": "read"}]}],
            "paths": {PATH: {"runOnDemand": " ".join(shlex.quote(a) for a in self.ffmpeg_cmd()),
                             "runOnDemandRestart": True, "runOnDemandStartTimeout": "15s",
                             "runOnDemandCloseAfter": "15s"}},
        }
        if bind in ("127.0.0.1", "::1"):                  # PC test: offer only the loopback address
            conf["webrtcIPsFromInterfaces"] = False
            conf["webrtcAdditionalHosts"] = [bind] + conf["webrtcAdditionalHosts"]
        for k in self._drop:
            conf.pop(k, None)
        return conf

    # ---------------------------------------------------------------- supervisor
    def _run(self):
        if not self._detect():
            log.warning("WebRTC view unavailable: %s", self.error)
            return
        self.available = True
        conf_path = self.dir / "mediamtx.yml"
        backoff = 1.0
        while not self._stop.is_set():
            self.dir.mkdir(parents=True, exist_ok=True)
            conf_path.write_text(json.dumps(self.mediamtx_config(), indent=1), encoding="utf-8")   # JSON is YAML
            kw = {}
            if sys.platform.startswith("linux"):
                kw["preexec_fn"] = _pdeathsig
            elif sys.platform == "win32":
                kw["creationflags"] = subprocess.CREATE_NO_WINDOW
            t0 = time.monotonic()
            try:
                self._proc = subprocess.Popen([self._mtx, str(conf_path)], stdout=subprocess.PIPE,
                                              stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                              text=True, encoding="utf-8", errors="replace", **kw)
            except OSError as e:
                self.error, self.available = f"cannot start MediaMTX: {e}", False
                log.error(self.error)
                return
            self._unknown = None
            reader = threading.Thread(target=self._read, args=(self._proc,), name="webrtc-log", daemon=True)
            reader.start()
            self._proc.wait()                              # not EOF: a stray child may keep the pipe open
            reader.join(timeout=2)
            unknown = self._unknown
            self.running = self.streaming = False
            self.viewers.clear()
            self.sessions.clear()
            if self._stop.is_set():
                break
            if self._restart:
                self._restart = False
                continue
            if unknown and unknown not in self._drop and len(self._drop) < 8:
                log.warning("MediaMTX does not know %r (older version?): retrying without it", unknown)
                self._drop.add(unknown)
                continue
            if not self.error:
                self.error = f"MediaMTX exited ({self._proc.returncode})"
            log.warning("%s; restarting in %.0f s", self.error, backoff)
            if self._stop.wait(backoff):
                break
            backoff = 1.0 if time.monotonic() - t0 > 60 else min(30.0, backoff * 2)

    def _read(self, proc: subprocess.Popen):
        for line in proc.stdout:
            line = line.rstrip()
            if not line or proc is not self._proc:
                continue
            self.lines.append(line)
            m = re.search(r'unknown field "(\w+)"', line)
            if m:
                self._unknown = m.group(1)
            self._on_line(line)

    def _on_line(self, line: str):
        if " ERR " in line or line.startswith("ERR"):
            self.error = line.split("ERR", 1)[1].strip()[:300]
            log.warning("mediamtx: %s", line)
        elif re.search(r"\[WebRTC\] started|listener opened on|started with listeners", line) and "WebRTC" in line:
            self.running, self.error = True, ""
            self.gen += 1
            log.info("mediamtx: %s", line)
        elif f"[path {PATH}] stream is available" in line or "is publishing to path" in line:
            self.streaming, self.error = True, ""
        elif f"[path {PATH}] runOnDemand command stopped" in line or f"[path {PATH}] runOnDemand command exited" in line:
            self.streaming = False
            if "exited" in line and "without errors" not in line:
                self.error = line.split("]", 2)[-1].strip()[:300]
                log.warning("mediamtx: %s", line)
        elif "[WebRTC] [session" in line:
            m = re.search(r"\[WebRTC\] \[session (\w+)\] (created|closed)", line)
            if m:
                (self.viewers.add if m.group(2) == "created" else self.viewers.discard)(m.group(1))
        elif not re.match(r"^\d{4}/\d\d/\d\d \d\d:\d\d:\d\d (INF|WAR|DEB) ", line):
            self.error = line[:300]                        # ffmpeg's own error output
            log.warning("ffmpeg: %s", line)

    # ---------------------------------------------------------------- WHEP relay
    def _http(self):
        import httpx
        if self._client is None:
            self._client = httpx.AsyncClient(base_url=f"http://127.0.0.1:{int(self.cfg['http_port'])}",
                                             timeout=httpx.Timeout(5.0, read=25.0))
        return self._client

    async def offer(self, sdp: bytes) -> tuple[int, bytes, dict]:
        """POST the browser's offer to MediaMTX. Returns (status, body, headers for the browser)."""
        r = await self._http().post(f"/{PATH}/whep", content=sdp, headers={"Content-Type": "application/sdp"})
        headers = {}
        if r.status_code == 201:
            sid = r.headers.get("location", "").rstrip("/").rsplit("/", 1)[-1]
            if not SID_RE.match(sid):
                return 502, b"bad answer from MediaMTX", {}
            self.sessions[sid] = time.time()
            while len(self.sessions) > 64:                 # forget the oldest (closed long ago)
                self.sessions.pop(next(iter(self.sessions)))
            headers["Location"] = f"/api/webrtc/whep/{sid}"
            if r.headers.get("etag"):
                headers["ETag"] = r.headers["etag"]
            headers["Content-Type"] = "application/sdp"
        return r.status_code, r.content, headers

    async def patch(self, sid: str, body: bytes, content_type: str, if_match: str | None) -> int:
        h = {"Content-Type": content_type}
        if if_match:
            h["If-Match"] = if_match
        r = await self._http().patch(f"/{PATH}/whep/{sid}", content=body, headers=h)
        return r.status_code

    async def delete(self, sid: str) -> int:
        self.sessions.pop(sid, None)
        r = await self._http().delete(f"/{PATH}/whep/{sid}")
        return r.status_code

    async def kick_all(self):
        """Privacy mode: end every viewer's session now."""
        for sid in list(self.sessions):
            try:
                await self.delete(sid)
            except Exception:
                pass

    async def aclose(self):
        if self._client is not None:
            await self._client.aclose()
            self._client = None
