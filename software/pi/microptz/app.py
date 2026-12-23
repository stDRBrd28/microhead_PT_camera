"""micro PTZ web app: live view (MJPEG or H.264/WebRTC), manual control, presets, patrol, privacy mode, tracking,
recording, notifications."""
from __future__ import annotations

import asyncio
import contextlib
import copy
import logging
import secrets
import time
from pathlib import Path
from typing import Literal

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, RedirectResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from . import __version__
from .link import DeviceError, Link, serial_opener
from .notify import DEFAULT_NOTIFY, Notifier, masked, merge, random_topic
from .recorder import AviReader, Recorder, Watcher
from .support import (DEFAULT_SETTINGS, JsonStore, Sessions, check_password, click_to_angles,
                      system_status, upright_jpeg, wrap_pan)
from .webrtc import SID_RE, WebRTC

log = logging.getLogger("microptz")
STATIC = Path(__file__).parent / "static"


class GotoReq(BaseModel):
    pan: float
    tilt: float
    speed: float | None = None


class CenterReq(BaseModel):
    x: float = Field(ge=0, le=1)          # image coordinates of the camera frame, 0..1 from the top-left
    y: float = Field(ge=0, le=1)


class PresetReq(BaseModel):
    name: str = Field(min_length=1, max_length=24)


class PatrolReq(BaseModel):
    enabled: bool
    names: list[str] | None = None
    dwell: float | None = Field(default=None, ge=2, le=600)


class PrivacyReq(BaseModel):
    enabled: bool


class CalReq(BaseModel):
    what: str                              # "pan0" | "tilt0"


class TrackReq(BaseModel):
    mode: str                              # off | motion | face | person | select
    box: list[float] | None = None         # select: [x0, y0, x1, y1] in the camera frame, 0..1


class LoginReq(BaseModel):
    password: str


class SettingsReq(BaseModel):
    speed: float | None = Field(default=None, ge=2, le=90)
    invert: bool | None = None
    cam_flip: bool | None = None
    patrol_dwell: float | None = Field(default=None, ge=2, le=600)
    track_speed: float | None = Field(default=None, ge=2, le=60)
    track_lost_wait: float | None = Field(default=None, ge=0, le=300)
    rec_enabled: bool | None = None
    rec_sensitivity: Literal["low", "mid", "high"] | None = None
    rec_person_check: bool | None = None
    rec_pre: float | None = Field(default=None, ge=0, le=10)
    rec_post: float | None = Field(default=None, ge=1, le=60)
    rec_fps: float | None = Field(default=None, ge=1, le=30)
    rec_max_gb: float | None = Field(default=None, ge=0.1, le=2000)
    rec_keep_days: float | None = Field(default=None, ge=0, le=3650)
    stream_kbps: Literal[800, 1500, 2500, 4000] | None = None


class ManualRecReq(BaseModel):
    enabled: bool


class EventPatch(BaseModel):
    keep: bool


class Controller:
    """Everything between the HTTP layer and the device. Angles in the API are in the *user* frame
    (mirrored when the camera hangs upside down); the device and the stored presets use the device frame."""

    def __init__(self, link: Link, data_dir: Path, cfg: dict):
        self.link = link
        self.cfg = cfg
        self.settings = JsonStore(data_dir / "settings.json", DEFAULT_SETTINGS)
        self.presets = JsonStore(data_dir / "presets.json", {})
        self.limits = {"pan": [-170.0, 170.0], "tilt": [-20.0, 75.0]}      # device frame
        self.privacy = False
        self._privacy_return: tuple[float, float] | None = None
        self.patrol_task: asyncio.Task | None = None
        self.patrol_names: list[str] = []
        self.tracker = None                    # set by create_app
        self.recorder = None
        self.notifier = None
        self.webrtc = None

    # ---------------------------------------------------------------- frames
    @property
    def sign(self) -> float:
        return -1.0 if self.settings.data["invert"] else 1.0

    def to_dev(self, pan, tilt):
        return pan * self.sign, tilt * self.sign

    def from_dev(self, pan, tilt):
        return pan * self.sign, tilt * self.sign

    def user_limits(self):
        """The tilt range is not symmetric: hanging upside down, -20..75 becomes -75..20."""
        if self.sign > 0:
            return self.limits
        return {k: [-hi, -lo] for k, (lo, hi) in self.limits.items()}

    @staticmethod
    def _clamp(pan, tilt, limits):
        (p0, p1), (t0, t1) = limits["pan"], limits["tilt"]
        return min(p1, max(p0, pan)), min(t1, max(t0, tilt))

    def clamp_user(self, pan, tilt):
        return self._clamp(pan, tilt, self.user_limits())

    async def dev(self, fn, *args):
        try:
            return await asyncio.to_thread(fn, *args)
        except DeviceError as e:
            raise HTTPException(409, f"device: {e}")

    async def refresh_limits(self):
        try:
            vals = [await asyncio.to_thread(self.link.cfg_get, k) for k in ("pmin", "pmax", "tmin", "tmax")]
            self.limits.update({"pan": vals[0:2], "tilt": vals[2:4]})     # in place: the tracker holds it
        except DeviceError:
            pass

    # ---------------------------------------------------------------- motion
    def _check_movable(self):
        if self.privacy:
            raise HTTPException(409, "privacy mode is on")

    def stop_tracking(self):
        if self.tracker and self.tracker.active:
            self.tracker.set_mode("off")

    def set_tracking(self, mode, box=None):
        if mode != "off":
            self._check_movable()
        self.tracker.set_mode(mode, box)

    def home_pose_dev(self):
        p = self.presets.data.get("home")
        return (p["pan"], p["tilt"]) if p else None

    async def goto_user(self, pan, tilt, speed=None, manual=True):
        self._check_movable()
        if manual:
            await self.stop_patrol()
            self.stop_tracking()
        pan, tilt = self.clamp_user(pan, tilt)
        await self.dev(self.link.goto, *self.to_dev(pan, tilt), speed or self.settings.data["speed"])
        return {"pan": pan, "tilt": tilt}

    async def center(self, x, y):
        st = self.link.state
        c = self.cfg["camera"]
        pan, tilt = click_to_angles(x, y, st.pan, st.tilt, c["hfov"], c["vfov"])   # device frame
        pan = wrap_pan(pan, *self.limits["pan"])
        return await self.goto_user(*self.from_dev(pan, tilt))

    async def vel_user(self, pan_rate, tilt_rate):
        self._check_movable()
        await self.stop_patrol()
        self.stop_tracking()
        s = self.settings.data["speed"]
        pr = max(-s, min(s, pan_rate)) * self.sign
        tr = max(-s, min(s, tilt_rate)) * self.sign
        await self.dev(self.link.vel, pr, tr)

    async def stop(self):
        await self.stop_patrol()
        self.stop_tracking()
        await self.dev(self.link.stop)

    # ---------------------------------------------------------------- presets / patrol
    def preset_list(self):
        out = []
        for name, p in self.presets.data.items():
            pan, tilt = self.from_dev(p["pan"], p["tilt"])
            out.append({"name": name, "pan": round(pan, 2), "tilt": round(tilt, 2)})
        return out

    async def goto_preset(self, name, manual=True):
        p = self.presets.data.get(name)
        if p is None:
            raise HTTPException(404, "no such preset")
        return await self.goto_user(*self.from_dev(p["pan"], p["tilt"]), manual=manual)

    async def start_patrol(self, names, dwell):
        names = [n for n in (names or list(self.presets.data)) if n in self.presets.data]
        if len(names) < 2:
            raise HTTPException(400, "patrol needs at least 2 presets")
        self._check_movable()
        await self.stop_patrol()
        self.stop_tracking()
        if dwell:
            self.settings.data["patrol_dwell"] = dwell
            self.settings.save()
        self.patrol_names = names
        self.patrol_task = asyncio.create_task(self._patrol(names))

    async def stop_patrol(self):
        t, self.patrol_task = self.patrol_task, None
        if t and not t.done():
            t.cancel()
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await t

    async def _patrol(self, names):
        try:
            while True:
                for n in names:
                    await self.goto_preset(n, manual=False)
                    t0 = time.monotonic()
                    await asyncio.sleep(0.3)
                    while self.link.state.mode in ("move", "vel") and time.monotonic() - t0 < 30:
                        await asyncio.sleep(0.2)
                    await asyncio.sleep(self.settings.data["patrol_dwell"])
        except HTTPException as e:
            log.warning("patrol stopped: %s", e.detail)
        finally:
            if self.patrol_task is asyncio.current_task():
                self.patrol_task = None

    # ---------------------------------------------------------------- privacy
    async def set_privacy(self, on: bool):
        if on == self.privacy:
            return
        if on:
            await self.stop_patrol()
            self.stop_tracking()
            st = self.link.state
            self._privacy_return = (st.pan, st.tilt)
            pan_u, _ = self.from_dev(st.pan, st.tilt)
            await self.goto_user(pan_u, self.settings.data["privacy_tilt"])
            self.privacy = True                            # video is cut by the stream endpoints
            if self.webrtc:
                await self.webrtc.kick_all()                # ...and WebRTC viewers are disconnected
        else:
            self.privacy = False
            if self._privacy_return:
                back = self._clamp(*self._privacy_return, self.limits)   # a measured pose may read just outside
                await self.dev(self.link.goto, *back, self.settings.data["speed"])

    # ---------------------------------------------------------------- status
    def state_msg(self):
        st = self.link.state
        pan, tilt = self.from_dev(st.pan, st.tilt)
        tp, tt = self.from_dev(st.target_pan, st.target_tilt)
        return {"t": "state", "pan": round(pan, 2), "tilt": round(tilt, 2), "target_pan": round(tp, 2),
                "target_tilt": round(tt, 2), "mode": st.mode, "flags": st.flag_names,
                "connected": self.link.connected, "patrol": self.patrol_task is not None,
                "privacy": self.privacy,
                "track": self.tracker.status if self.tracker else {"mode": "off", "state": "unavailable"},
                "rec": self.recorder.status() if self.recorder else None,
                "notify": bool(self.notifier and self.notifier.enabled),
                "webrtc": self.webrtc.status() if self.webrtc else None}

    def event_json(self, ev):
        pan, tilt = self.from_dev(ev["pan"] or 0.0, ev["tilt"] or 0.0)
        end = ev["end"] or time.time()
        return {"id": ev["id"], "start": ev["start"], "duration": round(max(0.0, end - ev["start"]), 1),
                "kind": ev["kind"], "video": bool(ev["video"]), "size": ev["size"] or 0, "keep": bool(ev["keep"]),
                "open": bool(ev["open"]), "pan": round(pan, 1), "tilt": round(tilt, 1)}


def create_app(cfg: dict, link: Link, camera, data_dir: Path, sim: bool = False) -> FastAPI:
    ctl = Controller(link, data_dir, cfg)
    c = cfg["camera"]
    try:                                       # tracking needs OpenCV; everything else works without it
        from .tracker import MODES, Tracker
        ctl.tracker = Tracker(link, camera, c["hfov"], c["vfov"], ctl.settings.data, ctl.limits,
                              latency=0.0 if sim else c.get("latency", 0.12), model_dir=data_dir,
                              home_pose=ctl.home_pose_dev)
    except ImportError as e:
        log.warning("tracking disabled: %s (install OpenCV 4.x, see README)", e)
        MODES = ("off",)
    ctl.notifier = Notifier(JsonStore(data_dir / "notify.json", DEFAULT_NOTIFY, private=True),
                            prepare=lambda jpg: upright_jpeg(jpg, ctl.settings.data))
    watcher = Watcher(camera, link, ctl.settings.data, ctl.tracker)
    rec_dir = Path(cfg.get("recording", {}).get("dir") or data_dir / "rec")
    ctl.recorder = rec = Recorder(camera, link, ctl.settings.data, rec_dir, watcher, ctl.notifier,
                                  privacy=lambda: ctl.privacy)
    # H.264/WebRTC view: ffmpeg reads the same MJPEG (ustreamer; in the simulator, this app's own stream)
    src_key = secrets.token_urlsafe(18)
    if sim:
        source = f"http://127.0.0.1:{cfg['server']['port']}/internal/source?k={src_key}"
    else:
        source = c["stream_url"]
    wcfg = dict(cfg.get("webrtc") or {})
    if sim and not wcfg.get("bind"):
        wcfg["bind"] = "127.0.0.1"             # PC demo: keep the UDP port on this machine
    ctl.webrtc = wr = WebRTC(wcfg, source, data_dir, kbps=lambda: ctl.settings.data["stream_kbps"],
                             fps=getattr(camera, "fps", None) if sim else None)
    sessions = Sessions(data_dir)
    pw_hash = cfg["auth"].get("password_hash", "")
    clients: set[WebSocket] = set()

    async def broadcaster():
        n = 0
        limits_loaded = False
        while True:
            await asyncio.sleep(0.1)
            if not limits_loaded and link.connected and link.version:
                await ctl.refresh_limits()
                limits_loaded = True
            msg = ctl.state_msg()
            if n % 20 == 0:
                msg["sys"] = await asyncio.to_thread(system_status)
            n += 1
            for ws in list(clients):
                try:
                    await ws.send_json(msg)
                except Exception:
                    clients.discard(ws)

    @contextlib.asynccontextmanager
    async def lifespan(app):
        link.start()
        wr.start()
        task = asyncio.create_task(broadcaster())
        yield
        task.cancel()
        await ctl.stop_patrol()
        await asyncio.to_thread(wr.close)
        await wr.aclose()
        await asyncio.to_thread(rec.close)
        camera.close()
        link.close()

    app = FastAPI(title="micro PTZ", version=__version__, lifespan=lifespan, docs_url="/api/docs", redoc_url=None)
    app.state.ctl = ctl

    # ---------------------------------------------------------------- login
    def authed(cookies) -> bool:
        return not pw_hash or sessions.valid(cookies.get(Sessions.COOKIE))

    @app.middleware("http")
    async def auth_mw(request: Request, call_next):
        p = request.url.path
        if p == "/internal/source":                    # ffmpeg (WebRTC encoder) on this machine only
            host = request.client.host if request.client else ""
            if host in ("127.0.0.1", "::1") and secrets.compare_digest(request.query_params.get("k", ""), src_key):
                return await call_next(request)
            return Response(status_code=403)
        if not authed(request.cookies) and not (p in ("/login", "/static/login.html", "/static/style.css")):
            if p.startswith("/api") or p in ("/stream", "/snapshot"):
                return JSONResponse({"detail": "login required"}, status_code=401)
            return RedirectResponse("/login")
        return await call_next(request)

    @app.get("/login", include_in_schema=False)
    async def login_page():
        return FileResponse(STATIC / "login.html")

    @app.post("/login")
    async def login(req: LoginReq):
        if pw_hash and not await asyncio.to_thread(check_password, req.password, pw_hash):
            await asyncio.sleep(1.0)
            raise HTTPException(401, "wrong password")
        r = JSONResponse({"ok": True})
        r.set_cookie(Sessions.COOKIE, sessions.issue(), max_age=Sessions.TTL, httponly=True, samesite="strict")
        return r

    @app.post("/logout")
    async def logout():
        r = JSONResponse({"ok": True})
        r.delete_cookie(Sessions.COOKIE)
        return r

    # ---------------------------------------------------------------- pages and video
    @app.get("/", include_in_schema=False)
    async def index():
        return FileResponse(STATIC / "index.html", headers={"Cache-Control": "no-store"})

    app.mount("/static", StaticFiles(directory=STATIC), name="static")

    @app.get("/stream", include_in_schema=False)
    async def stream(request: Request):
        if ctl.privacy:
            return Response(status_code=503)
        return await camera.response(request, lambda: ctl.privacy)

    @app.get("/internal/source", include_in_schema=False)
    async def internal_source(request: Request):
        if ctl.privacy:
            return Response(status_code=503)
        return await camera.response(request, lambda: ctl.privacy)

    # ---------------------------------------------------------------- WebRTC signalling (WHEP relay)
    def webrtc_info():
        return {**wr.status(), "ice": [{"urls": u} for u in wr.cfg["stun"]]}

    @app.get("/api/webrtc")
    async def webrtc_status():
        return {**webrtc_info(), "log": list(wr.lines)[-20:]}

    @app.post("/api/webrtc/whep")
    async def whep_offer(request: Request):
        if ctl.privacy:
            raise HTTPException(409, "privacy mode is on")
        if not wr.available:
            raise HTTPException(503, f"WebRTC unavailable: {wr.error}")
        if "application/sdp" not in request.headers.get("content-type", ""):
            raise HTTPException(415, "send application/sdp")
        body = await request.body()
        if not body or len(body) > 64_000:
            raise HTTPException(400, "bad offer")
        try:
            status, answer, headers = await wr.offer(body)
        except Exception as e:
            raise HTTPException(503, f"WebRTC server not reachable: {e}")
        if status != 201:
            detail = answer.decode("utf-8", "replace")[:300] or f"status {status}"
            raise HTTPException(502 if status < 500 else 503, f"WebRTC server: {detail}")
        return Response(answer, status_code=201, headers=headers)

    @app.patch("/api/webrtc/whep/{sid}")
    async def whep_patch(sid: str, request: Request):
        if not SID_RE.match(sid):
            raise HTTPException(404, "no such session")
        body = await request.body()
        if len(body) > 64_000:
            raise HTTPException(400, "too large")
        try:
            status = await wr.patch(sid, body, request.headers.get("content-type", "application/trickle-ice-sdpfrag"),
                                    request.headers.get("if-match"))
        except Exception as e:
            raise HTTPException(503, f"WebRTC server not reachable: {e}")
        return Response(status_code=status)

    @app.delete("/api/webrtc/whep/{sid}")
    async def whep_delete(sid: str):
        if not SID_RE.match(sid):
            raise HTTPException(404, "no such session")
        try:
            status = await wr.delete(sid)
        except Exception:
            status = 200                                   # the server is gone, so is the session
        return Response(status_code=200 if status < 300 else status)

    @app.get("/api/snapshot")
    async def snapshot():
        if ctl.privacy:
            raise HTTPException(409, "privacy mode is on")
        try:
            jpg = await camera.snapshot()
        except Exception as e:
            raise HTTPException(502, f"camera: {e}")
        jpg = await asyncio.to_thread(upright_jpeg, jpg, ctl.settings.data)
        name = time.strftime("microptz_%Y%m%d_%H%M%S.jpg")
        return Response(jpg, media_type="image/jpeg", headers={"Content-Disposition": f'attachment; filename="{name}"'})

    # ---------------------------------------------------------------- API
    @app.get("/api/info")
    async def info():
        c = cfg["camera"]
        return {"version": __version__, "firmware": link.version, "sim": sim, "auth": bool(pw_hash),
                "hfov": c["hfov"], "vfov": c["vfov"], "limits": ctl.user_limits(), "settings": ctl.settings.data,
                "webrtc": webrtc_info()}

    @app.get("/api/state")
    async def state():
        return ctl.state_msg()

    @app.post("/api/goto")
    async def goto(req: GotoReq):
        return await ctl.goto_user(req.pan, req.tilt, req.speed)

    @app.post("/api/center")
    async def center(req: CenterReq):
        return await ctl.center(req.x, req.y)

    @app.post("/api/stop")
    async def stop():
        await ctl.stop()
        return {"ok": True}

    @app.post("/api/home")
    async def home():
        if "home" in ctl.presets.data:
            return await ctl.goto_preset("home")
        return await ctl.goto_user(0.0, 0.0)

    @app.get("/api/settings")
    async def get_settings():
        return ctl.settings.data

    @app.put("/api/settings")
    async def put_settings(req: SettingsReq):
        new = req.model_dump(exclude_none=True)
        restart = "stream_kbps" in new and new["stream_kbps"] != ctl.settings.data.get("stream_kbps")
        if any(k in new and new[k] != ctl.settings.data.get(k) for k in ("invert", "cam_flip")):
            ctl.stop_tracking()                            # it holds a template of the old orientation
        for k, v in new.items():
            ctl.settings.data[k] = v
        ctl.settings.save()
        if restart:
            await asyncio.to_thread(wr.restart)
        return ctl.settings.data

    @app.get("/api/presets")
    async def presets():
        return ctl.preset_list()

    @app.post("/api/presets")
    async def save_preset(req: PresetReq):
        st = link.state
        ctl.presets.data[req.name.strip()] = {"pan": round(st.pan, 2), "tilt": round(st.tilt, 2)}
        ctl.presets.save()
        return ctl.preset_list()

    @app.delete("/api/presets/{name}")
    async def delete_preset(name: str):
        if ctl.presets.data.pop(name, None) is None:
            raise HTTPException(404, "no such preset")
        ctl.presets.save()
        return ctl.preset_list()

    @app.post("/api/presets/{name}/go")
    async def go_preset(name: str):
        return await ctl.goto_preset(name)

    @app.post("/api/patrol")
    async def patrol(req: PatrolReq):
        if req.enabled:
            await ctl.start_patrol(req.names, req.dwell)
        else:
            await ctl.stop_patrol()
        return {"patrol": ctl.patrol_task is not None, "names": ctl.patrol_names}

    @app.post("/api/privacy")
    async def privacy(req: PrivacyReq):
        await ctl.set_privacy(req.enabled)
        return {"privacy": ctl.privacy}

    @app.post("/api/track")
    async def track(req: TrackReq):
        if ctl.tracker is None:
            raise HTTPException(503, "tracking needs OpenCV 4.x on the Pi (see README)")
        if req.mode not in MODES:
            raise HTTPException(400, "unknown mode")
        box = None
        if req.mode == "select":
            if not req.box or len(req.box) != 4:
                raise HTTPException(400, "select needs a box")
            x0, y0, x1, y1 = [min(1.0, max(0.0, v)) for v in req.box]
            x0, x1 = sorted((x0, x1))
            y0, y1 = sorted((y0, y1))
            if x1 - x0 < 0.03 or y1 - y0 < 0.03:
                raise HTTPException(400, "box too small")
            box = [x0, y0, x1, y1]
        if req.mode != "off":
            await ctl.stop_patrol()
        ctl.set_tracking(req.mode, box)
        return {"mode": req.mode}

    # ---------------------------------------------------------------- recordings
    def _event(eid: int):
        ev = rec.store.get(eid)
        if ev is None:
            raise HTTPException(404, "no such event")
        return ev

    def _reader(ev):
        if not ev["video"]:
            raise HTTPException(404, "no video for this event")
        if ev["open"]:
            raise HTTPException(409, "still recording")
        try:
            return AviReader(rec.dir / ev["video"])
        except (OSError, ValueError) as e:
            raise HTTPException(500, f"cannot read the clip: {e}")

    @app.get("/api/rec")
    async def rec_list(day: str | None = None):
        days = rec.store.days()
        if day is None:
            day = next(iter(days), time.strftime("%Y-%m-%d"))
        try:
            t0 = time.mktime(time.strptime(day, "%Y-%m-%d"))
        except ValueError:
            raise HTTPException(400, "day must be YYYY-MM-DD")
        t1 = time.mktime(time.strptime(time.strftime("%Y-%m-%d", time.localtime(t0 + 26 * 3600)), "%Y-%m-%d"))
        events = [ctl.event_json(e) for e in rec.store.query(t0, t1)]
        return {"day": day, "days": days, "events": events, "usage": rec.usage()}

    @app.get("/api/rec/{eid}")
    async def rec_one(eid: int):
        ev = _event(eid)
        return {**ctl.event_json(ev), "day": time.strftime("%Y-%m-%d", time.localtime(ev["start"]))}

    @app.get("/api/rec/{eid}/thumb")
    async def rec_thumb(eid: int):
        ev = _event(eid)
        p = rec.dir / (ev["thumb"] or "")
        if not ev["thumb"] or not p.exists():
            raise HTTPException(404, "no thumbnail")
        return FileResponse(p, media_type="image/jpeg", headers={"Cache-Control": "private, max-age=86400"})

    @app.get("/api/rec/{eid}/frame")
    async def rec_frame(eid: int, t: float = 0.0):
        r = _reader(_event(eid))
        try:
            jpg = r.frame(int(t * r.fps))
        finally:
            r.close()
        return Response(jpg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

    @app.get("/api/rec/{eid}/play")
    async def rec_play(request: Request, eid: int, t: float = 0.0, speed: float = 1.0):
        r = _reader(_event(eid))
        speed = min(8.0, max(0.25, speed))

        async def gen():
            try:
                i = int(t * r.fps)
                t_start, i0 = time.monotonic(), i
                while i < r.frames and not await request.is_disconnected():
                    jpg = r.frame(i)
                    yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() +
                           b"\r\n\r\n" + jpg + b"\r\n")
                    i += 1
                    due = t_start + (i - i0) / (r.fps * speed)
                    await asyncio.sleep(max(0.0, due - time.monotonic()))
            finally:
                r.close()

        return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame",
                                 headers={"Cache-Control": "no-store"})

    @app.get("/api/rec/{eid}/download")
    async def rec_download(eid: int):
        ev = _event(eid)
        if not ev["video"] or ev["open"]:
            raise HTTPException(409 if ev["open"] else 404, "still recording" if ev["open"] else "no video")
        name = time.strftime("microptz_%Y%m%d_%H%M%S", time.localtime(ev["start"])) + f"_{ev['kind']}.avi"
        return FileResponse(rec.dir / ev["video"], media_type="video/x-msvideo", filename=name)

    @app.put("/api/rec/{eid}")
    async def rec_patch(eid: int, req: EventPatch):
        _event(eid)
        rec.store.update(eid, keep=int(req.keep))
        return ctl.event_json(rec.store.get(eid))

    @app.delete("/api/rec/{eid}")
    async def rec_delete(eid: int):
        ev = _event(eid)
        if ev["open"]:
            raise HTTPException(409, "still recording")
        rec.store.delete(ev)
        return {"ok": True}

    @app.post("/api/rec/manual")
    async def rec_manual(req: ManualRecReq):
        if req.enabled and ctl.privacy:
            raise HTTPException(409, "privacy mode is on")
        rec.set_manual(req.enabled)
        return rec.status()

    # ---------------------------------------------------------------- notifications
    def notify_json():
        n = ctl.notifier
        return {"config": masked(n.cfg), "enabled": n.enabled, "results": n.results}

    @app.get("/api/notify")
    async def notify_get():
        return notify_json()

    @app.put("/api/notify")
    async def notify_put(body: dict):
        try:
            new = merge(copy.deepcopy(ctl.notifier.cfg), body)
        except (ValueError, TypeError) as e:
            raise HTTPException(400, str(e))
        ctl.notifier.cfg.clear()
        ctl.notifier.cfg.update(new)
        ctl.notifier.store.save()
        return notify_json()

    @app.post("/api/notify/topic")
    async def notify_new_topic():
        ctl.notifier.cfg["ntfy"]["topic"] = random_topic()
        ctl.notifier.store.save()
        return {"topic": ctl.notifier.cfg["ntfy"]["topic"], **notify_json()}

    @app.get("/api/notify/topic")
    async def notify_topic():
        """The full ntfy topic (to subscribe on the phone). Only for a logged-in user."""
        return {"topic": ctl.notifier.cfg["ntfy"]["topic"], "server": ctl.notifier.cfg["ntfy"]["server"]}

    @app.post("/api/notify/test")
    async def notify_test():
        if not ctl.notifier.channels:
            raise HTTPException(400, "no channel is enabled")
        jpg = None
        if not ctl.privacy:
            with contextlib.suppress(Exception):
                jpg = await camera.snapshot()
        res = await asyncio.to_thread(ctl.notifier.test, jpg)
        return {"results": res}

    @app.post("/api/calibrate")
    async def calibrate(req: CalReq):
        if req.what not in ("pan0", "tilt0"):
            raise HTTPException(400, "what must be pan0 or tilt0")
        await ctl.dev(link.cal, req.what.upper())
        await ctl.dev(link.save)
        return {"ok": True}

    @app.post("/api/clear")
    async def clear():
        await ctl.dev(link.clear)
        return {"ok": True}

    # ---------------------------------------------------------------- websocket: state push + joystick
    @app.websocket("/ws")
    async def ws(websocket: WebSocket):
        if not authed(websocket.cookies):
            await websocket.close(code=4401)
            return
        await websocket.accept()
        clients.add(websocket)
        moving = False
        try:
            await websocket.send_json(ctl.state_msg())
            while True:
                msg = await websocket.receive_json()
                op = msg.get("op")
                try:
                    if op == "vel":
                        await ctl.vel_user(float(msg.get("pan", 0)), float(msg.get("tilt", 0)))
                        moving = True
                    elif op == "stop":
                        await ctl.dev(link.stop)
                        moving = False
                except HTTPException as e:
                    await websocket.send_json({"t": "error", "detail": e.detail})
        except (WebSocketDisconnect, RuntimeError, ValueError):
            pass
        finally:
            clients.discard(websocket)
            if moving:                                     # the joystick vanished mid-move
                with contextlib.suppress(Exception):
                    await ctl.dev(link.stop)

    return app


def build(cfg: dict, sim: bool, data_dir: Path) -> FastAPI:
    c = cfg["camera"]
    if sim:
        from .camera import SimCamera
        from .simdev import SimDevice
        dev = SimDevice()
        link = Link(open_port=lambda: dev)
        camera = SimCamera(dev, c["hfov"], c["vfov"])
    else:
        from .camera import ProxyCamera
        link = Link(open_port=serial_opener(cfg["device"]["serial"], cfg["device"]["baud"]))
        camera = ProxyCamera(c["stream_url"], c["snapshot_url"])
    return create_app(cfg, link, camera, data_dir, sim)
