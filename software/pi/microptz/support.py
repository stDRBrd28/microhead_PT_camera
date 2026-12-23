"""Small helpers: config, JSON stores, login, view geometry, system status."""
from __future__ import annotations

import base64
import hashlib
import hmac
import json
import math
import os
import secrets
import sys
import time
import tomllib
from pathlib import Path

DEFAULT_CONFIG = {
    "device": {"serial": "/dev/serial0", "baud": 115200},
    "camera": {"stream_url": "http://127.0.0.1:8080/stream", "snapshot_url": "http://127.0.0.1:8080/snapshot",
               "hfov": 66.0, "vfov": 40.2, "latency": 0.12},
    "server": {"host": "0.0.0.0", "port": 80, "data_dir": "/var/lib/microptz"},
    "auth": {"password_hash": ""},
    "recording": {"dir": ""},         # empty = <data_dir>/rec
    "webrtc": {},                     # see webrtc.DEFAULT_WEBRTC
}

DEFAULT_SETTINGS = {
    "speed": 30.0,            # deg/s for joystick and moves
    "invert": False,          # ceiling mount: directions flipped, image rotated 180 deg
    "cam_flip": False,        # camera module fitted upside down in the head: image rotated 180 deg
    "patrol_dwell": 10.0,     # s at each preset
    "privacy_tilt": -20.0,    # tilt used in privacy mode (clamped to the range)
    "track_speed": 20.0,      # deg/s while following a subject (slower = quieter)
    "track_lost_wait": 8.0,   # s after losing the subject before returning home (0 = stay)
    "rec_enabled": False,     # record clips when something happens
    "rec_sensitivity": "mid", # low | mid | high (how much of the picture must change)
    "rec_person_check": False,  # also run the people detector on motion (marks events as "person")
    "rec_pre": 3.0,           # s kept before the event
    "rec_post": 5.0,          # s recorded after the last activity
    "rec_fps": 10.0,          # frames per second written
    "rec_max_gb": 4.0,        # oldest clips are deleted above this
    "rec_keep_days": 14.0,    # ...and after this many days (0 = no age limit)
    "stream_kbps": 1500,      # H.264 bitrate of the WebRTC view (800 | 1500 | 2500 | 4000)
}


def load_config(path: str | None) -> dict:
    cfg = json.loads(json.dumps(DEFAULT_CONFIG))
    if path:
        with open(path, "rb") as f:
            user = tomllib.load(f)
        for sec, vals in user.items():
            cfg.setdefault(sec, {}).update(vals)
    return cfg


class JsonStore:
    """A dict persisted as JSON (written atomically)."""

    def __init__(self, path: Path, default: dict, private: bool = False):
        self.path, self.private = path, private
        self.data = json.loads(json.dumps(default))
        if path.exists():
            try:
                for k, v in json.loads(path.read_text(encoding="utf-8")).items():
                    if isinstance(v, dict) and isinstance(self.data.get(k), dict):
                        self.data[k].update(v)
                    else:
                        self.data[k] = v
            except (OSError, ValueError):
                pass

    def save(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.data, ensure_ascii=False, indent=1), encoding="utf-8")
        if self.private:                                   # holds tokens: owner only
            try:
                os.chmod(tmp, 0o600)
            except OSError:
                pass
        os.replace(tmp, self.path)


# ---------------------------------------------------------------------------------------------- login
def hash_password(password: str, iterations: int = 200_000) -> str:
    salt = secrets.token_bytes(16)
    dk = hashlib.pbkdf2_hmac("sha256", password.encode(), salt, iterations)
    return "pbkdf2_sha256$%d$%s$%s" % (iterations, base64.b64encode(salt).decode(), base64.b64encode(dk).decode())


def check_password(password: str, stored: str) -> bool:
    try:
        algo, it, salt, dk = stored.split("$")
        if algo != "pbkdf2_sha256":
            return False
        got = hashlib.pbkdf2_hmac("sha256", password.encode(), base64.b64decode(salt), int(it))
        return hmac.compare_digest(got, base64.b64decode(dk))
    except ValueError:
        return False


class Sessions:
    """Stateless signed cookies: '<expiry>.<hmac>'. The key lives in the data dir."""
    COOKIE = "microptz_session"
    TTL = 30 * 24 * 3600

    def __init__(self, data_dir: Path):
        p = data_dir / "secret.key"
        if not p.exists():
            data_dir.mkdir(parents=True, exist_ok=True)
            p.write_bytes(secrets.token_bytes(32))
            try:
                os.chmod(p, 0o600)
            except OSError:
                pass
        self.key = p.read_bytes()

    def issue(self) -> str:
        exp = str(int(time.time()) + self.TTL)
        return exp + "." + hmac.new(self.key, exp.encode(), "sha256").hexdigest()

    def valid(self, token: str | None) -> bool:
        if not token or "." not in token:
            return False
        exp, sig = token.split(".", 1)
        good = hmac.new(self.key, exp.encode(), "sha256").hexdigest()
        return hmac.compare_digest(sig, good) and exp.isdigit() and int(exp) > time.time()


# ---------------------------------------------------------------------------------------------- geometry
def click_to_angles(nx: float, ny: float, pan: float, tilt: float, hfov: float, vfov: float) -> tuple[float, float]:
    """Image point (0..1 from the top-left, camera frame) -> pan/tilt that brings it to the centre."""
    dx = (2 * nx - 1) * math.tan(math.radians(hfov / 2))      # right
    dz = (1 - 2 * ny) * math.tan(math.radians(vfov / 2))      # up
    t = math.radians(tilt)
    y = math.cos(t) - dz * math.sin(t)                        # rotate the ray by the current tilt
    z = math.sin(t) + dz * math.cos(t)
    return pan + math.degrees(math.atan2(dx, y)), math.degrees(math.atan2(z, math.hypot(dx, y)))


def picture_rotated(settings: dict) -> bool:
    """Is the raw camera picture upside down? Hanging from the ceiling and a module fitted upside down cancel out."""
    return bool(settings.get("invert")) != bool(settings.get("cam_flip"))


def upright_jpeg(jpg: bytes, settings: dict) -> bytes:
    """The picture the right way up, for photos that leave the app (the page itself rotates with CSS)."""
    if not jpg or not picture_rotated(settings):
        return jpg
    try:
        import cv2
        import numpy as np
    except ImportError:
        return jpg
    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        return jpg
    ok, buf = cv2.imencode(".jpg", cv2.rotate(img, cv2.ROTATE_180), [cv2.IMWRITE_JPEG_QUALITY, 92])
    return buf.tobytes() if ok else jpg


def wrap_pan(pan: float, lo: float, hi: float) -> float:
    """The same direction one turn away, if only that is inside the pan range (195 -> -165)."""
    for p in (pan, pan - 360.0, pan + 360.0):
        if lo <= p <= hi:
            return p
    return pan


# ---------------------------------------------------------------------------------------------- status
def system_status() -> dict:
    st = {"temp": None, "net": None, "iface": None, "wifi_dbm": None}
    if not sys.platform.startswith("linux"):
        st["net"] = "pc"
        return st
    try:
        st["temp"] = int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000.0
    except (OSError, ValueError):
        pass
    try:
        best = None
        for line in Path("/proc/net/route").read_text().splitlines()[1:]:
            f = line.split()
            if f[1] == "00000000":                              # default route, lowest metric wins
                metric = int(f[6])
                if best is None or metric < best[1]:
                    best = (f[0], metric)
        if best:
            st["iface"] = best[0]
            st["net"] = "wifi" if best[0].startswith("wl") else "wired"
    except (OSError, ValueError, IndexError):
        pass
    try:
        for line in Path("/proc/net/wireless").read_text().splitlines()[2:]:
            f = line.split()
            st["wifi_dbm"] = float(f[3].rstrip("."))
    except (OSError, ValueError, IndexError):
        pass
    return st
