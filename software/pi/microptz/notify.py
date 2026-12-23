"""Notifications with a picture, sent from the Pi to services that push to a phone.

ntfy     - https://ntfy.sh (or your own server). Phone app subscribes to a topic. Note: on the public server
           anyone who knows the topic name can read it -> use a long random topic (the UI generates one).
discord  - a channel webhook URL.
telegram - a bot token (from @BotFather) and the chat id.
webhook  - POST JSON to any URL (Home Assistant, Slack incoming webhook, IFTTT, your own script...).
(LINE Notify ended in March 2025, so LINE is not offered.)

Events are queued and sent by a worker thread, so a slow network never holds up recording."""
from __future__ import annotations

import base64
import logging
import queue
import re
import secrets
import threading
import time

log = logging.getLogger("microptz.notify")

DEFAULT_NOTIFY = {
    "enabled": False,
    "cooldown": 300,                       # s between notifications
    "only_person": False,                  # notify only when a person was recognised
    "schedule": {"enabled": False, "from": "09:00", "to": "18:00"},   # only in this time window
    "public_url": "",                      # e.g. http://microptz.local - put in the notification as a link
    "ntfy": {"enabled": False, "server": "https://ntfy.sh", "topic": "", "token": ""},
    "discord": {"enabled": False, "url": ""},
    "telegram": {"enabled": False, "token": "", "chat_id": ""},
    "webhook": {"enabled": False, "url": ""},
}
CHANNELS = ("ntfy", "discord", "telegram", "webhook")
SECRETS = {("ntfy", "topic"), ("ntfy", "token"), ("discord", "url"), ("telegram", "token"), ("webhook", "url")}
MASK = "••••"
KIND_JA = {"motion": "動きを検知しました", "person": "人を検知しました", "track": "動くものを追っています",
           "manual": "録画", "test": "テスト通知です"}


def random_topic():
    return "microptz-" + secrets.token_urlsafe(12).replace("-", "x").replace("_", "y")


def masked(cfg: dict) -> dict:
    """Copy for the browser: secrets shown only as '••••' + last 4 characters."""
    out = {k: (dict(v) if isinstance(v, dict) else v) for k, v in cfg.items()}
    for ch, key in SECRETS:
        v = out[ch].get(key, "")
        out[ch][key] = (MASK + v[-4:]) if v else ""
    return out


def merge(cfg: dict, new: dict) -> dict:
    """Apply settings from the browser; a still-masked secret keeps its stored value."""
    for k, v in new.items():
        if k not in DEFAULT_NOTIFY:
            continue
        if isinstance(DEFAULT_NOTIFY[k], dict):
            if not isinstance(v, dict):
                continue
            for kk, vv in v.items():
                if kk not in DEFAULT_NOTIFY[k]:
                    continue
                if (k, kk) in SECRETS and isinstance(vv, str) and vv.startswith(MASK):
                    continue
                vv = _typed(DEFAULT_NOTIFY[k][kk], vv)
                if k == "schedule" and kk in ("from", "to") and not re.fullmatch(r"([01]\d|2[0-3]):[0-5]\d", vv):
                    raise ValueError("time must be HH:MM")
                if (k, kk) in (("ntfy", "server"), ("discord", "url"), ("webhook", "url")) and vv and \
                        not vv.startswith(("http://", "https://")):
                    raise ValueError(f"{k}.{kk} must start with http:// or https://")
                cfg.setdefault(k, {})[kk] = vv.strip() if isinstance(vv, str) else vv
        else:
            cfg[k] = _typed(DEFAULT_NOTIFY[k], v)
    if not 0 <= cfg["cooldown"] <= 86400:
        raise ValueError("cooldown must be 0..86400 s")
    return cfg


def _typed(default, v):
    if isinstance(default, bool):
        if not isinstance(v, bool):
            raise ValueError("expected true/false")
        return v
    if isinstance(default, (int, float)):
        return type(default)(float(v))
    return str(v)


def _rfc2047(s: str) -> str:
    """Non-ASCII text in an HTTP header (ntfy decodes this)."""
    try:
        s.encode("ascii")
        return s
    except UnicodeEncodeError:
        return "=?UTF-8?B?" + base64.b64encode(s.encode()).decode() + "?="


def _in_window(sched: dict, t: float) -> bool:
    if not sched.get("enabled"):
        return True
    lt = time.localtime(t)
    now = lt.tm_hour * 60 + lt.tm_min

    def mins(s):
        h, m = s.split(":")
        return int(h) * 60 + int(m)

    a, b = mins(sched["from"]), mins(sched["to"])
    return a <= now < b if a <= b else (now >= a or now < b)        # window may pass midnight


class Notifier:
    telegram_api = "https://api.telegram.org"

    def __init__(self, store, prepare=lambda jpg: jpg):
        """`store` is a JsonStore holding DEFAULT_NOTIFY's keys."""
        self.store = store
        self.prepare = prepare                 # picture -> the picture to send (turned the right way up)
        if not store.data["ntfy"].get("topic"):
            store.data["ntfy"]["topic"] = random_topic()
            store.save()
        self.last_sent = 0.0
        self.results: dict[str, dict] = {}             # channel -> {"ok", "at", "error"}
        self._q: queue.Queue = queue.Queue(maxsize=20)
        threading.Thread(target=self._run, name="notify", daemon=True).start()

    @property
    def cfg(self):
        return self.store.data

    @property
    def channels(self):
        return [c for c in CHANNELS if self.cfg[c].get("enabled")]

    @property
    def enabled(self):
        return bool(self.cfg.get("enabled")) and bool(self.channels)

    def event(self, eid, kind, start, jpg) -> bool:
        """Called by the recorder when an event starts (or turns out to be a person). Returns True when the
        event is dealt with (sent or deliberately skipped), False when a later upgrade may still notify."""
        if not self.enabled:
            return True
        if self.cfg.get("only_person") and kind != "person":
            return False
        now = time.time()
        if not _in_window(self.cfg.get("schedule", {}), now):
            return True
        if now - self.last_sent < float(self.cfg.get("cooldown", 300)):
            return True
        self.last_sent = now
        try:
            self._q.put_nowait((eid, kind, start, jpg, None))
        except queue.Full:
            log.warning("notification queue full, dropped")
        return True

    def test(self, jpg) -> dict:
        """Send a test message to every enabled channel now; returns per-channel results."""
        done = threading.Event()
        box = {}
        self._q.put((None, "test", time.time(), jpg, (done, box)))
        done.wait(40)
        return box or {"error": "timeout"}

    # ---------------------------------------------------------------- worker
    def _run(self):
        import httpx
        while True:
            eid, kind, start, jpg, reply = self._q.get()
            try:
                jpg = self.prepare(jpg)
            except Exception as e:
                log.warning("notification picture: %s", e)
            res = {}
            with httpx.Client(timeout=15.0, follow_redirects=True) as c:
                for ch in self.channels:
                    try:
                        getattr(self, "_send_" + ch)(c, eid, kind, start, jpg)
                        res[ch] = {"ok": True, "at": time.time(), "error": None}
                    except Exception as e:                 # report, never crash the worker
                        msg = str(e)
                        for ch2, key in SECRETS:           # do not echo secrets into logs or the UI
                            v = self.cfg[ch2].get(key)
                            if v and len(v) > 4:
                                msg = msg.replace(v, MASK)
                        res[ch] = {"ok": False, "at": time.time(), "error": msg[:200]}
                        log.warning("notify %s: %s", ch, msg)
            self.results.update(res)
            if reply:
                reply[1].update(res)
                reply[0].set()

    def _text(self, eid, kind, start):
        t = time.strftime("%m/%d %H:%M:%S", time.localtime(start))
        text = f"{KIND_JA.get(kind, kind)}（{t}）"
        link = self._link(eid)
        return text, link

    def _link(self, eid):
        base = self.cfg.get("public_url", "").rstrip("/")
        if not base:
            return None
        return f"{base}/#event={eid}" if eid else base + "/"

    def _send_ntfy(self, c, eid, kind, start, jpg):
        n = self.cfg["ntfy"]
        if not n.get("topic"):
            raise ValueError("no topic")
        text, link = self._text(eid, kind, start)
        h = {"Title": _rfc2047("micro PTZ"), "Message": _rfc2047(text),
             "Tags": "bust_in_silhouette" if kind == "person" else "video_camera"}
        if link:
            h["Click"] = link
        if n.get("token"):
            h["Authorization"] = "Bearer " + n["token"]
        url = n.get("server", "https://ntfy.sh").rstrip("/") + "/" + n["topic"]
        if jpg:
            h["Filename"] = "microptz.jpg"
            r = c.put(url, content=jpg, headers=h)
        else:
            r = c.post(url, content=text.encode(), headers={k: v for k, v in h.items() if k != "Message"})
        r.raise_for_status()

    def _send_discord(self, c, eid, kind, start, jpg):
        import json
        text, link = self._text(eid, kind, start)
        payload = {"content": text + (f"\n{link}" if link else "")}
        files = {"files[0]": ("microptz.jpg", jpg, "image/jpeg")} if jpg else None
        r = c.post(self.cfg["discord"]["url"], data={"payload_json": json.dumps(payload)}, files=files)
        r.raise_for_status()

    def _send_telegram(self, c, eid, kind, start, jpg):
        t = self.cfg["telegram"]
        text, link = self._text(eid, kind, start)
        cap = text + (f"\n{link}" if link else "")
        base = f"{self.telegram_api}/bot{t['token']}"
        if jpg:
            r = c.post(base + "/sendPhoto", data={"chat_id": t["chat_id"], "caption": cap},
                       files={"photo": ("microptz.jpg", jpg, "image/jpeg")})
        else:
            r = c.post(base + "/sendMessage", data={"chat_id": t["chat_id"], "text": cap})
        r.raise_for_status()

    def _send_webhook(self, c, eid, kind, start, jpg):
        text, link = self._text(eid, kind, start)
        body = {"text": text, "content": text, "kind": kind, "event_id": eid, "time": start, "link": link,
                "image_jpeg_base64": base64.b64encode(jpg).decode() if jpg else None}
        r = c.post(self.cfg["webhook"]["url"], json=body)
        r.raise_for_status()
