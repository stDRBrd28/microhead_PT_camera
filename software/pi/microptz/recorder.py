"""Event recording.

Watcher   - looks for activity: motion (background difference while the camera stands still) or a subject
            being followed by the tracker; optionally confirms people with the HOG detector.
Recorder  - keeps a few seconds of frames in memory (pre-roll) and, when the watcher reports activity, writes
            them and what follows into an AVI file until things have been quiet for a while. Manual recording
            uses the same path. Frames are the camera's own JPEGs: nothing is re-encoded (cheap on the Pi).
EventStore- the list of events (SQLite) with a small thumbnail each; old clips are removed automatically.
AVI       - a minimal Motion-JPEG AVI writer/reader (plays in VLC, ffmpeg, OpenCV; the web page plays it back
            as an MJPEG stream)."""
from __future__ import annotations

import logging
import os
import shutil
import sqlite3
import struct
import threading
import time
from collections import deque
from pathlib import Path

from .support import picture_rotated

log = logging.getLogger("microptz.rec")

try:                                       # motion detection needs OpenCV; manual recording does not
    import cv2
    import numpy as np
except ImportError:                        # pragma: no cover - depends on the install
    cv2 = None
    np = None

SENSITIVITY = {"low": 0.02, "mid": 0.008, "high": 0.003}   # changed fraction of the picture
MAX_CLIP_S = 300.0                         # longer events are split into several clips
NOTIFY_DELAY_S = 1.0                       # wait this long into an event for a better picture to send
THUMB_S = 3.0                              # the thumbnail is the frame with the most change in this time
STALE_S = 3.0                              # no new frame for this long = camera gone


# ---------------------------------------------------------------------------------------------- AVI
def jpeg_size(jpg: bytes):
    """(width, height) from a JPEG's SOF marker, or None."""
    i = 2
    n = len(jpg)
    while i + 9 < n:
        if jpg[i] != 0xFF:
            i += 1
            continue
        m = jpg[i + 1]
        if m in (0xD8, 0x01) or 0xD0 <= m <= 0xD7 or m == 0xFF:
            i += 2 if m != 0xFF else 1
            continue
        seg = struct.unpack(">H", jpg[i + 2:i + 4])[0]
        if 0xC0 <= m <= 0xCF and m not in (0xC4, 0xC8, 0xCC):
            h, w = struct.unpack(">HH", jpg[i + 5:i + 9])
            return w, h
        i += 2 + seg
    return None


HEADER = 224                               # bytes before the first frame chunk
MOVI = 220                                 # position of the 'movi' fourcc (idx1 offsets count from here)


def _avi_header(w, h, fps, frames, max_chunk, movi_size, file_size):
    scale, rate = 1000, int(round(fps * 1000))
    avih = struct.pack("<14I", int(1e6 / fps), max_chunk * int(fps + 1), 0, 0x10, frames, 0, 1, max_chunk,
                       w, h, 0, 0, 0, 0)
    strh = b"vidsMJPG" + struct.pack("<IHH6IiI4h", 0, 0, 0, 0, scale, rate, 0, frames, max_chunk, -1, 0,
                                     0, 0, w, h)
    strf = struct.pack("<IiiHH4sIiiII", 40, w, h, 1, 24, b"MJPG", w * h * 3, 0, 0, 0, 0)
    strl = b"strl" + b"strh" + struct.pack("<I", 56) + strh + b"strf" + struct.pack("<I", 40) + strf
    hdrl = b"hdrl" + b"avih" + struct.pack("<I", 56) + avih + b"LIST" + struct.pack("<I", len(strl)) + strl
    out = (b"RIFF" + struct.pack("<I", file_size - 8) + b"AVI " + b"LIST" + struct.pack("<I", len(hdrl)) + hdrl +
           b"LIST" + struct.pack("<I", movi_size) + b"movi")
    assert len(out) == HEADER, len(out)
    return out


class AviWriter:
    def __init__(self, path: Path, fps: float):
        self.path, self.fps = path, fps
        self.f = open(path, "wb")
        self.index: list[tuple[int, int]] = []   # (offset from MOVI, size)
        self.size = None
        self.max_chunk = 0
        self.pos = HEADER

    def write(self, jpg: bytes):
        if self.size is None:
            self.size = jpeg_size(jpg) or (0, 0)
            self.f.write(_avi_header(*self.size, self.fps, 0, 0, 4, HEADER))
        n = len(jpg)
        self.f.write(b"00dc" + struct.pack("<I", n) + jpg + (b"\0" if n & 1 else b""))
        self.index.append((self.pos - MOVI, n))
        self.pos += 8 + n + (n & 1)
        self.max_chunk = max(self.max_chunk, n)

    @property
    def frames(self):
        return len(self.index)

    def close(self):
        if self.size is None:                    # nothing written
            self.f.close()
            self.path.unlink(missing_ok=True)
            return 0
        _finish(self.f, self.index, self.size, self.fps, self.max_chunk)
        self.f.close()
        return self.path.stat().st_size


def _finish(f, index, size, fps, max_chunk):
    f.seek(0, os.SEEK_END)
    movi_end = f.tell()
    f.write(b"idx1" + struct.pack("<I", 16 * len(index)))
    f.write(b"".join(struct.pack("<4sIII", b"00dc", 0x10, off, n) for off, n in index))
    total = f.tell()
    f.seek(0)
    f.write(_avi_header(*size, fps, len(index), max_chunk, movi_end - MOVI, total))
    f.flush()


def avi_repair(path: Path) -> int:
    """Finish a clip whose writer died (power cut): keep the complete frames, write index and header."""
    with open(path, "r+b") as f:
        head = f.read(HEADER)
        if len(head) < HEADER or head[:4] != b"RIFF":
            return 0
        scale, rate = struct.unpack("<II", head[128:136])
        fps = rate / scale if scale else 10.0
        end = os.fstat(f.fileno()).st_size
        pos, index, max_chunk, size = HEADER, [], 0, None
        while pos + 8 <= end:
            f.seek(pos)
            cid, n = struct.unpack("<4sI", f.read(8))
            if cid != b"00dc" or pos + 8 + n > end:
                break
            if size is None:
                size = jpeg_size(f.read(min(n, 2048))) or (0, 0)
            index.append((pos - MOVI, n))
            max_chunk = max(max_chunk, n)
            pos += 8 + n + (n & 1)
        f.truncate(pos)
        if not index:
            return 0
        _finish(f, index, size, fps, max_chunk)
        return len(index)


class AviReader:
    def __init__(self, path: Path):
        self.f = open(path, "rb")
        head = self.f.read(HEADER)
        if head[:4] != b"RIFF" or head[8:12] != b"AVI ":
            raise ValueError("not an AVI file")
        scale, rate = struct.unpack("<II", head[128:136])
        self.fps = rate / scale if scale else 10.0
        movi_size = struct.unpack("<I", head[216:220])[0]
        self.f.seek(MOVI + movi_size)
        cid, n = struct.unpack("<4sI", self.f.read(8))
        if cid != b"idx1":
            raise ValueError("no index")
        raw = self.f.read(n)
        self.index = [(MOVI + off + 8, size) for _, _, off, size in struct.iter_unpack("<4sIII", raw)]
        self._lock = threading.Lock()

    @property
    def frames(self):
        return len(self.index)

    @property
    def duration(self):
        return self.frames / self.fps

    def frame(self, i: int) -> bytes:
        off, n = self.index[max(0, min(len(self.index) - 1, i))]
        with self._lock:
            self.f.seek(off)
            return self.f.read(n)

    def close(self):
        self.f.close()


# ---------------------------------------------------------------------------------------------- events
class EventStore:
    def __init__(self, rec_dir: Path):
        self.dir = rec_dir
        rec_dir.mkdir(parents=True, exist_ok=True)
        self.db = sqlite3.connect(str(rec_dir / "events.db"), check_same_thread=False)
        self.db.row_factory = sqlite3.Row
        self.lock = threading.Lock()
        with self.lock:
            self.db.execute("""CREATE TABLE IF NOT EXISTS events(
                id INTEGER PRIMARY KEY, start REAL, end REAL, kind TEXT, video TEXT, thumb TEXT, size INTEGER,
                frames INTEGER, fps REAL, pan REAL, tilt REAL, keep INTEGER DEFAULT 0, open INTEGER DEFAULT 1)""")
            self.db.execute("CREATE INDEX IF NOT EXISTS ev_start ON events(start)")
            self.db.commit()

    def add(self, **kw) -> int:
        cols = ",".join(kw)
        with self.lock:
            cur = self.db.execute(f"INSERT INTO events({cols}) VALUES ({','.join('?' * len(kw))})", tuple(kw.values()))
            self.db.commit()
            return cur.lastrowid

    def update(self, eid: int, **kw):
        sets = ",".join(f"{k}=?" for k in kw)
        with self.lock:
            self.db.execute(f"UPDATE events SET {sets} WHERE id=?", (*kw.values(), eid))
            self.db.commit()

    def get(self, eid: int):
        with self.lock:
            r = self.db.execute("SELECT * FROM events WHERE id=?", (eid,)).fetchone()
        return dict(r) if r else None

    def query(self, t0: float, t1: float, limit: int = 500):
        with self.lock:
            rows = self.db.execute("SELECT * FROM events WHERE start>=? AND start<? ORDER BY start DESC LIMIT ?",
                                   (t0, t1, limit)).fetchall()
        return [dict(r) for r in rows]

    def days(self):
        """{'YYYY-MM-DD': count} in local time."""
        with self.lock:
            rows = self.db.execute("SELECT date(start, 'unixepoch', 'localtime') d, count(*) n FROM events "
                                   "GROUP BY d ORDER BY d DESC").fetchall()
        return {r["d"]: r["n"] for r in rows}

    def oldest(self, n=20):
        with self.lock:
            rows = self.db.execute("SELECT * FROM events WHERE open=0 AND keep=0 ORDER BY start LIMIT ?",
                                   (n,)).fetchall()
        return [dict(r) for r in rows]

    def open_rows(self):
        with self.lock:
            return [dict(r) for r in self.db.execute("SELECT * FROM events WHERE open=1").fetchall()]

    def total_size(self):
        with self.lock:
            return self.db.execute("SELECT coalesce(sum(size), 0) FROM events").fetchone()[0]

    def delete(self, ev: dict):
        for k in ("video", "thumb"):
            if ev.get(k):
                (self.dir / ev[k]).unlink(missing_ok=True)
        with self.lock:
            self.db.execute("DELETE FROM events WHERE id=?", (ev["id"],))
            self.db.commit()
        day = self.dir / time.strftime("%Y-%m-%d", time.localtime(ev["start"]))
        try:
            day.rmdir()                                    # only if empty
        except OSError:
            pass

    def close(self):
        with self.lock:
            self.db.close()


# ---------------------------------------------------------------------------------------------- watcher
class Watcher:
    """Decides whether something is happening. Runs at ~4 fps on 1/4-size frames."""
    PERIOD = 0.25

    def __init__(self, camera, link, settings: dict, tracker=None):
        self.cam, self.link, self.settings, self.tracker = camera, link, settings, tracker
        self.enabled = False
        self.last_activity = 0.0                         # time.time() of the last activity
        self.last_person = 0.0
        self.kind = "motion"
        self.fraction = 0.0                              # changed part of the picture (for the UI)
        self.box = None                                  # normalised box of the largest change
        self._hog = None
        self._stop = threading.Event()
        threading.Thread(target=self._run, name="watcher", daemon=True).start()

    def stop(self):
        self._stop.set()

    def _run(self):
        bg, n, hits, last_seq, last_hog = None, 0, 0, -1, 0.0
        while not self._stop.wait(self.PERIOD):
            if not self.enabled or cv2 is None:
                bg = None
                self.fraction, self.box = 0.0, None
                continue
            now = time.time()
            tr = self.tracker.status if self.tracker else None
            if tr and tr.get("state") == "tracking":     # the camera is following something: that is activity
                self.last_activity, self.kind, bg = now, "track", None
                continue
            if not self.link.still_for(1.0):             # own motion would look like motion
                bg = None
                continue
            seq, jpg, t = self.cam.latest()
            if seq == last_seq or not jpg or time.monotonic() - t > STALE_S:
                continue
            last_seq = seq
            try:
                g = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_4)
            except cv2.error:
                continue
            if g is None:
                continue
            g = cv2.GaussianBlur(g, (5, 5), 0)
            if bg is None or bg.shape != g.shape:
                bg, n, hits = g.astype(np.float32), 0, 0
                continue
            d = cv2.absdiff(g, cv2.convertScaleAbs(bg))
            _, m = cv2.threshold(d, 25, 255, cv2.THRESH_BINARY)
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            frac = float(np.count_nonzero(m)) / m.size
            cv2.accumulateWeighted(g, bg, 0.03)          # slow background: a person standing still stays visible
            n += 1
            if n < 4:                                    # let the background settle after the camera stopped
                continue
            if frac > 0.6:                               # light switched on/off: start over, not an event
                bg, n, hits = g.astype(np.float32), 0, 0
                continue
            self.fraction = frac
            thr = SENSITIVITY.get(self.settings.get("rec_sensitivity", "mid"), SENSITIVITY["mid"])
            hits = hits + 1 if frac > thr else 0
            if hits >= 2:                                # two analyses in a row (~0.5 s): not a flicker
                self.last_activity = now
                if self.kind == "track" or now - self.last_person > 30:
                    self.kind = "motion"
                x, y, w, h = cv2.boundingRect(m)
                H, W = m.shape
                self.box = [x / W, y / H, (x + w) / W, (y + h) / H]
                if self.settings.get("rec_person_check") and now - last_hog > 1.0:
                    last_hog = now
                    if self._person(jpg):
                        self.last_person, self.kind = now, "person"
            else:
                self.box = None

    def _person(self, jpg) -> bool:
        if self._hog is None:
            self._hog = cv2.HOGDescriptor()
            self._hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_2)
        if img is None:
            return False
        if picture_rotated(self.settings):               # the detector only knows people standing upright
            img = cv2.rotate(img, cv2.ROTATE_180)
        rects, weights = self._hog.detectMultiScale(img, winStride=(8, 8), padding=(8, 8), scale=1.08)
        return any(float(w) > 0.4 for w in (weights.ravel() if len(rects) else []))


# ---------------------------------------------------------------------------------------------- recorder
class Clip:
    def __init__(self, eid, kind, start, writer, thumb, jpg):
        self.id, self.kind, self.start, self.writer = eid, kind, start, writer
        self.t_open = time.time()
        self.thumb = thumb                     # relative path of the thumbnail
        self.best = (-1.0, jpg)                # (changed fraction, frame): the picture for thumbnail/notification
        self.thumb_done = False
        self.notify_pending = False
        self.notified = False


class Recorder:
    """Owns the clip being written. `privacy()` and `notifier` are supplied by the app."""

    def __init__(self, camera, link, settings: dict, rec_dir: Path, watcher: Watcher, notifier=None,
                 privacy=lambda: False, pose=None):
        self.cam, self.link, self.settings, self.dir = camera, link, settings, rec_dir
        self.watcher, self.notifier, self.privacy = watcher, notifier, privacy
        self.pose = pose or (lambda: (link.state.pan, link.state.tilt))
        self.store = EventStore(rec_dir)
        self.manual = False
        self.clip: Clip | None = None
        self.preroll: deque = deque()
        self.error = None
        self._stop = threading.Event()
        self._recover()
        self._thread = threading.Thread(target=self._run, name="recorder", daemon=True)
        self._thread.start()

    # ---------------------------------------------------------------- public
    @property
    def fps(self):
        return float(self.settings.get("rec_fps", 10))

    def detecting(self):
        return (self.settings.get("rec_enabled") or (self.notifier and self.notifier.enabled)) and not self.privacy()

    def status(self):
        c = self.clip
        return {"enabled": bool(self.settings.get("rec_enabled")), "manual": self.manual,
                "recording": c is not None and c.writer is not None,
                "event": None if c is None else {"id": c.id, "kind": c.kind, "start": c.start,
                                                 "secs": round(time.time() - c.start, 1)},
                "activity": round(self.watcher.fraction, 4), "error": self.error, "detector": cv2 is not None}

    def set_manual(self, on: bool):
        self.manual = bool(on)

    def close(self):
        self._stop.set()
        self._thread.join(timeout=3)
        self.watcher.stop()
        self.store.close()

    def usage(self):
        total = self.store.total_size()
        try:
            free = shutil.disk_usage(self.dir).free
        except OSError:
            free = None
        return {"used": total, "limit": int(float(self.settings.get("rec_max_gb", 4)) * 1e9), "free": free}

    # ---------------------------------------------------------------- thread
    def _recover(self):
        for ev in self.store.open_rows():               # clips cut short by a crash or power loss
            frames = 0
            if ev["video"]:
                p = self.dir / ev["video"]
                try:
                    frames = avi_repair(p) if p.exists() else 0
                except (OSError, struct.error) as e:
                    log.warning("repair %s: %s", p, e)
                if not frames:
                    p.unlink(missing_ok=True)
            fps = ev["fps"] or 10.0
            size = (self.dir / ev["video"]).stat().st_size if frames else 0
            self.store.update(ev["id"], open=0, frames=frames, size=size, video=ev["video"] if frames else None,
                              end=ev["start"] + frames / fps if frames else ev["start"])
            log.info("recovered event %s (%d frames)", ev["id"], frames)

    def _run(self):
        using = False
        nxt = time.monotonic()
        last_clean = 0.0
        while not self._stop.is_set():
            period = 1.0 / self.fps
            nxt += period
            delay = nxt - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                nxt = time.monotonic()                   # fell behind: do not try to catch up
            try:
                detect = bool(self.detecting())
                self.watcher.enabled = detect
                need = detect or self.manual or self.clip is not None
                if need != using:
                    (self.cam.acquire if need else self.cam.release)("rec")
                    using = need
                    self.preroll.clear()
                if time.monotonic() - last_clean > 60:
                    last_clean = time.monotonic()
                    self.cleanup()
                if not need:
                    continue
                self._tick(detect)
                self.error = None
            except Exception as e:                       # keep running (disk full, camera gone...)
                log.exception("recorder")
                self.error = str(e)
                self._close_clip()
                self._stop.wait(1.0)
        if self.clip:
            self._close_clip()
        if using:
            self.cam.release("rec")

    def _tick(self, detect):
        if self.privacy():
            self.manual = False
            self._close_clip()
            return
        seq, jpg, t = self.cam.latest()
        if not jpg or time.monotonic() - t > STALE_S:
            if self.clip and time.monotonic() - t > 10:
                self._close_clip()
            return
        pre_n = max(1, int(float(self.settings.get("rec_pre", 3)) * self.fps))
        self.preroll.append(jpg)
        while len(self.preroll) > pre_n:
            self.preroll.popleft()
        now = time.time()
        w = self.watcher
        post = float(self.settings.get("rec_post", 5))
        active = detect and now - w.last_activity < 0.6
        c = self.clip
        if c is None:
            if self.manual:
                self._open_clip("manual", jpg)
            elif active:
                self._open_clip(w.kind, jpg)
            return
        if c.writer:
            c.writer.write(jpg)
        age = now - c.t_open
        if c.kind != "manual" and age < THUMB_S and w.fraction > c.best[0]:
            c.best = (w.fraction, jpg)            # the frame where most of the subject is visible
        if c.notify_pending and age >= NOTIFY_DELAY_S:
            c.notify_pending = False
            self._notify(c, c.best[1])
        if not c.thumb_done and age >= THUMB_S:
            self._write_thumb(c)
        if c.kind != "manual" and w.kind == "person" and c.kind != "person" and now - w.last_person < 2:
            c.kind = "person"
            self.store.update(c.id, kind="person")
            self._notify(c, jpg)
        too_long = now - c.start > MAX_CLIP_S
        if c.kind == "manual":
            if not self.manual or too_long:
                self._close_clip()
                if self.manual:
                    self._open_clip("manual", jpg, preroll=False)
        elif self.manual:                                 # manual recording takes over
            self._close_clip()
            self._open_clip("manual", jpg, preroll=False)
        elif not detect or now - w.last_activity > post:
            self._close_clip()
        elif too_long:
            self._close_clip()
            self._open_clip(c.kind, jpg, preroll=False, notify=False)

    def _open_clip(self, kind, jpg, preroll=True, notify=True):
        self.cleanup(need=True)
        now = time.time()
        pre = list(self.preroll) if preroll else [jpg]
        start = now - (len(pre) - 1) / self.fps
        day = time.strftime("%Y-%m-%d", time.localtime(start))
        stem = time.strftime("%Y%m%d_%H%M%S", time.localtime(start)) + f"_{kind}"
        (self.dir / day).mkdir(parents=True, exist_ok=True)
        rel_thumb = f"{day}/{stem}.jpg"
        (self.dir / rel_thumb).write_bytes(_thumbnail(jpg))
        writer, rel_video = None, None
        if kind == "manual" or self.settings.get("rec_enabled"):
            rel_video = f"{day}/{stem}.avi"
            k = 1
            while (self.dir / rel_video).exists():
                rel_video = f"{day}/{stem}_{k}.avi"
                k += 1
            writer = AviWriter(self.dir / rel_video, self.fps)
            for f in pre:
                writer.write(f)
        pan, tilt = self.pose()
        eid = self.store.add(start=start, end=None, kind=kind, video=rel_video, thumb=rel_thumb, size=0,
                             frames=0, fps=self.fps, pan=round(pan, 2), tilt=round(tilt, 2), open=1)
        self.clip = Clip(eid, kind, start, writer, rel_thumb, jpg)
        self.clip.thumb_done = kind == "manual"
        self.clip.notify_pending = notify and kind != "manual"
        log.info("event %d (%s) %s", eid, kind, "recording" if writer else "no video")

    def _write_thumb(self, c: Clip):
        c.thumb_done = True
        try:
            (self.dir / c.thumb).write_bytes(_thumbnail(c.best[1]))
        except OSError as e:
            log.warning("thumbnail: %s", e)

    def _close_clip(self):
        c, self.clip = self.clip, None
        if c is None:
            return
        if c.notify_pending:                              # very short event: still tell
            c.notify_pending = False
            self._notify(c, c.best[1])
        if not c.thumb_done:
            self._write_thumb(c)
        size = frames = 0
        if c.writer:
            frames = c.writer.frames
            size = c.writer.close()
        end = c.start + frames / self.fps if frames else time.time()
        self.store.update(c.id, end=end, size=size, frames=frames, open=0,
                          **({} if frames or not c.writer else {"video": None}))

    def _notify(self, c: Clip, jpg):
        if self.notifier and not c.notified:
            if self.notifier.event(c.id, c.kind, c.start, jpg):
                c.notified = True

    # ---------------------------------------------------------------- storage
    def cleanup(self, need=False):
        """Delete the oldest unprotected events while over the size limit, older than the keep period, or
        while the disk is nearly full."""
        limit = float(self.settings.get("rec_max_gb", 4)) * 1e9
        keep_days = float(self.settings.get("rec_keep_days", 14))
        min_free = 300e6 if need else 500e6
        for _ in range(1000):
            old = self.store.oldest(1)
            if not old:
                return
            ev = old[0]
            try:
                free = shutil.disk_usage(self.dir).free
            except OSError:
                free = None
            reason = None
            if keep_days > 0 and ev["start"] < time.time() - keep_days * 86400:
                reason = "older than %g days" % keep_days
            elif self.store.total_size() > limit:
                reason = "over %.1f GB" % (limit / 1e9)
            elif free is not None and free < min_free:
                reason = "disk almost full"
            if not reason:
                return
            log.info("deleting event %d (%s)", ev["id"], reason)
            self.store.delete(ev)


def _thumbnail(jpg: bytes) -> bytes:
    if cv2 is None:
        return jpg
    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
    if img is None:
        return jpg
    if img.shape[1] > 320:
        img = cv2.resize(img, (320, int(img.shape[0] * 320 / img.shape[1])), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
    return buf.tobytes() if ok else jpg
