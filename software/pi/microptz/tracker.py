"""Subject tracking: keeps a subject near the centre of the picture.

Runs in its own thread on the Pi. Each video frame is decoded at 1/4 size (libjpeg DCT scaling, cheap) and
1. a *detector* proposes subjects:  motion = frame difference while the camera stands still,
                                    face   = YuNet (if the model file is present) or Haar cascade,
                                    person = HOG people detector (slow: every ~0.8 s),
                                    select = none (the user drew a box on the video);
2. a *template tracker* (normalised cross-correlation in a search window, predicted with the camera's own
   motion) follows the chosen subject between detections and while the camera turns;
3. the *controller* converts the subject's position into pan/tilt with the camera pose at the frame's
   capture time and sends GOTO only when the subject leaves a central dead zone (quiet: the motors do not
   hum for small movements).
Angles here are in the device frame; image coordinates in the camera's own (unrotated) frame."""
from __future__ import annotations

import logging
import math
import os
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

from .support import click_to_angles, picture_rotated, wrap_pan

log = logging.getLogger("microptz.track")

MODES = ("off", "motion", "face", "person", "select")
DEAD_X, DEAD_Y = 0.10, 0.12        # start moving when the aim point leaves this zone (fraction of the frame)
INNER = 0.04                       # ...and keep re-aiming until it is this close to the centre
CMD_PERIOD = 0.3                   # s between GOTO updates
STILL_S = 0.6                      # camera must have stood still this long for motion detection
LEAD_S = 0.5                       # aim this far ahead of a moving subject
VMAX_LEAD = 25.0                   # deg/s cap on the estimated subject speed


def _velocity(hist):
    """Least-squares angular velocity of the subject over the last ~1 s (deg/s)."""
    pts = [p for p in hist if p[0] >= hist[-1][0] - 1.0]
    if len(pts) < 4 or pts[-1][0] - pts[0][0] < 0.3:
        return 0.0, 0.0
    t = np.array([p[0] for p in pts]) - pts[-1][0]
    out = []
    for k in (1, 2):
        v = np.polyfit(t, np.array([p[k] for p in pts]), 1)[0]
        out.append(float(max(-VMAX_LEAD, min(VMAX_LEAD, v))))
    return out[0], out[1]


def _clip_box(b, W, H):
    x, y, w, h = b
    w, h = max(8, min(w, W)), max(8, min(h, H))
    return [int(min(max(0, x), W - w)), int(min(max(0, y), H - h)), int(w), int(h)]


def _turn(b):
    """A normalised box [x0, y0, x1, y1] in the picture turned by 180 deg."""
    return [1 - b[2], 1 - b[3], 1 - b[0], 1 - b[1]]


def _iou(a, b):
    ax0, ay0, aw, ah = a
    bx0, by0, bw, bh = b
    ix = max(0, min(ax0 + aw, bx0 + bw) - max(ax0, bx0))
    iy = max(0, min(ay0 + ah, by0 + bh) - max(ay0, by0))
    inter = ix * iy
    return inter / float(aw * ah + bw * bh - inter + 1e-9)


class TemplateTrack:
    """Follows a subject by combining two cues around its predicted position:
    shape  - normalised cross-correlation of a colour template,
    colour - a discriminative hue/saturation model: colours frequent on the subject but rare in its
             surroundings score high (an orange shirt in front of a book shelf: the shelf's colours are
             in the surroundings too, so they do not attract the tracker).
    `inner` keeps only the middle of a loosely drawn box (less background in the template)."""
    W_COLOUR = 0.5

    def __init__(self, img, box, inner=False):
        H, W = img.shape[:2]
        if inner:
            x, y, w, h = box
            box = [x + 0.2 * w, y + 0.1 * h, 0.6 * w, 0.8 * h]
        self.box = _clip_box(box, W, H)
        x, y, w, h = self.box
        self.tmpl = img[y:y + h, x:x + w].copy()
        self.first = self.tmpl.copy()             # for re-acquisition after a loss
        self.hist = self._colour_model(img, self.box)
        self.score = 1.0
        self.bad = 0

    @staticmethod
    def _colour_model(img, box):
        x, y, w, h = box
        H, W = img.shape[:2]
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        obj = np.zeros((H, W), np.uint8)
        obj[y:y + h, x:x + w] = 255
        sur = np.zeros((H, W), np.uint8)
        sur[max(0, y - h // 2):y + h + h // 2, max(0, x - w):x + 2 * w] = 255
        sur[y:y + h, x:x + w] = 0
        rng = [0, 180, 0, 256]
        ho = cv2.calcHist([hsv], [0, 1], obj, [18, 8], rng)
        hs = cv2.calcHist([hsv], [0, 1], sur, [18, 8], rng)
        ho /= ho.sum() + 1e-6
        hs /= hs.sum() + 1e-6
        return (ho / (ho + hs + 1e-6) * 255.0).astype(np.float32)     # P(subject | colour)

    def _match(self, region):
        """Combined score for every top-left position of the template inside `region`."""
        h, w = self.tmpl.shape[:2]
        ncc = cv2.matchTemplate(region, self.tmpl, cv2.TM_CCOEFF_NORMED)
        hsv = cv2.cvtColor(region, cv2.COLOR_BGR2HSV)
        p = cv2.calcBackProject([hsv], [0, 1], self.hist, [0, 180, 0, 256], 1).astype(np.float64)
        ii = cv2.integral(p)
        colour = (ii[h:, w:] - ii[:-h, w:] - ii[h:, :-w] + ii[:-h, :-w]) / (w * h * 255.0)
        return (1 - self.W_COLOUR) * ncc + self.W_COLOUR * colour.astype(np.float32)

    @property
    def lost(self):
        return self.bad > 10

    def update(self, img, shift):
        H, W = img.shape[:2]
        x, y, w, h = self.box
        x, y = x + shift[0], y + shift[1]
        mx, my = max(10, w), max(10, h)
        sx0, sy0 = int(max(0, x - mx)), int(max(0, y - my))
        sx1, sy1 = int(min(W, x + w + mx)), int(min(H, y + h + my))
        region = img[sy0:sy1, sx0:sx1]
        if region.shape[0] < h + 1 or region.shape[1] < w + 1:
            self.bad += 1
            self.box = _clip_box([x, y, w, h], W, H)
            return False
        _, score, _, loc = cv2.minMaxLoc(self._match(region))
        self.score = float(score)
        if score >= 0.45:
            self.box = [sx0 + loc[0], sy0 + loc[1], w, h]
            self.bad = 0
            if score > 0.7:                       # slowly follow changes of appearance
                bx, by = self.box[0], self.box[1]
                patch = img[by:by + h, bx:bx + w]
                if patch.shape == self.tmpl.shape:
                    self.tmpl = cv2.addWeighted(self.tmpl, 0.85, patch, 0.15, 0)
            return True
        self.box = _clip_box([x, y, w, h], W, H)  # coast on the prediction
        self.bad += 1
        return False

    def search_all(self, img, thr=0.6):
        """Full-frame search with the original appearance (select mode, after a loss)."""
        h, w = self.first.shape[:2]
        if img.shape[0] <= h or img.shape[1] <= w:
            return False
        cur, self.tmpl = self.tmpl, self.first
        _, score, _, loc = cv2.minMaxLoc(self._match(img))
        if score < thr:
            self.tmpl = cur
            return False
        self.box = [loc[0], loc[1], w, h]
        self.bad, self.score = 0, float(score)
        return True


SELECT_WATCH = 4                   # frames watched for motion before a user-drawn box is turned into a track


def _select_init(img, drawn, blobs):
    """Track for a user-drawn box: the moving region overlapping it (widened by half a box), else the box."""
    x, y, w, h = drawn
    near = [x - 0.5 * w, y, 2.0 * w, h]
    hits = [b for b in blobs if _inter(b, near) > 0.3 * b[2] * b[3]]
    if hits:
        ux0 = min(b[0] for b in hits)
        ux1 = max(b[0] + b[2] for b in hits)
        uy0 = min(b[1] for b in hits)
        uy1 = max(b[1] + b[3] for b in hits)
        if (ux1 - ux0) * (uy1 - uy0) > 0.15 * w * h:
            # horizontal extent from the motion, vertical extent from the drawing where it is larger
            # (a moving body often only differs at its edges, the user knows how tall it is)
            uy0, uy1 = min(uy0, y + 0.1 * h), max(uy1, y + 0.9 * h)
            return TemplateTrack(img, [ux0, uy0, ux1 - ux0, uy1 - uy0])
    return TemplateTrack(img, drawn, inner=True)


def _inter(a, b):
    ix = max(0.0, min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1]))
    return ix * iy


class MotionDetector:
    def __init__(self):
        self.prev: deque = deque(maxlen=3)

    def reset(self):
        self.prev.clear()

    def detect(self, gray):
        g = cv2.GaussianBlur(gray, (5, 5), 0)
        boxes = []
        if len(self.prev) >= 2:
            # three-frame difference: pixels that differ from BOTH earlier frames = where the subject is now
            # (a plain two-frame difference also marks where it was, and the box would be half background)
            _, m1 = cv2.threshold(cv2.absdiff(g, self.prev[-1]), 18, 255, cv2.THRESH_BINARY)
            _, m2 = cv2.threshold(cv2.absdiff(g, self.prev[0]), 18, 255, cv2.THRESH_BINARY)
            m = cv2.bitwise_and(m1, m2)
            m = cv2.dilate(m, None, iterations=4)
            cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            amin = 0.004 * g.shape[0] * g.shape[1]
            boxes = [list(cv2.boundingRect(c)) for c in cnts if cv2.contourArea(c) > amin]
            boxes.sort(key=lambda b: -b[2] * b[3])
        self.prev.append(g)
        return boxes


class FaceDetector:
    def __init__(self, model_dir: Path | None):
        self.yunet = None
        model = model_dir / "face_detection_yunet.onnx" if model_dir else None
        if model and model.exists() and hasattr(cv2, "FaceDetectorYN_create"):
            self.yunet = cv2.FaceDetectorYN_create(str(model), "", (320, 320), 0.7, 0.3, 20)
            log.info("face detector: YuNet")
        else:
            path = None
            for d in (getattr(getattr(cv2, "data", None), "haarcascades", ""), "/usr/share/opencv4/haarcascades/"):
                p = os.path.join(d, "haarcascade_frontalface_default.xml")
                if d and os.path.exists(p):
                    path = p
                    break
            self.haar = cv2.CascadeClassifier(path) if path else None
            log.info("face detector: Haar cascade (%s)", path)

    def detect(self, bgr, gray):
        if self.yunet is not None:
            self.yunet.setInputSize((bgr.shape[1], bgr.shape[0]))
            _, faces = self.yunet.detect(bgr)
            return [[int(v) for v in f[:4]] for f in (faces if faces is not None else [])]
        if self.haar is None:
            return []
        faces = self.haar.detectMultiScale(gray, scaleFactor=1.15, minNeighbors=5, minSize=(14, 14))
        return [list(map(int, f)) for f in faces]


class PersonDetector:
    PERIOD = 0.8

    def __init__(self):
        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self.last = 0.0

    def detect(self, bgr_half):
        now = time.monotonic()
        if now - self.last < self.PERIOD:
            return None                                       # not run this frame
        self.last = now
        rects, weights = self.hog.detectMultiScale(bgr_half, winStride=(8, 8), padding=(8, 8), scale=1.08)
        out = [[int(x / 2), int(y / 2), int(w / 2), int(h / 2)] for (x, y, w, h), wt in zip(rects, np.ravel(weights))
               if wt > 0.4]
        out.sort(key=lambda b: -b[2] * b[3])
        return out


class Tracker:
    def __init__(self, link, camera, hfov, vfov, settings: dict, limits: dict, latency: float = 0.1,
                 model_dir: Path | None = None, home_pose=None):
        self.link, self.cam = link, camera
        self.hfov, self.vfov = hfov, vfov
        self.settings, self.limits = settings, limits
        self.latency = latency
        self.model_dir = model_dir
        self.home_pose = home_pose                     # callable -> (pan, tilt) device frame, or None
        self.mode = "off"
        self.status = {"mode": "off", "state": "off", "box": None, "score": 0.0, "fps": 0.0}
        self._req = None
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._face = None
        self._person = None
        threading.Thread(target=self._run, name="tracker", daemon=True).start()

    # ---------------------------------------------------------------- control from the web app
    def set_mode(self, mode: str, box=None):
        if mode not in MODES:
            raise ValueError(mode)
        with self._lock:
            self._req = (mode, box)
        self._wake.set()

    @property
    def active(self):
        return self.mode != "off"

    # ---------------------------------------------------------------- thread
    def _run(self):
        while True:
            self._wake.wait(0.5 if self.mode == "off" else 0.01)
            self._wake.clear()
            try:
                self._loop()
            except Exception:                              # never die: report and fall back to off
                log.exception("tracker crashed")
                self.mode = "off"
                self.status = {"mode": "off", "state": "error", "box": None, "score": 0.0, "fps": 0.0}
                time.sleep(1.0)

    def _take_request(self):
        with self._lock:
            req, self._req = self._req, None
        return req

    def _loop(self):
        req = self._take_request()
        if req is None or req[0] == "off":
            if req is not None:
                self.mode = "off"
                self.cam.release("track")
                self.status = {"mode": "off", "state": "off", "box": None, "score": 0.0, "fps": 0.0}
            return
        mode, sel_box = req
        self.mode = mode
        # Pictures are analysed the right way up (faces and people are only recognised like that), so angles in
        # this loop are in the user frame: s * device. Boxes go in and out in the head's frame, like clicks.
        # A change of either setting stops the tracking (app.py), so they are fixed for this run.
        rotated, ceiling = picture_rotated(self.settings), bool(self.settings.get("invert"))
        s = -1.0 if ceiling else 1.0
        if ceiling and sel_box is not None:
            sel_box = _turn(sel_box)
        self.cam.acquire("track")
        log.info("tracking: %s", mode)
        if mode == "face" and self._face is None:
            self._face = FaceDetector(self.model_dir)
        if mode == "person" and self._person is None:
            self._person = PersonDetector()
        motion = MotionDetector()
        track: TemplateTrack | None = None
        last_seq, prev_pose = -1, None
        last_cmd, last_tgt = 0.0, None
        centering = False
        lost_since = None
        returned = False
        start_pose = (self.link.state.pan, self.link.state.tilt)
        fps_t, fps_n, fps = time.monotonic(), 0, 0.0
        pending_select = sel_box
        sel_frames = 0
        elsewhere = 0
        aim_hist: deque = deque(maxlen=15)
        proc_ms = 0.0

        while True:
            nxt = self._take_request()
            if nxt is not None:                            # mode change: restart the loop with it
                with self._lock:
                    self._req = nxt
                self._wake.set()
                return
            seq, jpg, t_cap = self.cam.latest()
            if seq == last_seq or not jpg:
                time.sleep(0.01)
                continue
            last_seq = seq
            t_proc = time.perf_counter()
            buf = np.frombuffer(jpg, np.uint8)
            if mode == "person":
                half = cv2.imdecode(buf, cv2.IMREAD_REDUCED_COLOR_2)
                if half is None:
                    continue
                if rotated:
                    half = cv2.rotate(half, cv2.ROTATE_180)
                bgr = cv2.resize(half, (half.shape[1] // 2, half.shape[0] // 2), interpolation=cv2.INTER_AREA)
            else:
                half = None
                bgr = cv2.imdecode(buf, cv2.IMREAD_REDUCED_COLOR_4)
                if bgr is None:
                    continue
                if rotated:
                    bgr = cv2.rotate(bgr, cv2.ROTATE_180)
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            H, W = gray.shape
            pose = self.link.pose_at(t_cap - self.latency)
            pose = (s * pose[0], s * pose[1])
            still = self.link.still_for(STILL_S)

            # predicted image shift from the camera's own motion since the previous frame
            shift = (0.0, 0.0)
            if prev_pose is not None:
                # panning moves the picture less the further the camera is tilted (cos 75 deg = 0.26)
                shift = (-(pose[0] - prev_pose[0]) * math.cos(math.radians(pose[1])) / self.hfov * W,
                         (pose[1] - prev_pose[1]) / self.vfov * H)
            prev_pose = pose

            if pending_select is not None:                 # user-drawn box, normalised [x0, y0, x1, y1]
                # The user drew on a picture that was already ~0.3 s old, so a walking subject has moved on
                # and the box is partly background. Watch a few frames first: if something moves inside
                # (or right next to) the box, start on the moving thing instead of the drawn rectangle.
                x0, y0, x1, y1 = pending_select
                drawn = [x0 * W, y0 * H, (x1 - x0) * W, (y1 - y0) * H]
                blobs = motion.detect(gray) if still else []
                sel_frames += 1
                if still and sel_frames < SELECT_WATCH:
                    continue
                track = _select_init(bgr, drawn, blobs)
                pending_select = None
                aim_hist.clear()
            elif track is not None:
                track.update(bgr, shift)

            # detection
            dets = None
            if mode == "motion":
                if still:
                    dets = motion.detect(gray)
                else:
                    motion.reset()
            elif mode == "face":
                dets = self._face.detect(bgr, gray)
            elif mode == "person":
                dets = self._person.detect(half)
            if dets:
                if track is None or track.lost:
                    track = TemplateTrack(bgr, dets[0])
                    elsewhere = 0
                    aim_hist.clear()
                else:
                    best = max(dets, key=lambda d: _iou(d, track.box))
                    if _iou(best, track.box) > 0.2:
                        elsewhere = 0
                        if mode != "motion" or track.score < 0.6:
                            track = TemplateTrack(bgr, best)   # re-anchor on the detector
                    else:
                        # the detector keeps seeing the subject somewhere else: the template has drifted
                        # onto background (or the subject changed) -> switch after a few frames
                        elsewhere += 1
                        if elsewhere >= 3:
                            track = TemplateTrack(bgr, dets[0])
                            elsewhere = 0
                            aim_hist.clear()
            if mode == "select" and track is not None and track.lost and still:
                track.search_all(bgr)

            # control
            tracking = track is not None and not track.lost
            if tracking:
                lost_since, returned = None, False
                x, y, w, h = track.box
                ax = (x + w / 2) / W
                ay = (y + h * (0.3 if mode == "person" else 0.5)) / H     # aim at the upper body
                off_x, off_y = abs(ax - 0.5), abs(ay - 0.5)
                # where the subject is in the world, and how fast it moves there (to aim a little ahead)
                wp, wt = click_to_angles(ax, ay, pose[0], pose[1], self.hfov, self.vfov)
                aim_hist.append((t_cap, wp, wt))
                vp, vt = _velocity(aim_hist)
                if off_x > DEAD_X or off_y > DEAD_Y:
                    centering = True
                elif off_x < INNER and off_y < INNER:
                    centering = False
                now = time.monotonic()
                if centering and now - last_cmd > CMD_PERIOD:
                    tp, tt = s * (wp + vp * LEAD_S), s * (wt + vt * LEAD_S)      # device frame from here on
                    if abs(wp - pose[0]) > 90.0:           # past straight up / down: it is on the other side
                        tp = wrap_pan(tp, *self.limits["pan"])
                    tp = min(self.limits["pan"][1], max(self.limits["pan"][0], tp))
                    tt = min(self.limits["tilt"][1], max(self.limits["tilt"][0], tt))
                    if last_tgt is None or abs(tp - last_tgt[0]) > 0.8 or abs(tt - last_tgt[1]) > 0.8 or \
                            self.link.state.mode in ("idle", "sleep"):
                        self._goto(tp, tt)
                        last_cmd, last_tgt = now, (tp, tt)
            else:
                centering = False
                if track is not None and lost_since is None:
                    lost_since = time.monotonic()
                wait = float(self.settings.get("track_lost_wait", 8.0))
                if lost_since and not returned and time.monotonic() - lost_since > wait and wait > 0:
                    home = (self.home_pose() if self.home_pose else None) or start_pose
                    self._goto(*home)
                    returned, last_tgt = True, None
                    motion.reset()

            proc_ms = 0.9 * proc_ms + 0.1 * (time.perf_counter() - t_proc) * 1000.0
            fps_n += 1
            if time.monotonic() - fps_t > 1.0:
                fps = fps_n / (time.monotonic() - fps_t)
                fps_t, fps_n = time.monotonic(), 0
            if tracking:
                state = "tracking"
            elif track is not None and lost_since is not None and not returned:
                state = "lost"
            else:
                state = "searching"
            box = None
            if track is not None:
                x, y, w, h = track.box
                box = [round(x / W, 4), round(y / H, 4), round((x + w) / W, 4), round((y + h) / H, 4)]
                if ceiling:
                    box = [round(v, 4) for v in _turn(box)]
            self.status = {"mode": mode, "state": state, "box": box, "score": round(track.score, 2) if track else 0.0,
                           "fps": round(fps, 1), "proc_ms": round(proc_ms, 1),
                           "lost_in": (round(max(0.0, float(self.settings.get("track_lost_wait", 8.0)) -
                                                 (time.monotonic() - lost_since)), 1) if state == "lost" else None)}

    def _goto(self, pan, tilt):
        try:
            self.link.goto(pan, tilt, float(self.settings.get("track_speed", 20.0)))
        except Exception as e:                             # device busy / fault: report, keep tracking
            log.warning("tracking goto failed: %s", e)
