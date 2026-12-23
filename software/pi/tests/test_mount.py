"""The four ways to mount the camera (table / ceiling, module upright / upside down), against the simulator:
the picture is the right way up, clicks go to the right place, and tracking follows the person.
Run from software/pi:  python tests/test_mount.py [0 1 2 3]     (about 25 s for each mounting; default all)"""
import math
import sys
import tempfile
import time
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2                                                    # noqa: E402
import numpy as np                                            # noqa: E402
from fastapi.testclient import TestClient                     # noqa: E402

import microptz.camera as camera_mod                          # noqa: E402
from microptz.app import build                                # noqa: E402
from microptz.support import click_to_angles, load_config     # noqa: E402

# The simulated person walks on this clock, so that every mounting sees the same walk (pan 13 -> -32 -> -10).
# It keeps clear of the bookshelf (pan 40..66), where the tracker often loses the person in any mounting.
walk0 = 0.0
camera_mod.time = types.SimpleNamespace(time=lambda: time.monotonic() - walk0, monotonic=time.monotonic,
                                        sleep=time.sleep)
walk = camera_mod.time.time


def start_walk():
    global walk0
    walk0 = time.monotonic() - 20.0


fails = 0
MOUNTS = [(False, False), (False, True), (True, False), (True, True)]      # (ceiling, module upside down)


def check(cond, what):
    global fails
    print(("  ok    " if cond else "  FAIL  ") + what, flush=True)
    if not cond:
        fails += 1


def gray(jpg):
    return cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_4)


def upright(jpg, cam, pan, tilt):
    """Does the picture look like the room seen the right way up (and not like the same upside down)?"""
    a, ref = gray(jpg), gray(cam._render(pan, tilt, walk()))
    d = [float(np.mean(cv2.absdiff(a, r))) for r in (ref, cv2.rotate(ref, cv2.ROTATE_180))]
    return d[0] < 0.4 * d[1]


def person_pan(t):                                            # as in SimCamera._render (centre of the figure)
    return 10 + 45 * math.sin(2 * math.pi * t / 40.0) + 3


def run(ceiling, flipped):
    print(f"{'ceiling' if ceiling else 'table'}, module {'upside down' if flipped else 'upright'}", flush=True)
    app = build(load_config(None), True, Path(tempfile.mkdtemp()))
    ctl = app.state.ctl
    cam = ctl.tracker.cam
    cam.ceiling, cam.flipped = ceiling, flipped
    s = -1 if ceiling else 1
    with TestClient(app) as c:
        def still():
            time.sleep(0.4)
            t0 = time.monotonic()
            while ctl.link.state.mode in ("move", "vel") and time.monotonic() - t0 < 15:
                time.sleep(0.05)
            time.sleep(0.3)                                   # a new frame
            return s * ctl.link.state.pan, s * ctl.link.state.tilt                      # user frame

        time.sleep(1.0)
        c.put("/api/settings", json={"invert": ceiling, "cam_flip": flipped})
        c.post("/api/goto", json={"pan": -120, "tilt": 5, "speed": 90})                 # away from the person
        pan, tilt = still()
        check(abs(pan + 120) < 0.6 and abs(tilt - 5) < 0.6, f"goto -120 / 5 -> {pan:.1f} / {tilt:.1f}")
        check(upright(c.get("/api/snapshot").content, cam, pan, tilt), "saved photo is the right way up")
        check(upright(ctl.notifier.prepare(cam.frame), cam, pan, tilt), "notification photo is the right way up")

        # what app.js does: the shown picture is always upright; toCam() only undoes the ceiling mount
        vx, vy = 0.8, 0.3
        want = click_to_angles(vx, vy, pan, tilt, 66, 40.2)
        c.post("/api/center", json={"x": 1 - vx, "y": 1 - vy} if ceiling else {"x": vx, "y": vy})
        got = still()
        check(math.dist(want, got) < 0.8, f"click upper right -> {got[0]:.1f} / {got[1]:.1f} "
                                          f"(expected {want[0]:.1f} / {want[1]:.1f})")

        def follow(secs):
            """Fraction of the time the tracker's box lies on the person, and the person is in the picture."""
            t0, good, n, box = time.monotonic(), 0, 0, False
            while time.monotonic() - t0 < secs:
                time.sleep(0.1)
                st = ctl.tracker.status
                if st["state"] != "tracking" or not st["box"]:
                    if n:
                        n += 1
                    continue
                n += 1
                x0, y0, x1, y1 = st["box"]
                x = (x0 + x1) / 2
                x = 1 - x if ceiling else x                   # as app.js draws it
                off = person_pan(walk()) - s * ctl.link.state.pan
                good += abs(off) < 28 and abs((x - 0.5) * 66 - off) < 7
            return good / max(1, n), n

        # the people detector only knows upright people: this also proves that it gets upright pictures
        start_walk()
        c.post("/api/goto", json={"pan": person_pan(walk() + 2), "tilt": 0, "speed": 90})
        still()
        check(c.post("/api/track", json={"mode": "person"}).status_code == 200, "person tracking started")
        part, n = follow(9)
        check(n > 30 and part > 0.85, f"on the person {part * 100:.0f}% of the time ({n} samples)")

        c.put("/api/settings", json={"cam_flip": flipped})
        check(ctl.tracker.active, "saving the same setting keeps tracking")
        c.put("/api/settings", json={"cam_flip": not flipped})
        time.sleep(0.5)
        check(not ctl.tracker.active, "changing the mounting stops tracking")
        c.put("/api/settings", json={"cam_flip": flipped})

        # a box drawn around the person
        start_walk()
        c.post("/api/goto", json={"pan": person_pan(walk() + 2), "tilt": 0, "speed": 90})
        pan, _ = still()
        cx, w = 0.5 + (person_pan(walk()) - pan) / 66, 0.12
        box = [cx - w / 2, 0.2, cx + w / 2, 0.85]
        if ceiling:
            box = [1 - box[2], 1 - box[3], 1 - box[0], 1 - box[1]]
        r = c.post("/api/track", json={"mode": "select", "box": box})
        part, n = follow(6)
        check(r.status_code == 200 and n > 20 and part > 0.8, f"drawn box: on the person {part * 100:.0f}% ({n})")


for k in [int(a) for a in sys.argv[1:]] or range(4):
    run(*MOUNTS[k])
print("all passed" if not fails else f"{fails} failed")
sys.exit(1 if fails else 0)
