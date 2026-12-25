"""Tracking test against the simulator: the person in the simulated room walks between pan -35 and +55 deg
(period 40 s, up to 7 deg/s). The camera must find them and keep them in the picture.
Run from software/pi:  python tests/test_tracking.py"""
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from microptz.camera import SimCamera          # noqa: E402
from microptz.link import Link                 # noqa: E402
from microptz.simdev import SimDevice          # noqa: E402
from microptz.tracker import Tracker           # noqa: E402

HFOV, VFOV = 66.0, 40.2
VERBOSE = "-v" in sys.argv


def person_pan(t):                              # same walk as SimCamera._render (centre of the figure)
    return 10 + 45 * math.sin(2 * math.pi * t / 40.0) + 3


def setup(start_pan):
    dev = SimDevice(pan=start_pan)
    link = Link(open_port=lambda: dev)
    link.start()
    cam = SimCamera(dev, HFOV, VFOV)
    settings = {"track_speed": 20.0, "track_lost_wait": 8.0}
    tr = Tracker(link, cam, HFOV, VFOV, settings, {"pan": [-170, 170], "tilt": [-20, 75]}, latency=0.0)
    t0 = time.monotonic()
    while not link.connected and time.monotonic() - t0 < 5:
        time.sleep(0.05)
    time.sleep(1.0)                               # a little state history
    return dev, link, cam, tr


def run(tr, dev, secs, label):
    errs, states, fps = [], {}, []
    acquired = None
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        time.sleep(0.25)
        st = tr.status
        states[st["state"]] = states.get(st["state"], 0) + 1
        if st["state"] == "tracking" and acquired is None:
            acquired = time.monotonic() - t0
        if acquired is not None:
            errs.append(person_pan(time.time()) - dev.pan)
        if VERBOSE and int((time.monotonic() - t0) * 4) % 8 == 0:
            exp = 0.5 + (person_pan(time.time()) - dev.pan) / HFOV
            print(f"   t={time.monotonic() - t0:5.1f} cam {dev.pan:6.1f} person {person_pan(time.time()):6.1f} "
                  f"expected x {exp:5.2f} box {st['box']} {st['state']} score {st['score']}")
        if acquired is not None:
            fps.append(st["fps"])
    in_view = sum(abs(e) < HFOV / 2 - 4 for e in errs) / max(1, len(errs))
    mean = sum(abs(e) for e in errs) / max(1, len(errs))
    worst = max((abs(e) for e in errs), default=float("nan"))
    print(f"[{label}] acquired after {acquired if acquired is None else round(acquired, 1)} s; "
          f"pan error mean {mean:.1f} / max {worst:.1f} deg; person in view {in_view * 100:.0f}% of the time; "
          f"states {states}; analysis {sum(fps) / max(1, len(fps)):.1f} fps")
    return acquired, in_view, worst


fails = 0

# 1. motion: start looking at the sofa while the person walks through the picture
dev, link, cam, tr = setup(person_pan(time.time() + 2) - 15)       # person walks inside the picture
tr.set_mode("motion")
acq, in_view, worst = run(tr, dev, 40, "motion")
if acq is None or acq > 8 or in_view < 0.9:
    print("  FAIL motion tracking")
    fails += 1

# 2. select: the user draws a box around the person
tr.set_mode("off")
time.sleep(0.5)
link.goto(person_pan(time.time() + 3), 0.0, 40.0)                    # person in front
time.sleep(3.5)
x_c = 0.5 + (person_pan(time.time()) - dev.pan) / HFOV
tr.set_mode("select", [x_c - 0.05, 0.25, x_c + 0.05, 0.75])
acq, in_view, worst = run(tr, dev, 30, "select")
if acq is None or in_view < 0.9:
    print("  FAIL select tracking")
    fails += 1

# 2b. select in front of the bookshelf with a loose box drawn half a second late (like a real user)
tr.set_mode("off")
time.sleep(0.5)
while not (44 < person_pan(time.time() + 3) < 52 and math.cos(2 * math.pi * (time.time() + 3) / 40.0) > 0):
    time.sleep(0.2)                               # wait until the person walks along the shelf (40..66 deg)
link.goto(person_pan(time.time() + 3) + 5, 0.0, 60.0)
time.sleep(3.0)
x_c = 0.5 + (person_pan(time.time()) - dev.pan) / HFOV
time.sleep(0.5)
tr.set_mode("select", [x_c - 0.065, 0.12, x_c + 0.065, 0.88])
acq, in_view, worst = run(tr, dev, 30, "select/shelf")
if acq is None or in_view < 0.9:
    print("  FAIL select tracking in front of the shelf")
    fails += 1

# 3. the other detectors must run without errors (the cartoon person is not expected to be detected)
for m in ("face", "person"):
    tr.set_mode(m)
    time.sleep(4)
    st = tr.status
    print(f"[{m}] state {st['state']}, {st['fps']} fps")
    if st["state"] == "error":
        print(f"  FAIL {m} crashed")
        fails += 1

# 4. manual off
tr.set_mode("off")
time.sleep(0.5)
if tr.status["state"] != "off":
    print("  FAIL off")
    fails += 1
link.close()
cam.close()
print("tracking tests:", "OK" if not fails else f"{fails} FAILED")
sys.exit(1 if fails else 0)
