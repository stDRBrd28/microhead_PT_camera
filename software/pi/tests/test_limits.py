"""Range of motion test against the simulator (about 20 s): tilt -20..75, upright and hanging from a ceiling.
Run from software/pi:  python tests/test_limits.py"""
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fastapi.testclient import TestClient                     # noqa: E402

from microptz.app import build                                # noqa: E402
from microptz.link import DeviceError                         # noqa: E402
from microptz.support import click_to_angles, load_config, wrap_pan  # noqa: E402

fails = 0


def check(cond, what):
    global fails
    print(("  ok    " if cond else "  FAIL  ") + what)
    if not cond:
        fails += 1


def near(a, b, tol=0.6):
    return abs(a - b) < tol


app = build(load_config(None), True, Path(tempfile.mkdtemp()))
ctl = app.state.ctl

with TestClient(app) as c:
    def wait_still():
        time.sleep(0.3)
        t0 = time.monotonic()
        while ctl.link.state.mode in ("move", "vel") and time.monotonic() - t0 < 15:
            time.sleep(0.05)
        return ctl.link.state

    def goto(pan, tilt):
        r = c.post("/api/goto", json={"pan": pan, "tilt": tilt, "speed": 60})
        return r, wait_still()

    time.sleep(1.0)
    print("geometry")
    check(wrap_pan(195, -170, 170) == -165 and wrap_pan(175, -170, 170) == 175 and wrap_pan(20, -170, 170) == 20,
          "pan is wrapped only if that puts it in range")
    p, t = click_to_angles(0.5, 0.0, 30, 75, 66, 40.2)          # top edge: 95 deg = 5 deg past straight up
    check(near(abs(p - 30), 180) and near(t, 84.9), f"a point past straight up is on the other side ({p:.1f}, {t:.1f})")

    print("upright")
    check(c.get("/api/info").json()["limits"] == {"pan": [-170, 170], "tilt": [-20, 75]}, "limits from the device")
    r, st = goto(0, 90)
    check(r.status_code == 200 and near(st.tilt, 75), f"tilt 90 stops at {st.tilt}")
    r = c.post("/api/center", json={"x": 0.5, "y": 0.02})
    st = wait_still()
    check(r.status_code == 200 and -170 <= st.pan <= 170 and near(st.tilt, 75), f"click past straight up: {r.json()}")
    r, st = goto(0, -30)
    check(r.status_code == 200 and near(st.tilt, -20), f"tilt -30 stops at {st.tilt}")

    print("hanging from a ceiling (up and down, left and right are swapped)")
    c.put("/api/settings", json={"invert": True})
    check(c.get("/api/info").json()["limits"] == {"pan": [-170, 170], "tilt": [-75, 20]}, "limits are mirrored")
    r, st = goto(30, -75)
    check(r.status_code == 200 and near(st.tilt, 75) and near(st.pan, -30), f"looking down: device {st.pan}, {st.tilt}")
    r, st = goto(0, 60)
    check(r.status_code == 200 and near(st.tilt, -20), f"looking up stops at device tilt {st.tilt}")
    c.post("/api/privacy", json={"enabled": True})
    wait_still()
    r = c.post("/api/privacy", json={"enabled": False})
    st = wait_still()
    check(r.status_code == 200 and near(st.tilt, -20), f"back from privacy mode at the end of the range ({st.tilt})")

    print("privacy mode returns even if the measured pose read just outside the range")
    c.put("/api/settings", json={"invert": False})
    c.post("/api/privacy", json={"enabled": True})
    st = wait_still()
    check(near(st.tilt, -20), f"privacy tilt {st.tilt}")
    ctl._privacy_return = (0.0, 75.2)
    r = c.post("/api/privacy", json={"enabled": False})
    st = wait_still()
    check(r.status_code == 200 and near(st.tilt, 75), f"returned to {st.tilt}")

    print("the device refuses a wider range")
    try:
        ctl.link.cfg_set("tmax", 90)
        refused = False
    except DeviceError:
        refused = True
    check(refused and ctl.link.cfg_get("tmax") == 75, "CFG tmax 90 refused, still 75")

print("all passed" if not fails else f"{fails} failed")
sys.exit(1 if fails else 0)
