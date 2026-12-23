# -*- coding: utf-8 -*-
"""
Camera flex (FPC, 6 mm wide, about 90 mm long) - shape of its two moving loops, for micro_ptz_v6.py.

Route (r6): top edge of the sensor module -> groove in the top of the head -> TILT LOOP, free in the air above and behind the head
(width along the tilt axis) -> taped to the back of the yoke, straight down through the yoke disc -> loosely rolled 90 deg turn
-> PAN LOOP (width along the pan axis, U-shaped, round the hub) -> second rolled turn -> down and out of the rear of the column
-> connector on the ISP board. The two turns do not move and are not creased: the strip goes half round a radius of FOLD_R.
Both loops are solved as elastic strips (minimum bending energy, clamped ends, fixed length); contact with the head, the yoke, the hub,
the wall and the two turns is a stiff one-sided spring.

usage: python fpc_path.py      (needs numpy + scipy; writes fpc_path.json, which the FreeCAD script reads)
"""
import json
import os

import numpy as np
from scipy.optimize import minimize

HERE = os.path.dirname(os.path.abspath(__file__))
rad = np.radians
FOLD_R = 0.8                     # radius of the two rolled turns (middle of the strip)
SH = np.pi * FOLD_R / 2 ** 0.5   # they shift the strip by this much along both directions

# tilt loop, y-z plane, origin on the tilt axis
T_START = (-3.2, 5.35)           # just above the module (head frame, tilt 0), heading up
T_ANCHOR = (234.0, 10.73)        # angle, radius of the first taped point on the back of the yoke; tangential, heading down
T_LEN = 27.0
TILTS = list(range(-20, 71, 10)) + [75]
HEAD_R, FIN_R, CRADLE_R, CRADLE_A = 8.7, 9.55, 10.55, 220.0
GROOVE_F, GUIDE_C, GUIDE_R = -2.7, (-5.75, 5.2), 2.3     # groove in the head: front wall; convex guide the flex rolls over
# pan loop, x-y plane, origin on the pan axis
X_F = -1.0                       # middle of the flex behind the column
P_START = (-SH - 3, -3.8)        # after the first turn (yoke frame, pan 0), heading -x
P_END = (X_F - SH - 3, -8.0)     # before the second turn, heading +x
P_LEN = 30.0
P_RANGE = (28.0, 42.0)           # lengths of the pan loop that were checked to work: takes up the tolerance of the flex
P_RI, P_RO = 3.72, 11.2
P_MOVING = (-SH - 3, 3.0, P_START[1] - 2 * FOLD_R - 0.1, -3.5)              # box round the first turn, turns with the yoke
P_FIXED = (X_F - SH - 3, X_F + 3, P_END[1] - 2 * FOLD_R - 0.1, P_END[1] + 0.1)   # box round the second turn
PANS = list(range(-170, 171, 10))


def rot(p, deg):
    c, s = np.cos(rad(deg)), np.sin(rad(deg))
    return np.array([p[0] * c - p[1] * s, p[0] * s + p[1] * c])


class Contact(object):
    """deepest penetration per point and the direction out"""
    def __init__(self, n):
        self.d, self.a, self.b = np.zeros(n), np.zeros(n), np.zeros(n)

    def put(self, d, a, b):
        w = d > self.d
        self.d, self.a, self.b = np.where(w, d, self.d), np.where(w, a, self.a), np.where(w, b, self.b)


def solve(p0, h0, p1, h1, L, k0, contact, mu=4000.0, pen=3e4):
    n = len(k0)
    ds = L / n

    def f(k, full=False):
        th = h0 + np.cumsum(k * ds)
        m = th - k * ds / 2
        x, y = p0[0] + np.cumsum(np.cos(m)) * ds, p0[1] + np.cumsum(np.sin(m)) * ds
        c = Contact(n)
        contact(x, y, c)
        e = x[-1] - p1[0], y[-1] - p1[1], th[-1] - h1
        if full:
            return x, y, max(np.abs(e).max(), 0), c.d.max()
        gx, gy = 2 * mu * ds * c.d * -c.a, 2 * mu * ds * c.d * -c.b
        gx[-1] += 2 * pen * e[0]
        gy[-1] += 2 * pen * e[1]
        cx, cy = np.cumsum(gx[::-1])[::-1], np.cumsum(gy[::-1])[::-1]
        gm = (-np.sin(m) * cx + np.cos(m) * cy) * ds
        g = (np.cumsum(gm[::-1])[::-1] - gm / 2) * ds + 2 * pen * e[2] * ds + 2 * ds * k
        return np.sum(k * k) * ds + mu * ds * np.sum(c.d ** 2) + pen * sum(q * q for q in e), g
    r = minimize(f, k0, jac=True, method="L-BFGS-B", options={"maxiter": 9000, "maxfun": 14000, "ftol": 1e-14, "gtol": 1e-7, "maxcor": 40})
    x, y, err, dp = f(r.x, True)
    return r.x, np.r_[p0[0], x], np.r_[p0[1], y], err, dp


def pack(x, y):
    return [[round(float(a), 4), round(float(b), 4)] for a, b in zip(x, y)]


def tilt_contact(t):
    c, s = np.cos(rad(-t)), np.sin(rad(-t))

    def f(y, z, C):
        n = len(y)
        r = np.hypot(y, z)
        yh, zh = y * c - z * s, y * s + z * c                              # head frame
        R = HEAD_R + 0.15
        inside = r < R
        void = (yh < GROOVE_F) & (yh > GUIDE_C[0]) & (zh > 4.9)
        front = inside & (yh >= GROOVE_F) & (zh > 4.5) & (yh - GROOVE_F < R - r)
        C.put(np.where(inside & ~void & ~front, R - r, 0.0), y / r, z / r)
        C.put(np.where(front, yh - GROOVE_F, 0.0), -c * np.ones(n), s * np.ones(n))
        dy, dz = yh - GUIDE_C[0], zh - GUIDE_C[1]
        dc = np.hypot(dy, dz)
        C.put(np.where(inside & void & (dc < GUIDE_R), np.minimum(GUIDE_R - dc, R - r), 0.0), (dy * c + dz * s) / dc, (-dy * s + dz * c) / dc)
        a = np.degrees(np.arctan2(z, y)) % 360
        ah = (a - t) % 360
        C.put(np.where((ah > 170) & (ah < 300) & (r < FIN_R + 0.1), FIN_R + 0.1 - r, 0.0), y / r, z / r)
        C.put(np.where((a > CRADLE_A) & (a < 300) & (r < CRADLE_R + 0.17) & (np.arange(n) < n - 1), CRADLE_R + 0.17 - r, 0.0), y / r, z / r)
    return f


def tilt_loop(length=T_LEN, n=90):
    out, rmin = {}, {}
    b, r = T_ANCHOR
    p1, h1 = (r * np.cos(rad(b)), r * np.sin(rad(b))), rad(b + 90)
    prev = max(TILTS)
    k = np.full(n, (h1 - rad(90 + prev)) / length)
    for t in sorted(TILTS, reverse=True):                                  # follow one branch from the slack end
        k = k + rad(prev - t) / length
        k, y, z, err, dp = solve(rot(T_START, t), rad(90 + t), p1, h1, length, k, tilt_contact(t))
        assert err < 5e-3 and dp < 0.08, ("tilt loop", length, t, err, dp)
        out[t], rmin[t], prev = pack(y, z), 1 / np.abs(k).max(), t
    return out, rmin


def pan_contact(p):
    def f(x, y, C):
        n = len(x)
        r = np.hypot(x, y)
        C.put(P_RI - r, x / r, y / r)
        C.put(r - P_RO, -x / r, -y / r)
        i = np.arange(n)
        for b, ang, ok in ((P_MOVING, p, i > 4), (P_FIXED, 0.0, i < n - 5)):
            c, s = np.cos(rad(-ang)), np.sin(rad(-ang))
            u, v = x * c - y * s, x * s + y * c
            q = np.stack([u - b[0], b[1] - u, v - b[2], b[3] - v])
            j, d = q.argmin(0), q.min(0)
            nu, nv = np.choose(j, [-1, 1, 0, 0]), np.choose(j, [0, 0, -1, 1])
            C.put(np.where(ok, d, 0.0), nu * c + nv * s, -nu * s + nv * c)
    return f


def pan_loop(length=P_LEN, n=90):
    a, b = 6.0, 10.9                                                       # first guess: along the hub, U-turn, back along the wall
    R = (b - a) / 2
    s0, e0 = np.degrees(np.arctan2(P_START[1], P_START[0])) % 360, np.degrees(np.arctan2(P_END[1], P_END[0])) % 360
    phi = (a * rad(s0) + b * rad(e0) + np.pi * R - length) / (a + b)
    la = a * (rad(s0) - phi)
    s = (np.arange(n) + 0.5) * length / n
    first = np.where(s < la, -1 / a, np.where(s < la + np.pi * R, 1 / R, 1 / b))
    out, rmin = {}, {}

    def one(p, k):
        k, x, y, err, dp = solve(rot(P_START, p), rad(180 + p), P_END, 2 * np.pi, length, k, pan_contact(p))
        assert err < 5e-3 and dp < 0.08, ("pan loop", length, p, err, dp)
        out[p], rmin[p] = pack(x, y), 1 / np.abs(k).max()
        return k
    k00 = one(0, first)
    for sg in (1, -1):
        k = k00
        for p in range(10, 171, 10):
            k = one(sg * p, k - sg * rad(10) / length)
    return out, rmin


if __name__ == "__main__":
    tl, tr = tilt_loop()
    pl, pr = pan_loop()
    for lim in P_RANGE:
        q, qr = pan_loop(lim)
        print("pan loop  %.1f mm: smallest bend radius %.2f mm" % (lim, min(qr.values())))
    print("tilt loop %.1f mm: smallest bend radius %.2f mm" % (T_LEN, min(tr.values())), {t: round(r, 2) for t, r in sorted(tr.items())})
    print("  reaches y %.1f, %.1f above the tilt axis" % (min(q[0] for c in tl.values() for q in c), max(q[1] for c in tl.values() for q in c)))
    print("pan loop  %.1f mm: smallest bend radius %.2f mm" % (P_LEN, min(pr.values())), {t: round(r, 2) for t, r in sorted(pr.items())})
    with open(os.path.join(HERE, "fpc_path.json"), "w", newline="\n") as f:
        json.dump({"tilt_len": T_LEN, "pan_len": P_LEN, "pan_range": P_RANGE, "tilt_rmin": round(min(tr.values()), 2), "pan_rmin": round(min(pr.values()), 2),
                   "fold_r": FOLD_R, "x_f": X_F, "anchor": T_ANCHOR,
                   "tilt": {str(t): tl[t] for t in TILTS}, "pan": {str(p): pl[p] for p in PANS}}, f, separators=(",", ":"))
