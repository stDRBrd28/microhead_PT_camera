# -*- coding: utf-8 -*-
"""
Camera flex (FPC, 6 mm wide, about 90 mm long) - shape of its two moving loops, for micro_ptz_v6.py.

The flex can only bend about the direction of its own width, so it turns corners by flat 45 deg folds:
  bottom edge of the sensor module -> hairpin, up behind the module -> fold to the left -> fold down -> TILT LOOP (width along the tilt axis) -> through the yoke disc -> fold under the disc
  -> down beside the hub -> fold -> PAN LOOP (width along the pan axis, U-shaped, round the hub) -> fold at the rear wall
  -> down -> out of the rear of the column -> connector on the ISP board, which stands right behind the column.
Both loops are solved as elastic strips (minimum bending energy, clamped ends, fixed length); the pan loop also stays
between the hub and the chamber wall.

usage: python fpc_path.py      (needs numpy + scipy; writes fpc_path.json, which the FreeCAD script reads)
"""
import json
import os

import numpy as np
from scipy.optimize import minimize

HERE = os.path.dirname(os.path.abspath(__file__))
# tilt loop, y-z plane, origin on the tilt axis
T_START = (-3.72, -3.2)         # below the second fold behind the sensor (head frame, tilt 0), heading down
T_END = (2.5, -12.75)            # entry of the yoke disc, heading down
T_LEN = 14.2
TILTS = list(range(-20, 91, 10))
# pan loop, x-y plane, origin on the pan axis
P_START = (-3.20, -4.0)          # after the fold beside the hub (yoke frame, pan 0), heading -y
P_END = (2.0, -10.75)            # before the fold at the rear wall, heading -x
P_LEN = 29.7
P_RANGE = (24.0, 38.0)           # lengths of the pan loop that were checked to work: takes up the tolerance of the flex
P_RI, P_RO = 3.75, 11.22
PANS = list(range(-170, 171, 10))


def rot(p, deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([p[0] * c - p[1] * s, p[0] * s + p[1] * c])


def solve(p0, h0, p1, h1, L, k0, rlim=None):
    n = len(k0)
    ds = L / n
    D = ds * (np.tril(np.ones((n, n)), -1) + 0.5 * np.eye(n))

    def fw(k):
        th = h0 + np.concatenate([[0], np.cumsum(k * ds)])
        m = (th[1:] + th[:-1]) / 2
        c, s = np.cos(m) * ds, np.sin(m) * ds
        return th, p0[0] + np.cumsum(c), p0[1] + np.cumsum(s), c, s

    def dxy(c, s):
        return np.cumsum(-s[:, None] * D, axis=0), np.cumsum(c[:, None] * D, axis=0)

    def eq(k):
        th, x, y, c, s = fw(k)
        return np.array([x[-1] - p1[0], y[-1] - p1[1], th[-1] - h1])

    def jeq(k):
        th, x, y, c, s = fw(k)
        dx, dy = dxy(c, s)
        return np.vstack([dx[-1], dy[-1], ds * np.ones(n)])

    cons = [{"type": "eq", "fun": eq, "jac": jeq}]
    if rlim:
        def ine(k):
            th, x, y, c, s = fw(k)
            r = np.hypot(x, y)
            return np.concatenate([r - rlim[0], rlim[1] - r])

        def jin(k):
            th, x, y, c, s = fw(k)
            dx, dy = dxy(c, s)
            d = (x[:, None] * dx + y[:, None] * dy) / np.hypot(x, y)[:, None]
            return np.vstack([d, -d])
        cons.append({"type": "ineq", "fun": ine, "jac": jin})
    r = minimize(lambda k: np.sum(k * k) * ds, k0, jac=lambda k: 2 * ds * k, method="SLSQP", constraints=cons,
                 options={"maxiter": 500, "ftol": 1e-8})
    th, x, y, c, s = fw(r.x)
    err = np.abs(eq(r.x)).max()
    if rlim:
        err = max(err, -ine(r.x).min())
    return r.x, np.concatenate([[p0[0]], x]), np.concatenate([[p0[1]], y]), err


def pack(x, y):
    return [[round(float(a), 4), round(float(b), 4)] for a, b in zip(x, y)]


def tilt_loop(length=T_LEN, n=40):
    out, rad, k = {}, {}, None
    order = [90] + [t for t in reversed(TILTS) if t < 90]          # follow one branch from the unambiguous end
    for t in order:
        h0, h1 = np.radians(270 + t), np.radians(270)
        if k is None:
            k = np.full(n, (h1 - h0) / length)
        k, y, z, err = solve(rot(T_START, t), h0, T_END, h1, length, k)
        assert err < 1e-3, ("tilt loop", t, err)
        out[t], rad[t] = pack(y, z), 1 / np.abs(k).max()
    return out, rad


def pan_loop(length=P_LEN, n=64):
    a, b, R = 3.7, 11.1, 3.7
    phi1 = (length - np.pi * R + b * np.pi / 2) / (a + b)
    s = (np.arange(n) + 0.5) * length / n
    first = np.where(s < a * phi1, 1 / a, np.where(s < a * phi1 + np.pi * R, -1 / R, -1 / b))
    out, rad = {}, {}

    def one(p, k):
        k, x, y, err = solve(rot(P_START, p), 1.5 * np.pi + np.radians(p), P_END, np.pi, length, k, (P_RI, P_RO))
        assert err < 1e-3, ("pan loop", p, err)
        out[p], rad[p] = pack(x, y), 1 / np.abs(k[4:-4]).max()       # the clamped ends do not move
        return k
    k00 = one(0, first)
    for sg in (1, -1):
        k = k00
        for p in range(10, 171, 10):
            k = one(sg * p, k)
    return out, rad


if __name__ == "__main__":
    tl, tr = tilt_loop()
    pl, pr = pan_loop()
    for lim in P_RANGE:
        q, qr = pan_loop(lim)
        print("pan loop  %.1f mm: smallest bend radius %.2f mm" % (lim, min(qr.values())))
    print("tilt loop %.1f mm: smallest bend radius %.2f mm" % (T_LEN, min(tr.values())), {t: round(r, 2) for t, r in sorted(tr.items())})
    print("pan loop  %.1f mm: smallest bend radius %.2f mm" % (P_LEN, min(pr.values())), {t: round(r, 2) for t, r in sorted(pr.items())})
    with open(os.path.join(HERE, "fpc_path.json"), "w", newline="\n") as f:
        json.dump({"tilt_len": T_LEN, "pan_len": P_LEN, "pan_range": P_RANGE, "tilt_rmin": round(min(tr.values()), 2), "pan_rmin": round(min(pr.values()), 2),
                   "tilt": {str(t): tl[t] for t in TILTS}, "pan": {str(p): pl[p] for p in PANS}}, f, separators=(",", ":"))
