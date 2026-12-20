"""Routes the microPTZ HAT board (run with KiCad's python, after gen_kicad.py).

    "C:/Program Files/KiCad/10.0/bin/python.exe" route_hat.py [--no-autoroute]

Steps (all reproducible from hat_design.py + this file):
  1. hand routes (ROUTES below): USB pairs, power, motor outputs, the J3 fan-out, crystal, U2 locals
  2. plane fan-out: every GND / +5V SMD pad that is not already tied to a via gets one (collision-checked)
  3. Freerouting (installed 1.8.0, local; nothing leaves this PC) routes the remaining low-speed signals
     on F/B only (the inner layers stay solid planes); its session is imported back
  4. zones refilled, board saved

Coordinates are the HAT frame (u, v) used everywhere else: KiCad x = u + 100, y = 100 - v.
"""
import hashlib
import math
import random
import os
import re
import shutil
import subprocess
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hat_design as D
import kisexpr

HERE = os.path.dirname(os.path.abspath(__file__))
PCB = os.path.join(HERE, "microptz_hat.kicad_pcb")
FREEROUTING = os.path.join(os.environ.get("LOCALAPPDATA", ""), "freerouting", "freerouting.exe")
WORK = os.path.join(HERE, "out", "route")
# the Freerouting result in use, kept in git: reused as long as the router's input (the DSN) is unchanged,
# so regenerating gives the same board; `route_hat.py --reroute` runs Freerouting again
SESSION = os.path.join(HERE, "route_session")

CLR = 0.15            # copper clearance (board minimum)
EDGE = 0.3            # copper to board edge
HOLE2HOLE = 0.25
BOARD_U, BOARD_V = 65.0, 30.0


def mm(x):
    return pcbnew.FromMM(x)


def P(u, v):
    return pcbnew.VECTOR2I(mm(u + 100.0), mm(100.0 - v))


def UV(p):
    return (pcbnew.ToMM(p.x) - 100.0, 100.0 - pcbnew.ToMM(p.y))


# ------------------------------------------------------------------------------------------------
# hand routes: (net, layer, width, [(u, v), ...]);  vias: (net, (u, v), diameter, drill)
# ------------------------------------------------------------------------------------------------
W_USB = 0.15
ROUTES = []
VIAS = []


def T(net, layer, w, pts):
    ROUTES.append((net, layer, w, pts))


def V(net, uv, d=0.5, drill=0.3):
    VIAS.append((net, uv, d, drill))


# a route's point list may hold ("arc", (u, v)) between two points: an arc from the point before it,
# through (u, v), to the point after it (KiCad PCB_ARC)
def segments(pts):
    """('line', a, b) / ('arc', a, mid, b) pieces of a route"""
    out, k = [], 0
    while k < len(pts) - 1:
        if pts[k + 1][0] == "arc":
            out.append(("arc", pts[k], pts[k + 1][1], pts[k + 2]))
            k += 2
        else:
            out.append(("line", pts[k], pts[k + 1]))
            k += 1
    return out


def arc_points(a, m, b, n=8):
    """n+1 points along the arc a -> m -> b"""
    ax, ay = a; bx, by = b; mx, my = m
    dd = 2 * (ax * (my - by) + mx * (by - ay) + bx * (ay - my))
    cx = ((ax * ax + ay * ay) * (my - by) + (mx * mx + my * my) * (by - ay) + (bx * bx + by * by) * (ay - my)) / dd
    cy = ((ax * ax + ay * ay) * (bx - mx) + (mx * mx + my * my) * (ax - bx) + (bx * bx + by * by) * (mx - ax)) / dd
    rr = math.hypot(ax - cx, ay - cy)
    ta, tm, tb = (math.atan2(y - cy, x - cx) for x, y in (a, m, b))
    sweep = (tb - ta) % (2 * math.pi)
    if (tm - ta) % (2 * math.pi) > sweep:      # m is not on the ccw way from a to b: go cw
        sweep -= 2 * math.pi
    return [(cx + rr * math.cos(ta + sweep * k / n), cy + rr * math.sin(ta + sweep * k / n)) for k in range(n + 1)], rr * abs(sweep)


def seg_length(sg):
    return math.dist(sg[1], sg[2]) if sg[0] == "line" else arc_points(sg[1], sg[2], sg[3])[1]


def net_length(net):
    return sum(seg_length(sg) for n, _, _, pts in ROUTES if n == net for sg in segments(pts))


R_BEND = 0.15    # radius of the bends where a tuning bump leaves and rejoins the line


def tune(net, partner, seg, perp, spans):
    """Skew tuning: make `net` as long as `partner` (both fully hand-routed, same via count) with round
    bumps on one straight segment of `net`: a quarter bend (R_BEND) off the line, a straight leg, a
    half circle over the top (radius R), a leg back and a quarter bend onto the line.
    seg = (a, b): the segment as written in the route; perp: unit vector the bumps point to (away from
    the partner); spans: [(s0, s1)] distances from a along the segment where the bumps may sit.
    A bump of width 2(r + R) and height h adds 2h - (4 - pi)(r + R), so h is solved for the length still
    missing. If that leaves no leg (a small correction), R shrinks and the bump is centred in its span."""
    extra = net_length(partner) - net_length(net)
    assert extra > 0, (net, extra)
    e = extra / len(spans)
    a, b = seg
    L = math.dist(a, b)
    d = ((b[0] - a[0]) / L, (b[1] - a[1]) / L)
    at = lambda s, o: (round(a[0] + d[0] * s + perp[0] * o, 4), round(a[1] + d[1] * s + perp[1] * o, 4))
    rb, c45 = R_BEND, math.sqrt(0.5)
    mid, hs = [], []
    for s0, s1 in spans:
        R = min((s1 - s0) / 2 - rb, e / (math.pi - 2) - rb)      # legs >= 0
        assert R >= 0.1, (net, "bump too small", e)
        h = (e + (4 - math.pi) * (rb + R)) / 2
        c = (s0 + s1) / 2
        u0, u1 = c - R - rb, c + R + rb                           # where the bump leaves / rejoins
        mid += [at(u0, 0), ("arc", at(u0 + rb * c45, rb - rb * c45)), at(u0 + rb, rb),
                at(u0 + rb, h - R), ("arc", at(c, h)), at(u1 - rb, h - R),
                at(u1 - rb, rb), ("arc", at(u1 - rb * c45, rb - rb * c45)), at(u1, 0)]
        hs.append(h)
    for i, (n, layer, w, pts) in enumerate(ROUTES):
        if n != net:
            continue
        for j in range(len(pts) - 1):
            if pts[j] == a and pts[j + 1] == b:
                new = pts[:j + 1] + mid + pts[j + 1:]
                # drop zero-length legs (a bump with no straight leg)
                out = []
                for q in new:
                    if out and q[0] != "arc" and out[-1][0] != "arc" and math.dist(q, out[-1]) < 1e-6:
                        continue
                    out.append(q)
                ROUTES[i] = (n, layer, w, out)
                return hs
    raise ValueError("segment not found: %s %s" % (net, seg))


# ---- USB upstream: Pi test pads PP22/PP23 (pogos on B) -> B -> vias -> L1 (CMC) -> U2 pins 15/14
# the pair runs on B (under the LAN pair on F), D+ outside; pogos are 2.13 mm apart so D+ is ~2 mm longer
T("PI_D-", "B", W_USB, [(24.68, 1.92), (25.6, 2.84), (25.6, 7.1), (26.97, 8.47), (28.3, 8.47)])
T("PI_D+", "B", W_USB, [(22.55, 1.92), (23.6, 2.97), (24.71, 2.97), (25.27, 3.53), (25.27, 7.236),
                        (27.364, 9.33), (28.3, 9.33)])
V("PI_D-", (28.3, 8.47))
V("PI_D+", (28.3, 9.33))
T("PI_D-", "F", W_USB, [(28.3, 8.47), (27.44, 8.47)])
T("PI_D+", "F", W_USB, [(28.3, 9.33), (27.44, 9.33)])
T("HUB_D-", "F", W_USB, [(25.77, 8.47), (25.15, 8.47), (24.97, 8.65), (24.44, 8.65)])
T("HUB_D+", "F", W_USB, [(25.77, 9.33), (25.15, 9.33), (24.97, 9.15), (24.44, 9.15)])

# ---- USB port 1 -> U4 (ESD, flow-through) -> J4 (LAN adapter)
T("LAN_D+", "F", W_USB, [(23.75, 7.46), (23.75, 6.75), (23.9, 6.6), (27.4, 6.6), (29.15, 8.35), (29.46, 8.35)])
T("LAN_D-", "F", W_USB, [(23.25, 7.46), (23.25, 6.6), (23.58, 6.27), (28.0, 6.27), (28.18, 6.45), (29.46, 6.45)])
# flow-through under U4 (ST's layout for USBLC6): pins 4->3 and 6->1 face each other across the body
T("LAN_D+", "F", W_USB, [(29.46, 8.35), (31.74, 8.35)])
T("LAN_D-", "F", W_USB, [(29.46, 6.45), (31.74, 6.45)])
T("LAN_D+", "F", W_USB, [(31.74, 8.35), (32.45, 8.35), (32.75, 8.05), (32.75, 3.92)])
T("LAN_D-", "F", W_USB, [(31.74, 6.45), (32.1, 5.9), (32.1, 3.92)])

# ---- USB port 3 -> J2 (camera): down, west under Y1, north to J2 (J2 pin 2 = D+, pin 3 = D-)
T("CAM_D+", "F", W_USB, [(21.75, 7.46), (21.75, 6.75), (21.62, 6.62), (15.135, 6.62), (14.335, 7.42),
                         (14.335, 22.9), (14.0, 23.235), (14.0, 24.28)])
T("CAM_D-", "F", W_USB, [(21.25, 7.46), (21.25, 7.1), (21.1, 6.95), (15.272, 6.95), (14.665, 7.557),
                         (14.665, 22.9), (15.0, 23.235), (15.0, 24.28)])

# ---- skew tuning (intra-pair length match): the bumps go on the short line, away from its partner,
#      close to where the mismatch comes from
TUNED = [
    # PI: the pogos sit 2.13 mm apart side by side, so D+ is longer: bumps on D- right after the pogo
    ("PI_D-", "PI_D+", ((25.6, 2.84), (25.6, 7.1)), (1, 0), [(0.9, 1.9), (2.9, 3.9)]),
    # LAN: U4's pins 1/3 are 1.9 mm apart, so D+ is longer between U4 and J4: bumps on D- below the pair
    ("LAN_D-", "LAN_D+", ((23.58, 6.27), (28.0, 6.27)), (0, -1), [(1.17, 2.17), (3.47, 4.27)]),
    # CAM: D+ turns on the outside of both corners: bumps on D- on its straight north run
    ("CAM_D-", "CAM_D+", ((14.665, 7.557), (14.665, 22.9)), (1, 0), [(3.9, 4.7), (5.4, 6.2)]),
]
for _net, _partner, _seg, _perp, _spans in TUNED:
    tune(_net, _partner, _seg, _perp, _spans)

# ---- U2 locals: crystal, supplies, reset
T("XI", "F", 0.15, [(20.56, 9.15), (19.9, 9.15), (19.85, 9.1), (16.3, 9.1), (16.3, 8.25)])
T("XO", "F", 0.15, [(20.56, 9.65), (19.9, 9.65), (19.6, 9.95), (18.5, 9.95)])
T("+5V", "F", 0.25, [(23.75, 11.34), (23.75, 11.9), (24.3, 12.45), (24.3, 12.62)])
T("VDD33_HUB", "F", 0.25, [(23.25, 11.34), (23.25, 11.9), (23.2, 11.95), (23.2, 12.62), (21.8, 12.62)])
T("VDD33_HUB", "F", 0.25, [(21.8, 12.88), (21.8, 13.2), (21.42, 13.58), (20.9, 13.58), (20.47, 14.01), (20.3, 14.01)])
T("HUB_RST#", "F", 0.15, [(24.44, 9.65), (24.95, 9.65), (25.2, 9.9), (25.9, 10.6)])

# ---- power input: USB-C VBUS (both contacts) -> F1 -> +5V (F1/C1/D1 cluster, 3 vias to the In2 plane)
T("VBUS_IN", "F", 0.6, [(9.78, 5.53), (9.78, 6.75), (8.43, 8.1), (7.6, 8.1)])
T("VBUS_IN", "F", 0.6, [(12.82, 5.53), (12.82, 6.75)])
T("VBUS_IN", "B", 0.6, [(12.82, 6.75), (9.78, 6.75)])
V("VBUS_IN", (12.82, 6.75), 0.6)
V("VBUS_IN", (9.78, 6.75), 0.6)
T("+5V", "F", 0.8, [(7.6, 10.9), (9.8, 10.9)])
T("+5V", "F", 0.8, [(7.6, 10.9), (7.6, 12.85)])
T("+5V", "F", 0.5, [(8.9, 10.9), (8.9, 11.9)])
T("+5V", "F", 0.5, [(9.7, 10.9), (9.7, 11.9)])
V("+5V", (8.9, 11.9), 0.6)
V("+5V", (9.7, 11.9), 0.6)

# ---- camera VBUS: U5 (switch) -> C6 -> J2 pin 1
T("VBUS_CAM", "F", 0.4, [(6.85, 17.96), (6.85, 16.85), (10.45, 16.85)])
T("VBUS_CAM", "F", 0.4, [(10.45, 16.67), (11.3, 16.67), (12.9, 18.27), (12.9, 22.9), (13.0, 23.0), (13.0, 24.28)])

# ---- LAN VBUS: J4 pin 1 is west of the data pair, U6 east of it: hop under the pair on B
T("VBUS_LAN", "F", 0.4, [(31.45, 3.92), (31.45, 4.65), (31.0, 5.1)])
V("VBUS_LAN", (31.0, 5.1), 0.6)
T("VBUS_LAN", "B", 0.5, [(31.0, 5.1), (34.6, 5.05)])
V("VBUS_LAN", (34.6, 5.05), 0.6)
T("VBUS_LAN", "F", 0.4, [(34.6, 5.05), (34.05, 5.75), (34.05, 6.26)])
T("VBUS_LAN", "B", 0.5, [(34.6, 5.05), (37.0, 5.05), (39.3, 7.35), (39.3, 7.83)])
V("VBUS_LAN", (39.3, 7.83), 0.6)
T("VBUS_LAN", "F", 0.4, [(39.3, 7.83), (38.5, 7.83)])

# ---- RP2040-Zero 5V through D2: H2's screw head / spacer block the direct way, so on B under the module
T("+5V_RP", "F", 0.5, [(61.0, 6.55), (60.1, 6.55)])
V("+5V_RP", (60.1, 6.55), 0.6)
T("+5V_RP", "B", 0.5, [(60.1, 6.55), (58.6, 5.05), (58.6, 2.4), (59.6, 1.0)])
V("+5V_RP", (59.6, 1.0), 0.6)
T("+5V_RP", "F", 0.5, [(59.6, 1.0), (58.3, 1.29)])

# ---- U3 bottom row: VM line FB1 -> C10 -> C11 -> C13 -> pin 12; VCP/VINT caps straight below their pins;
#      AIN1/AIN2 straight east to U1; BIN1/BIN2 drop to B right away (they would cross the supply pins)
T("VM", "F", 0.4, [(30.59, 11.3), (31.19, 10.7), (35.43, 10.7), (35.43, 12.0)])
T("VM", "F", 0.4, [(32.3, 10.7), (32.3, 11.42)])          # C10 sits just above the VM run
T("VM", "F", 0.3, [(35.43, 12.0), (35.43, 12.4), (35.18, 12.65), (35.18, 13.64)])
T("VCP", "F", 0.2, [(34.53, 13.64), (34.53, 12.4), (34.47, 12.34), (34.47, 12.0)])
T("VINT", "F", 0.2, [(36.47, 13.64), (36.47, 12.08)])
T("AIN2", "F", 0.15, [(37.12, 13.64), (37.12, 12.3), (37.5, 11.92), (39.4, 11.92), (39.87, 11.45), (40.7, 11.45)])
T("AIN1", "F", 0.15, [(37.78, 13.64), (39.6, 13.64), (39.95, 13.99), (40.7, 13.99)])
T("BIN1", "F", 0.15, [(33.22, 13.64), (33.22, 12.52), (32.95, 12.25)])
T("BIN2", "F", 0.15, [(33.88, 13.64), (33.88, 12.3), (33.6, 12.02), (33.6, 11.55)])
V("BIN1", (32.95, 12.25))
V("BIN2", (33.6, 11.55))

# ---- motor outputs: U3 top row -> north, nested west-runs, north into J3 pins 1-4
#      (J3 order TILT+/TILT-/PAN-/PAN+ is chosen so that nothing crosses)
W_M = 0.3
T("M_TILT+", "F", W_M, [(33.88, 19.36), (33.88, 20.6), (33.58, 20.9), (24.25, 20.9), (23.25, 21.9), (23.25, 29.05)])
T("M_TILT-", "F", W_M, [(35.18, 19.36), (35.18, 21.2), (34.88, 21.5), (24.75, 21.5), (23.75, 22.5), (23.75, 29.05)])
T("M_PAN-", "F", W_M, [(35.82, 19.36), (35.82, 21.8), (35.52, 22.1), (25.25, 22.1), (24.25, 23.1), (24.25, 29.05)])
T("M_PAN+", "F", W_M, [(37.12, 19.36), (37.12, 22.4), (36.82, 22.7), (25.75, 22.7), (24.75, 23.7), (24.75, 29.05)])
# J3 pin 5 GND runs with the bundle (return path next to the motor lines), via at its end
T("GND", "F", W_M, [(25.25, 29.05), (25.25, 24.3), (26.25, 23.3), (27.0, 23.3)])
V("GND", (27.0, 23.3))
# ISEN pins sit between the output pins: via down to B, sense resistors R15/R16 west of U3
T("ISEN_B", "F", W_M, [(34.53, 19.36), (34.53, 20.9)])
T("ISEN_A", "F", W_M, [(36.47, 19.36), (36.47, 20.9)])
V("ISEN_B", (34.53, 20.9))
V("ISEN_A", (36.47, 20.9))
T("ISEN_A", "B", 0.4, [(36.47, 20.9), (35.47, 19.9), (32.65, 19.9), (31.9, 19.15)])
T("ISEN_B", "B", 0.4, [(34.53, 20.9), (30.05, 20.9), (29.3, 20.15), (29.3, 19.15)])
V("ISEN_A", (31.9, 19.15))
V("ISEN_B", (29.3, 19.15))
T("ISEN_A", "F", 0.4, [(31.9, 19.15), (31.9, 18.22)])
T("ISEN_B", "F", 0.4, [(29.3, 19.15), (29.3, 18.22)])
# J3 pins 6-10 (+3V3, I2C) drop to B right behind the connector (staggered vias)
# J3 pins 7-10: the I2C bundle leaves south then east at 0.3 pitch (below J3's right mounting pad,
#              which reaches down to v 25.65); +3V3 drops to B
T("+3V3", "F", 0.15, [(25.75, 29.05), (25.75, 24.6), (25.85, 24.5)])
V("+3V3", (25.85, 24.5))
# ... then on to their pull-ups R11/R10/R9/R8 (one per line, left to right): each line steps down under the
# pads of the ones before it and enters its own pad from below
T("SCL1", "F", 0.15, [(27.75, 29.05), (27.75, 25.7), (28.05, 25.4), (35.9, 25.4), (36.51, 24.79), (37.0, 24.79)])
T("SDA1", "F", 0.15, [(27.25, 29.05), (27.25, 25.4), (27.55, 25.1), (34.6, 25.1), (35.5, 24.2), (37.51, 24.2),
                      (38.1, 24.79)])
T("SCL0", "F", 0.15, [(26.75, 29.05), (26.75, 25.1), (27.05, 24.8), (33.9, 24.8), (34.8, 23.9), (38.61, 23.9),
                      (39.2, 24.49), (39.2, 24.79)])
T("SDA0", "F", 0.15, [(26.25, 29.05), (26.25, 24.8), (26.55, 24.5), (33.2, 24.5), (34.1, 23.6), (39.71, 23.6),
                      (40.3, 24.19), (40.3, 24.79)])

# ---- hub reset from the RP2040 (U1 pin 15, right column): B under the module, via outside its keep-out
T("RP_HUBRST", "F", 0.15, [(27.3, 10.6), (27.3, 11.55)])
V("RP_HUBRST", (27.3, 11.55))
T("RP_HUBRST", "B", 0.15, [(27.3, 11.55), (27.6, 11.85), (27.6, 21.5), (28.15, 22.05), (59.0, 22.05), (59.55, 22.6)])
V("RP_HUBRST", (59.55, 22.6))
T("RP_HUBRST", "F", 0.15, [(59.55, 22.6), (58.95, 22.0), (58.3, 21.61)])

# ---- right strip: each ADC net is one straight line from its U1 pin; ISEN reaches R17/R18 on B under U1
T("V5_MON", "F", 0.2, [(58.3, 11.45), (62.0, 11.45)])
T("ISEN_A_ADC", "F", 0.2, [(58.3, 13.99), (61.99, 13.99)])
T("ISEN_B_ADC", "F", 0.2, [(58.3, 16.5), (61.99, 16.5)])
T("ISEN_A", "B", 0.2, [(36.47, 20.9), (60.8, 20.9), (62.9, 18.8), (62.9, 15.55), (63.6, 14.85)])
T("ISEN_B", "B", 0.2, [(34.53, 20.9), (35.13, 21.5), (61.3, 21.5), (63.6, 19.2), (63.6, 17.35)])
V("ISEN_A", (63.6, 14.85))
V("ISEN_B", (63.6, 17.35))
T("ISEN_A", "F", 0.2, [(63.01, 14.0), (63.01, 14.26), (63.6, 14.85)])
T("ISEN_B", "F", 0.2, [(63.01, 16.5), (63.01, 16.76), (63.6, 17.35)])

# pads that get vias inside them (exposed pads: thermal + ground)
PAD_VIAS = {
    ("U2", "25"): [(22.5 + du, 9.4 + dv) for du in (-0.6, 0.6) for dv in (-0.6, 0.6)],
    ("U3", "17"): [(35.5 + du, 16.5 + dv) for du in (-1.6, -0.55, 0.55, 1.6) for dv in (-0.8, 0.8)],
}
# U3 pin 13 (GND) is tied straight into the exposed pad
T("GND", "F", 0.3, [(35.82, 13.64), (35.82, 15.2)])


# ------------------------------------------------------------------------------------------------
# geometry helpers
# ------------------------------------------------------------------------------------------------
def d_pt_seg(p, a, b):
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def seg_intersect(a, b, c, d):
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    return (o1 * o2 < 0) and (o3 * o4 < 0)


def d_seg_seg(a, b, c, d):
    if seg_intersect(a, b, c, d):
        return 0.0
    return min(d_pt_seg(a, c, d), d_pt_seg(b, c, d), d_pt_seg(c, a, b), d_pt_seg(d, a, b))


def inside(p, poly):
    x, y = p
    c = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            c = not c
    return c


def d_seg_poly(a, b, poly):
    if inside(a, poly) or inside(b, poly):
        return 0.0
    n = len(poly)
    return min(d_seg_seg(a, b, poly[i], poly[(i + 1) % n]) for i in range(n))


class Obstacles:
    """Copper of the board as simple shapes, for the fan-out search."""

    def __init__(self, board):
        self.items = []        # (kind, layers:set, net, geom, extra)
        self.holes = []        # ((u, v), r)
        self.via_keepouts = []  # polygons where vias are not allowed
        for fp in board.GetFootprints():
            for pad in fp.Pads():
                th = pad.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH)
                layers = {"F", "B"} if th else ({"B"} if fp.IsFlipped() else {"F"})
                lid = pcbnew.B_Cu if "B" in layers and not th else pcbnew.F_Cu
                poly = pad.GetEffectivePolygon(lid, pcbnew.ERROR_INSIDE)
                if poly.OutlineCount():
                    o = poly.Outline(0)
                    pts = [UV(o.CPoint(i)) for i in range(o.PointCount())]
                    self.items.append(("pad", layers, pad.GetNetname(), pts, (fp.GetReference(), pad.GetNumber())))
                if th and pad.GetDrillSize().x > 0:
                    self.holes.append((UV(pad.GetPosition()), pcbnew.ToMM(max(pad.GetDrillSize().x, pad.GetDrillSize().y)) / 2))
        for z in board.Zones():
            if z.GetIsRuleArea() and z.GetDoNotAllowVias():
                o = z.Outline().Outline(0)
                self.via_keepouts.append([UV(o.CPoint(i)) for i in range(o.PointCount())])

    def add_track(self, net, layer, w, a, b):
        self.items.append(("trk", {layer}, net, (a, b), w))

    def add_via(self, net, c, d, drill):
        self.items.append(("via", {"F", "B"}, net, c, d))
        self.holes.append((c, drill / 2))

    def clear_circle(self, c, r, net, layers=("F", "B"), clr=CLR + 0.02):
        for kind, ls, n, g, x in self.items:
            if n == net or not (ls & set(layers)):
                continue
            if kind == "pad":
                d = 0.0 if inside(c, g) else min(d_pt_seg(c, g[i], g[(i + 1) % len(g)]) for i in range(len(g)))
                if d < r + clr:
                    return False
            elif kind == "trk":
                if d_pt_seg(c, g[0], g[1]) < r + x / 2 + clr:
                    return False
            else:
                if math.hypot(c[0] - g[0], c[1] - g[1]) < r + x / 2 + clr:
                    return False
        return True

    def clear_seg(self, a, b, w, net, layer, clr=CLR + 0.02):
        for kind, ls, n, g, x in self.items:
            if n == net or layer not in ls:
                continue
            if kind == "pad":
                if d_seg_poly(a, b, g) < w / 2 + clr:
                    return False
            elif kind == "trk":
                if d_seg_seg(a, b, g[0], g[1]) < w / 2 + x / 2 + clr:
                    return False
            else:
                if d_pt_seg(g, a, b) < w / 2 + x / 2 + clr:
                    return False
        return True

    def via_ok(self, c, d, drill, net):
        r = d / 2
        if not (EDGE + r + 0.05 <= c[0] <= BOARD_U - EDGE - r - 0.05 and EDGE + r + 0.05 <= c[1] <= BOARD_V - EDGE - r - 0.05):
            return False
        for poly in self.via_keepouts:
            if inside(c, poly) or min(d_pt_seg(c, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly))) < r:
                return False
        for hc, hr in self.holes:
            if math.hypot(c[0] - hc[0], c[1] - hc[1]) < drill / 2 + hr + HOLE2HOLE + 0.05:
                return False
        return self.clear_circle(c, r, net)


# ------------------------------------------------------------------------------------------------
def build(board):
    nets = {n: board.FindNet("/" + n) for n in set([r[0] for r in ROUTES] + [v[0] for v in VIAS])}
    for n, ni in nets.items():
        assert ni is not None, n
    for t in list(board.GetTracks()):
        board.Delete(t)            # (Remove() leaves the items to Python and breaks SWIG's typing afterwards)
    obs = Obstacles(board)
    layer_id = {"F": pcbnew.F_Cu, "B": pcbnew.B_Cu}
    for net, layer, w, pts in ROUTES:
        for sg in segments(pts):
            if sg[0] == "line":
                a, b = sg[1], sg[2]
                t = pcbnew.PCB_TRACK(board)
                t.SetStart(P(*a))
                t.SetEnd(P(*b))
                chords = [(a, b)]
            else:
                a, m, b = sg[1], sg[2], sg[3]
                t = pcbnew.PCB_ARC(board)
                t.SetStart(P(*a))
                t.SetMid(P(*m))
                t.SetEnd(P(*b))
                q = arc_points(a, m, b)[0]
                chords = list(zip(q, q[1:]))
            t.SetWidth(mm(w))
            t.SetLayer(layer_id[layer])
            t.SetNet(nets[net])
            t.SetLocked(True)
            board.Add(t)
            for a, b in chords:
                obs.add_track("/" + net, layer, w, a, b)
    for net, c, d, drill in VIAS:
        add_via(board, nets[net], c, d, drill)
        obs.add_via("/" + net, c, d, drill)
    for (ref, num), pts in PAD_VIAS.items():
        fp = board.FindFootprintByReference(ref)
        pad = [p for p in fp.Pads() if p.GetNumber() == num][0]
        for c in pts:
            add_via(board, pad.GetNet(), c, 0.5, 0.3)
            obs.add_via(pad.GetNetname(), c, 0.5, 0.3)
    return obs


def add_via(board, netinfo, c, d, drill):
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(P(*c))
    v.SetWidth(mm(d))
    v.SetDrill(mm(drill))
    v.SetNet(netinfo)
    v.SetLocked(True)
    board.Add(v)


def tied_to_via(board):
    """(ref, pad) of plane-net pads already connected (through hand routes) to a via."""
    items = []          # union-find over pads, track ends, vias
    parent = {}

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a, b):
        parent[find(a)] = find(b)

    pads = []
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            if pad.GetNetname() in ("/GND", "/+5V"):
                k = ("pad", fp.GetReference(), pad.GetNumber())
                parent[k] = k
                pads.append((k, pad))
    tracks = [t for t in board.GetTracks() if t.GetClass() == "PCB_TRACK" and t.GetNetname() in ("/GND", "/+5V")]
    vias = [t for t in board.GetTracks() if t.GetClass() == "PCB_VIA" and t.GetNetname() in ("/GND", "/+5V")]
    for i, t in enumerate(tracks):
        parent[("t", i)] = ("t", i)
    for i, v in enumerate(vias):
        parent[("v", i)] = ("v", i)
    for i, t in enumerate(tracks):
        for end in (t.GetStart(), t.GetEnd()):
            for k, pad in pads:
                if pad.GetNetname() == t.GetNetname() and pad.HitTest(end):
                    union(("t", i), k)
            for j, v in enumerate(vias):
                if v.GetNetname() == t.GetNetname() and (v.GetPosition() - end).EuclideanNorm() < v.GetWidth(pcbnew.F_Cu) / 2:
                    union(("t", i), ("v", j))
            for j, t2 in enumerate(tracks):
                if j != i and t2.GetNetname() == t.GetNetname() and (t2.GetStart() == end or t2.GetEnd() == end):
                    union(("t", i), ("t", j))
    for j, v in enumerate(vias):
        for k, pad in pads:
            if pad.GetNetname() == v.GetNetname() and pad.HitTest(v.GetPosition()):
                union(("v", j), k)
    roots_with_via = {find(("v", j)) for j in range(len(vias))}
    return {(k[1], k[2]) for k, pad in pads if find(k) in roots_with_via}


def fanout(board, obs, report):
    done = tied_to_via(board)
    W = 0.3
    placed, failed = 0, []
    for fp in sorted(board.GetFootprints(), key=lambda f: f.GetReference()):
        fc = UV(fp.GetPosition())
        for pad in fp.Pads():
            net = pad.GetNetname()
            if net not in ("/GND", "/+5V"):
                continue
            if pad.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH):
                continue          # through-hole pads reach the planes themselves
            if (fp.GetReference(), pad.GetNumber()) in done:
                continue
            c = UV(pad.GetPosition())
            bb = pad.GetBoundingBox()
            hw, hh = pcbnew.ToMM(bb.GetWidth()) / 2, pcbnew.ToMM(bb.GetHeight()) / 2
            layer = "B" if fp.IsFlipped() else "F"
            # directions: away from the footprint centre first
            out = (c[0] - fc[0], c[1] - fc[1])
            dirs = []
            for k in range(16):
                a = k * math.pi / 8
                dirs.append((math.cos(a), math.sin(a)))
            dirs.sort(key=lambda d: -(d[0] * out[0] + d[1] * out[1]))
            best = None
            for dist in [x * 0.05 for x in range(0, 30)]:
                for dx, dy in dirs:
                    # via centre: just outside the pad edge along (dx, dy)
                    ext = abs(dx) * hw + abs(dy) * hh
                    r = 0.25
                    vc = (c[0] + dx * (ext + r + 0.1 + dist), c[1] + dy * (ext + r + 0.1 + dist))
                    if not obs.via_ok(vc, 0.5, 0.3, net):
                        continue
                    if not obs.clear_seg(c, vc, W, net, layer):
                        continue
                    best = vc
                    break
                if best:
                    break
            if not best:
                failed.append("%s.%s" % (fp.GetReference(), pad.GetNumber()))
                continue
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(P(*c))
            t.SetEnd(P(*best))
            t.SetWidth(mm(W))
            t.SetLayer(pcbnew.B_Cu if layer == "B" else pcbnew.F_Cu)
            t.SetNet(pad.GetNet())
            t.SetLocked(True)
            board.Add(t)
            obs.add_track(net, layer, W, c, best)
            add_via(board, pad.GetNet(), best, 0.5, 0.3)
            obs.add_via(net, best, 0.5, 0.3)
            placed += 1
    report.append("fan-out vias: %d placed, failed: %s" % (placed, failed or "none"))
    return failed


# GND stitching vias in the In2 GND island under the PI pair: the pair's return current changes from
# the island (In2) to In1 through these. Wanted spots along both sides of the pair, at the pogos
# and at the L1 vias; each one moves up to 0.8 mm to find room.
STITCH = [(17.6, 3.5), (19.6, 1.3), (21.1, 3.0), (24.3, 3.9), (24.3, 5.7), (24.3, 7.5), (27.1, 3.4), (27.1, 5.3),
          (26.6, 7.1), (28.6, 1.5)]   # no room right at the L1 vias (L1 pads, U4, LAN pair, CAM_EN)


def stitch(board, obs, report):
    gnd = board.FindNet("/GND")
    poly = D.USB_GND_ISLAND
    edge = lambda c: min(d_pt_seg(c, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))
    placed, failed = [], []
    for want in STITCH:
        best = None
        for k in range(0, 17):
            r = 0.05 * k
            for j in range(max(1, 8 * k)):
                a = 2 * math.pi * j / max(1, 8 * k)
                c = (round(want[0] + r * math.cos(a), 3), round(want[1] + r * math.sin(a), 3))
                if not inside(c, poly) or edge(c) < 0.5:
                    continue
                # 0.3 mm to other copper (USB pair impedance), and the board rules
                if obs.via_ok(c, 0.5, 0.3, "/GND") and obs.clear_circle(c, 0.25, "/GND", clr=0.3) \
                        and all(math.hypot(c[0] - p[0], c[1] - p[1]) > 1.0 for p in placed):
                    best = c
                    break
            if best:
                break
        if not best:
            failed.append(want)
            continue
        add_via(board, gnd, best, 0.5, 0.3)
        obs.add_via("/GND", best, 0.5, 0.3)
        placed.append(best)
    report.append("USB GND island stitching vias: %d placed, failed: %s" % (len(placed), failed or "none"))


def track_key(t):
    r = lambda p: (round(pcbnew.ToMM(p.x), 3), round(pcbnew.ToMM(p.y), 3))
    if t.GetClass() == "PCB_VIA":
        return ("v", t.GetNetname(), r(t.GetPosition()))
    a, b = sorted([r(t.GetStart()), r(t.GetEnd())])
    return ("t", t.GetNetname(), t.GetLayer(), a, b)


def import_session(pre, ses):
    """load the pre-route board, import one Freerouting session, score it"""
    pcbnew.KIID.SeedGenerator(0x5E5)       # same session -> same UUIDs, whichever way we got here
    board = pcbnew.LoadBoard(pre)
    keep = {track_key(t) for t in board.GetTracks()}
    assert pcbnew.ImportSpecctraSES(board, ses), "SES import failed"
    # the planes carry GND / +5V (every pad has its own via): drop what the router added on those nets
    extra = [t for t in board.GetTracks() if t.GetNetname() in ("/GND", "/+5V") and track_key(t) not in keep]
    for t in extra:
        board.Remove(t)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.BuildConnectivity()
    unrouted = board.GetConnectivity().GetUnconnectedCount(False)
    new = [t for t in board.GetTracks() if track_key(t) not in keep]
    usb = [t for t in new if re.search(r"_D[+-]$", t.GetNetname())]
    for t in usb:            # USB pairs are hand-routed and length-matched: nothing from the router
        board.Remove(t)
    new = [t for t in new if t not in usb]
    length = sum(pcbnew.ToMM(t.GetLength()) for t in new if t.GetClass() != "PCB_VIA")
    vias = sum(t.GetClass() == "PCB_VIA" for t in new)
    return board, (unrouted, vias, length), len(extra)


def shuffle_nets(dsn_text, seed):
    """Freerouting gives the same result for the same input, and its result depends on the order of the
    nets: reorder the (net ...) blocks of the network section with a fixed seed (seed 0 keeps KiCad's order)."""
    if seed == 0:
        return dsn_text
    i = dsn_text.index("(network")
    blocks, k, depth, start = [], i + len("(network"), 0, None
    head_end = None
    while True:
        ch = dsn_text[k]
        if ch == "(":
            if depth == 0:
                start = k
            depth += 1
        elif ch == ")":
            if depth == 0:
                end = k          # end of the network section
                break
            depth -= 1
            if depth == 0:
                blocks.append((start, k + 1))
        k += 1
    nets = [dsn_text[a:b] for a, b in blocks if dsn_text[a:b].startswith("(net ")]
    rest = [dsn_text[a:b] for a, b in blocks if not dsn_text[a:b].startswith("(net ")]
    random.Random(seed).shuffle(nets)
    body = "\n    ".join(nets + rest)
    return dsn_text[:blocks[0][0]] + body + "\n  " + dsn_text[end:]


def lf_only(path):
    """KiCad saves with CRLF on Windows; the repository keeps .kicad_* files with LF (.gitattributes)."""
    data = open(path, "rb").read()
    if b"\r\n" in data:
        open(path, "wb").write(data.replace(b"\r\n", b"\n"))


def dsn_canon(s):
    """What the router reads from a DSN, in a fixed form.  KiCad writes some of it in no fixed order from
    run to run: the pins of a net, which footprint gets which numbered image ("C_0402::1" / "::2"), and
    where an outline polygon starts.  So: pin lists are sorted, each placed part carries its own image
    (outlines left out: the router does not route against them), and the sub-lists of every list are
    sorted (atoms, e.g. coordinates, keep their order).  Line 1 holds the file path and is skipped."""
    body = s.split("\n", 1)[1].replace('(string_quote ")', "(string_quote)")
    tree = kisexpr.parse("(pcb " + body)

    def canon(x):
        if not isinstance(x, list):
            return str(x)
        if x and x[0] == "pins":
            return ["pins"] + sorted(str(a) for a in x[1:])
        kids = [canon(c) for c in x if not (isinstance(c, list) and c and c[0] == "outline")]
        return [c for c in kids if not isinstance(c, list)] + sorted((c for c in kids if isinstance(c, list)), key=repr)

    library = next(c for c in tree if isinstance(c, list) and c[0] == "library")
    images = {str(c[1]): canon(c[2:]) for c in library if isinstance(c, list) and c[0] == "image"}
    places = []
    for sec in tree:
        if isinstance(sec, list) and sec[0] == "placement":
            for comp in sec[1:]:
                for pl in comp[2:]:
                    places.append(canon(pl) + [images[str(comp[1])]])
    rest = [c for c in tree[1:] if not (isinstance(c, list) and c[0] == "placement")]
    lib = [c for c in library if not (isinstance(c, list) and c[0] == "image")]
    rest = [lib if c is library else c for c in rest]
    return [canon(rest), sorted(places, key=repr)]


def dsn_digest(s):
    return hashlib.sha256(repr(dsn_canon(s)).encode("utf-8")).hexdigest()


def autoroute(board, report, passes=40, runs=4):
    """Run Freerouting several times in parallel, each with the nets in another (fixed) order, and keep the
    cleanest result: no unrouted connection first, then fewest vias, then the shortest wire."""
    os.makedirs(WORK, exist_ok=True)
    pre = os.path.join(WORK, "pre.kicad_pcb")
    dsn = os.path.join(WORK, "hat.dsn")
    pcbnew.SaveBoard(pre, board)
    assert pcbnew.ExportSpecctraDSN(board, dsn)
    s = open(dsn, encoding="utf-8").read()
    # inner layers are planes: not for routing
    s, n = re.subn(r"\(layer (In[12]\.Cu)\s*\(type signal\)", r"(layer \1 (type power)", s)
    assert n == 2, n
    # KiCad writes an arc to the DSN as its chord only: add each arc as a fine polyline (fixed wire) so the
    # router sees the real shape (the router's copy of these wires is dropped again on import)
    wires = []
    for t in board.GetTracks():
        if t.GetClass() != "PCB_ARC":
            continue
        q = arc_points(UV(t.GetStart()), UV(t.GetMid()), UV(t.GetEnd()), n=12)[0]
        xy = " ".join("%d %d" % (round((u + 100.0) * 1000), round(-(100.0 - v) * 1000)) for u, v in q)
        wires.append('    (wire (path %s %d  %s)(net "%s")(type fix))' % (
            t.GetLayerName(), round(pcbnew.ToMM(t.GetWidth()) * 1000), xy, t.GetNetname()))
    k = s.index("(wiring") + len("(wiring")
    s = s[:k] + "\n" + "\n".join(wires) + s[k:]
    digest = dsn_digest(s)
    kept_ses = os.path.join(SESSION, "hat.ses")
    kept_dsn = os.path.join(SESSION, "dsn.sha256")
    if "--reroute" not in sys.argv and os.path.exists(kept_ses) and os.path.exists(kept_dsn) \
            and open(kept_dsn).read().strip() == digest:
        b, score, nx = import_session(pre, kept_ses)
        report.append("Freerouting: input unchanged, reused route_session/hat.ses (unrouted %d, vias %d, wire %.0f mm)"
                      % score)
        return b
    if not os.path.exists(FREEROUTING):
        raise SystemExit("Freerouting not found: " + FREEROUTING)
    procs = []
    for k in range(runs):
        d = os.path.join(WORK, "run%d" % k)
        os.makedirs(d, exist_ok=True)
        ses = os.path.join(d, "hat.ses")
        if os.path.exists(ses):
            os.remove(ses)
        dsn_k = os.path.join(d, "hat.dsn")
        open(dsn_k, "w", encoding="utf-8").write(shuffle_nets(s, k))
        procs.append((ses, subprocess.Popen([FREEROUTING, "-de", dsn_k, "-do", ses, "-mp", str(passes)], cwd=d,
                                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)))
    best = None
    for k, (ses, pr) in enumerate(procs):
        pr.wait(timeout=1800)
        if not os.path.exists(ses):
            report.append("  run %d: no session" % k)
            continue
        b, score, nx = import_session(pre, ses)
        report.append("  run %d: unrouted %d, vias %d, wire %.0f mm" % ((k,) + score))
        if best is None or (score[0], score[1], score[2]) < best[1]:
            best = (b, score, k, nx)
    if best is None:
        raise SystemExit("Freerouting produced no session")
    os.makedirs(SESSION, exist_ok=True)
    shutil.copyfile(procs[best[2]][0], kept_ses)
    with open(kept_dsn, "w", newline="\n") as f:
        f.write(digest + "\n")
    report.append("Freerouting: %d runs x %d passes, kept run %d (removed %d router items on plane nets)"
                  % (runs, passes, best[2], best[3]))
    return best[0]


def main():
    report = []
    pcbnew.KIID.SeedGenerator(0x407E)     # deterministic UUIDs for the hand routes and fan-out (see gen_kicad.main)
    board = pcbnew.LoadBoard(PCB)
    obs = build(board)
    report.append("hand routes: %d polylines, %d vias" % (len(ROUTES), len(VIAS)))
    fanout(board, obs, report)
    stitch(board, obs, report)
    if "--no-autoroute" not in sys.argv:
        board = autoroute(board, report)
    for t in board.GetTracks():
        t.SetLocked(False)
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())
    pcbnew.SaveBoard(PCB, board)
    lf_only(PCB)
    tr = [t for t in board.GetTracks()]
    report.append("tracks %d, vias %d" % (sum(t.GetClass() != "PCB_VIA" for t in tr), sum(t.GetClass() == "PCB_VIA" for t in tr)))
    print("\n".join(report))


if __name__ == "__main__":
    main()
