# -*- coding: utf-8 -*-
"""
micro PTZ camera head v4 - bevel differential with the gear cut into the head itself
(FreeCAD 0.18+ / Python 3.6)

Run (headless):
  "C:\\Program Files\\FreeCAD 0.18\\bin\\FreeCADCmd.exe" micro_ptz_v4.py

Outputs (OUT folder):
  micro_ptz_v4.step, stl_v4/*.stl, micro_ptz_v4_parts.json, interference_v4.txt

Concept:
  * Nothing outside the yoke. The head carries a bevel tooth band (48T equivalent, pitch r7.2)
    on its right side, inside the yoke arms.
  * A 24T bevel pinion (pitch r3.6) sits on the pan axis right under the head, on the inner shaft.
    Both pitch cones share the apex at the head centre (pan axis x tilt axis).
  * Outer tube = pan (carries the yoke), inner shaft = tilt input S.
        tilt T = (S - P) / 2      ->   S = P + 2 T
  * S - P spans less than 360 deg over the tilt range, so absolute tilt is decoded from
    the pan and inner-shaft AS5600 readings; no sensor on the head.
  * The head tooth band is a sector (bottom/back side) so it never enters the camera field of view.
    Tilt range -45 (down) .. +90 (up); the band ends 35 deg below the lens axis.

Coordinates [mm]: Z up = pan axis, X = tilt axis, camera looks toward +Y. Base top face z = 0.
"""
import os
import json
import math
import FreeCAD as App
import Part
from FreeCAD import Vector as V

OUT = os.environ.get("MICROPTZ_OUT", r"D:\Downloads\claude_microPTZ\cad\old\v4")

# ---------------------------------------------------------------- parameters
M = 0.3
SENSOR = (8.5, 3.5, 8.5)          # W(x) x D(y, without lens) x H(z)   ** measure **
LENS_R, LENS_L = 2.3, 1.5
HEAD_R, HEAD_HW = 5.4, 4.8        # head drum radius / half width
ZT = 11.0
FPC_W = 6.0                       #                                     ** measure **
TILT_MIN, TILT_MAX = -45, 90

Z_HEAD, Z_PIN = 48, 24            # bevel pair, ratio 2
R_HEAD = M * Z_HEAD / 2.0         # 7.2  head gear pitch radius (at x = R_PIN)
R_PIN = M * Z_PIN / 2.0           # 3.6  pinion pitch radius (at z = ZT - R_HEAD)
RATIO = Z_HEAD / float(Z_PIN)     # 2
T_IN = 0.80                       # inner end of the teeth as a fraction of the cone distance
HEAD_SECTOR = (165.0, 325.0)      # head-frame angles (deg, from +Y toward +Z) that carry teeth

ARM_L = (-7.3, -5.4)
ARM_R = (5.2, 6.7)
ARM_HW = 3.0
Z_BAR0, Z_BAR1 = ZT - 10.0, ZT - 8.5

A_PAN = 0.15 * (10 + 60)          # 10.5 pan motor -> tube 60T
A_TILT = 0.15 * (10 + 40)         # 7.5  tilt motor -> inner shaft 40T
A_IDLER = 0.15 * (40 + 40)        # 12.0 pan encoder idler

BASE_R, BASE_WALL, BASE_BOTTOM = 21.0, 1.5, -47.5
MOTOR_R, MOTOR_GH_L, MOTOR_CAN_L = 3.0, 10.0, 11.0

parts = []
RIG_STATIC = {}
RIG_PAN = {"pan": 1}
RIG_HEAD = {"pan": 1, "tilt": 1}
RIG_S = {"spin": {"ax": "z", "p": [0, 0], "kP": 1, "kT": RATIO}}
RIG_TILTPIN = {"spin": {"ax": "z", "p": [-A_TILT, 0], "kP": -4, "kT": -4 * RATIO}}
RIG_PANPIN = {"spin": {"ax": "z", "p": [A_PAN, 0], "kP": -6}}
RIG_IDLER = {"spin": {"ax": "z", "p": [0, A_IDLER], "kP": -1}}


def add(name, shape, group, rig=RIG_STATIC):
    parts.append((name, shape, group, rig))


# ------------------------------------------------------------------ helpers
def cyl(r, h, base, axis=(0, 0, 1)):
    return Part.makeCylinder(r, h, V(*base), V(*axis))


def ring(ro, ri, h, base, axis=(0, 0, 1)):
    b2 = (base[0] - axis[0] * 0.1, base[1] - axis[1] * 0.1, base[2] - axis[2] * 0.1)
    return cyl(ro, h, base, axis).cut(cyl(ri, h + 0.2, b2, axis))


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def spur(z, th, bore, cx, cy, z0, phase=0.0, m=M):
    r = m * z / 2.0
    ra, rf = r + m, r - 1.25 * m
    p = 2 * math.pi / z
    pts = []
    for k in range(z):
        t = phase + k * p
        for rad, dt in ((rf, -0.27), (ra, -0.12), (ra, 0.12), (rf, 0.27)):
            a = t + dt * p
            pts.append(V(cx + rad * math.cos(a), cy + rad * math.sin(a), z0))
    s = Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, 0, th))
    return s.cut(cyl(bore / 2.0, th + 0.2, (cx, cy, z0 - 0.1)))


def mesh_phase(z_driven, alpha):
    p = 2 * math.pi / z_driven
    return alpha + math.pi - 0.5 * p


def tri(a, b, c):
    return Part.Face(Part.makePolygon([a, b, c, a]))


def hexa(outer, inner):
    """Solid from two quads (outer Q0..Q3, inner q0..q3) using planar triangles."""
    Q, q = outer, inner
    f = [tri(Q[0], Q[1], Q[2]), tri(Q[0], Q[2], Q[3]), tri(q[0], q[2], q[1]), tri(q[0], q[3], q[2])]
    for i in range(4):
        j = (i + 1) % 4
        f += [tri(Q[i], q[i], q[j]), tri(Q[i], q[j], Q[j])]
    s = Part.Solid(Part.Shell(f))
    if s.Volume < 0:
        s.reverse()
    return s


def bevel_teeth(apex, a, u, w, A, R, z, t_in, theta_c_list):
    """Straight bevel teeth (simplified trapezoid profile) on the pitch cone A*a + R*e(theta),
    apex at `apex`. Profile offsets are taken along the cone normal and scaled toward the apex."""
    gam = math.atan2(R, A)
    p = 2 * math.pi / z
    teeth = []
    for tc in theta_c_list:
        Q = []
        for h, dt in ((-1.25 * M - 0.08, -0.27), (M, -0.12), (M, 0.12), (-1.25 * M - 0.08, 0.27)):
            th = tc + dt * p
            e = u * math.cos(th) + w * math.sin(th)
            n = e * math.cos(gam) - a * math.sin(gam)
            Q.append(apex + a * A + e * R + n * h)
        q = [apex + (P - apex) * t_in for P in Q]
        teeth.append(hexa(Q, q))
    return teeth


def revolve_profile(pts, base, axis, start_deg=0.0, angle=360.0):
    f = Part.Face(Part.makePolygon(pts + [pts[0]]))
    if start_deg:
        f.rotate(base, axis, start_deg)
    return f.revolve(base, axis, angle)


APEX = V(0, 0, ZT)
EX, EY, EZ = V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)

# ======================================================= moving head (tilt)
sx, sy, sz = SENSOR
y_back, y_front = -sy / 2 - 0.75, sy / 2 - 0.75
add("sensor_module", box(-sx / 2, sx / 2, y_back, y_front, ZT - sz / 2, ZT + sz / 2), "sensor", RIG_HEAD)
add("lens_barrel", cyl(LENS_R, LENS_L, (0, y_front, ZT), (0, 1, 0)), "lens", RIG_HEAD)
add("lens_glass", cyl(1.3, 0.15, (0, y_front + LENS_L, ZT), (0, 1, 0)), "glass", RIG_HEAD)

drum = cyl(HEAD_R, 2 * HEAD_HW, (-HEAD_HW, 0, ZT), (1, 0, 0))
try:
    drum = drum.makeFillet(1.0, [e for e in drum.Edges if e.Curve.__class__.__name__ == "Circle"])
except Exception:
    pass
drum = drum.cut(box(-sx / 2 - 0.1, sx / 2 + 0.1, y_back - 0.3, y_front + 0.1, ZT - sz / 2 - 0.05, ZT + sz / 2 + 0.05))
drum = drum.cut(cyl(LENS_R + 0.15, LENS_L + 0.3, (0, y_front - 0.1, ZT), (0, 1, 0)))
y_lens = y_front + LENS_L
win_h = HEAD_R - y_lens + 0.5
drum = drum.cut(Part.makeCone(LENS_R + 0.15, LENS_R + 0.15 + win_h * math.tan(math.radians(40)), win_h,
                              V(0, y_lens - 0.2, ZT), V(0, 1, 0)))
drum = drum.cut(box(-HEAD_HW - 0.1, -sx / 2, y_back - 0.3, y_back - 0.05, ZT - FPC_W / 2, ZT + FPC_W / 2))
add("head_drum", drum, "head", RIG_HEAD)

# head bevel band (integral with the head), sector on the bottom/back side
gh = math.atan2(R_HEAD, R_PIN)
nx, nr = -math.sin(gh), math.cos(gh)           # cone normal in (x, r)
root = lambda t: (R_PIN * t - 1.25 * M * nx, R_HEAD * t - 1.25 * M * nr)
r_in, r_out = root(T_IN), root(1.0)
prof = [V(r_in[0], 0, ZT + 5.0), V(r_in[0], 0, ZT + r_in[1]), V(r_out[0], 0, ZT + r_out[1]),
        V(HEAD_HW - 0.3, 0, ZT + r_out[1]), V(HEAD_HW - 0.3, 0, ZT + 5.0)]
# profile drawn at head angle 90 deg (+Z); rotate it to the sector start and revolve
band = revolve_profile(prof, APEX, EX, HEAD_SECTOR[0] - 90.0, HEAD_SECTOR[1] - HEAD_SECTOR[0])
pitch_ang = 360.0 / Z_HEAD
centers = []
a = 270.0 + 0.5 * pitch_ang                    # tooth gap at the bottom (270 deg)
while a - 270.0 < HEAD_SECTOR[1] - 270.0 - pitch_ang / 2:
    centers.append(math.radians(a)); a += pitch_ang
a = 270.0 - 0.5 * pitch_ang
while 270.0 - a < 270.0 - HEAD_SECTOR[0] - pitch_ang / 2:
    centers.append(math.radians(a)); a -= pitch_ang
head_teeth = bevel_teeth(APEX, EX, EY, EZ, R_PIN, R_HEAD, Z_HEAD, T_IN, centers)
add("head_gear_48T", Part.makeCompound([band] + head_teeth), "headgear", RIG_HEAD)

add("tilt_axle_L", cyl(0.5, -HEAD_HW + 0.3 - (-6.5), (-6.5, 0, ZT), (1, 0, 0)), "steel", RIG_HEAD)
add("tilt_axle_R", cyl(0.5, ARM_R[1] - HEAD_HW + 0.3, (HEAD_HW - 0.3, 0, ZT), (1, 0, 0)), "steel", RIG_HEAD)
add("fpc_head", box(-6.85, -sx / 2, y_back - 0.25, y_back - 0.08, ZT - FPC_W / 2, ZT + FPC_W / 2), "fpc", RIG_HEAD)

# ========================================== pinion on the pan axis (tilt input S)
gp = math.atan2(R_PIN, R_HEAD)
pr = lambda t: (R_PIN * t - 1.25 * M * math.cos(gp), -R_HEAD * t - 1.25 * M * math.sin(gp))  # (rho, z-ZT)
pi_, po_ = pr(T_IN), pr(1.0)
pin_prof = [V(0.75, 0, ZT + pi_[1]), V(pi_[0], 0, ZT + pi_[1]), V(po_[0], 0, ZT + po_[1]),
            V(po_[0], 0, ZT - R_HEAD - 0.7), V(1.6, 0, ZT - R_HEAD - 0.7), V(1.6, 0, ZT - R_HEAD - 1.2),
            V(0.75, 0, ZT - R_HEAD - 1.2)]
pin_body = revolve_profile(pin_prof, APEX, EZ)
pin_teeth = bevel_teeth(APEX, V(0, 0, -1), EX, EY, R_HEAD, R_PIN, Z_PIN, T_IN,
                        [math.radians(k * 360.0 / Z_PIN) for k in range(Z_PIN)])
add("bevel_pinion_24T", Part.makeCompound([pin_body] + pin_teeth), "brass", RIG_S)

# ================================================================== yoke (pan)
yoke = box(ARM_L[0], ARM_R[1], -ARM_HW, ARM_HW, Z_BAR0, Z_BAR1)
yoke = yoke.fuse(box(ARM_L[0], ARM_L[1], -ARM_HW - 0.4, ARM_HW + 0.4, Z_BAR0, ZT + 3.4))
yoke = yoke.fuse(box(ARM_R[0], ARM_R[1], -ARM_HW, ARM_HW, Z_BAR0, ZT + 3.0))
yoke = yoke.cut(cyl(0.55, 25, (-12, 0, ZT), (1, 0, 0)).common(box(-6.6, 7, -1, 1, ZT - 1, ZT + 1)))  # axle bores
yoke = yoke.cut(cyl(0.8, 3.0, (0, 0, Z_BAR0 - 0.5)))                                  # inner shaft
yoke = yoke.cut(cyl(1.5, 0.65, (0, 0, Z_BAR0 - 0.01)))                                  # tube socket
yoke = yoke.cut(box(-6.95, -6.55, -ARM_HW - 0.15, ARM_HW + 0.15, Z_BAR0 - 0.1, ZT + 3.1))  # FPC slot in arm
yoke = yoke.cut(box(-6.6, ARM_L[1] + 0.1, y_back - 0.35, y_back + 0.05, ZT - FPC_W / 2 - 0.1, ZT + FPC_W / 2 + 0.1))  # FPC window
add("yoke", yoke, "yoke", RIG_PAN)

# camera FPC: head -> inside the left arm -> under the bar -> base (all within the yoke outline)
add("fpc_arm", box(-6.85, -6.65, -FPC_W / 2, FPC_W / 2, Z_BAR0 - 0.5, ZT + FPC_W / 2), "fpc", RIG_PAN)
add("fpc_under_bar", box(-6.85, -4.4, -FPC_W / 2, FPC_W / 2, Z_BAR0 - 0.5, Z_BAR0 - 0.3), "fpc", RIG_PAN)
add("fpc_drop", box(-4.6, -4.4, -FPC_W / 2, FPC_W / 2, -3.0, Z_BAR0 - 0.3), "fpc", RIG_PAN)

# ================================================================ base (v1 layout)
Z_TUBE0 = -20.0
add("pan_tube_OD3_ID2", ring(1.5, 1.0, Z_BAR0 + 0.6 - Z_TUBE0, (0, 0, Z_TUBE0)), "brass", RIG_PAN)
add("bushing_top", ring(1.0, 0.75, 2.0, (0, 0, Z_BAR0 - 1.4)), "bearing", RIG_PAN)
add("bushing_bottom", ring(1.0, 0.75, 2.0, (0, 0, Z_TUBE0)), "bearing", RIG_PAN)
add("fpc_spool_hub", ring(3.5, 1.5, 7.0, (0, 0, -9.5)), "yoke", RIG_PAN)
for i, r in enumerate((4.2, 5.4, 6.6, 7.8)):
    add("fpc_clockspring_%d" % i, ring(r + 0.08, r - 0.08, FPC_W, (0, 0, -9.0)), "fpc", RIG_STATIC)
add("fpc_exit", box(-0.1, 0.1, -24.0, -7.8, -9.0, -9.0 + FPC_W), "fpc", RIG_STATIC)
add("bearing_MR63_upper", ring(3.0, 1.5, 2.5, (0, 0, -12.5)), "bearing", RIG_STATIC)
add("bearing_MR63_lower", ring(3.0, 1.5, 2.5, (0, 0, -20.0)), "bearing", RIG_STATIC)
add("gear_pan_60T", spur(60, 1.5, 3.0, 0, 0, -14.5, 0.0), "brass", RIG_PAN)
add("gear_panenc_40T", spur(40, 1.5, 3.0, 0, 0, -16.5, math.pi / 2), "brass", RIG_PAN)

Z_SH0 = -24.8
Z_SH1 = ZT + pi_[1] - 0.05
add("tilt_inner_shaft_d1.5", cyl(0.75, Z_SH1 - Z_SH0, (0, 0, Z_SH0)), "steel", RIG_S)
add("gear_tilt_40T", spur(40, 1.5, 1.5, 0, 0, -22.5, math.pi), "brass", RIG_S)
add("magnet_S_6x2.5", cyl(3.0, 2.5, (0, 0, -27.3)), "magnet", RIG_S)
add("pcb_S_AS5600", box(-4, 4, -4, 18.8, -29.7, -28.7), "pcb", RIG_STATIC)
add("chip_S_AS5600", box(-2.5, 2.5, -2.0, 2.0, -28.7, -27.9), "chip", RIG_STATIC)

IY = A_IDLER
add("gear_idler_40T", spur(40, 1.5, 1.5, 0, IY, -16.5, mesh_phase(40, math.pi / 2)), "brass", RIG_IDLER)
add("idler_shaft", cyl(0.75, 4.3, (0, IY, -16.8)), "steel", RIG_IDLER)
add("magnet_pan_6x2.5", cyl(3.0, 2.5, (0, IY, -19.3)), "magnet", RIG_IDLER)
add("pcb_pan_AS5600", box(-4, 4, IY - 4, 18.8, -21.4, -20.4), "pcb", RIG_STATIC)
add("chip_pan_AS5600", box(-2.5, 2.5, IY - 2.0, IY + 2.0, -20.4, -19.8), "chip", RIG_STATIC)


def gearmotor(prefix, x, y, z_top_body, pin_z0, pin_rig, pin_phase):
    add(prefix + "_gearhead", cyl(MOTOR_R, MOTOR_GH_L, (x, y, z_top_body - MOTOR_GH_L)), "gearhead")
    z_can = z_top_body - MOTOR_GH_L - MOTOR_CAN_L
    add(prefix + "_motor", cyl(MOTOR_R, MOTOR_CAN_L, (x, y, z_can)), "motor")
    add(prefix + "_terminals", box(x - 1.5, x + 1.5, y - 0.4, y + 0.4, z_can - 1.2, z_can), "chip")
    add(prefix + "_shaft", cyl(0.75, 2.7, (x, y, z_top_body)), "steel", pin_rig)
    add(prefix + "_pinion_10T", spur(10, 1.5, 1.5, x, y, pin_z0, pin_phase), "brass", pin_rig)
    add(prefix + "_sleeve", ring(3.6, 3.0, 6.0, (x, y, z_can + 2.5)), "sleeve")


gearmotor("pan", A_PAN, 0, -15.5, -14.5, RIG_PANPIN, mesh_phase(10, 0.0))
gearmotor("tilt", -A_TILT, 0, -23.5, -22.5, RIG_TILTPIN, mesh_phase(10, math.pi))

housing = cyl(BASE_R, -BASE_BOTTOM, (0, 0, BASE_BOTTOM))
housing = housing.cut(cyl(BASE_R - BASE_WALL, -BASE_BOTTOM - 2.0 - 1.5, (0, 0, BASE_BOTTOM + 1.5)))
housing = housing.cut(cyl(5.5, 3.0, (0, 0, -2.5)))
housing = housing.cut(box(-0.3, 0.3, -BASE_R - 1, -BASE_R + 2, -9.2, -9.0 + FPC_W + 0.2))
mid_plate = cyl(BASE_R - BASE_WALL, 2.5, (0, 0, -12.5)).cut(cyl(3.0, 3.0, (0, 0, -13))).cut(cyl(0.8, 3.0, (0, IY, -13)))
bracket = box(-3, 3, -(BASE_R - BASE_WALL), 0, -20.0, -17.5).fuse(cyl(4.0, 2.5, (0, 0, -20.0))).cut(cyl(3.0, 3.0, (0, 0, -20.5)))
holder1 = box(A_PAN + 3.0, BASE_R - BASE_WALL, -2, 2, -32.0, -27.0).cut(cyl(3.6, 6, (A_PAN, 0, -33)))
holder2 = box(-(BASE_R - BASE_WALL), -A_TILT - 3.0, -2, 2, -42.0, -37.0).cut(cyl(3.6, 6, (-A_TILT, 0, -43)))
housing = housing.fuse(mid_plate).fuse(bracket).fuse(holder1).fuse(holder2)
add("base_housing", housing, "housing")

# =================================================================== export
doc = App.newDocument("microPTZ_v4")
objs = []
for name, shp, grp, rig in parts:
    o = doc.addObject("Part::Feature", name)
    o.Shape = shp
    o.Label = name
    objs.append(o)
doc.recompute()
import Import
Import.export(objs, os.path.join(OUT, "micro_ptz_v4.step"))

import MeshPart
os.makedirs(os.path.join(OUT, "stl_v4"), exist_ok=True)
for name, shp, grp, rig in parts:
    if name in ("base_housing", "yoke", "head_drum", "head_gear_48T", "bevel_pinion_24T"):
        MeshPart.meshFromShape(Shape=shp, LinearDeflection=0.01, AngularDeflection=0.15).write(
            os.path.join(OUT, "stl_v4", name + ".stl"))

data = {"zt": ZT, "tiltMin": TILT_MIN, "tiltMax": TILT_MAX, "K": RATIO, "parts": []}
for name, shp, grp, rig in parts:
    pts, tris = shp.tessellate(0.02)
    data["parts"].append({"name": name, "group": grp, "rig": rig,
                          "pos": [round(c, 3) for p in pts for c in (p.x, p.y, p.z)],
                          "idx": [i for t in tris for i in t]})
with open(os.path.join(OUT, "micro_ptz_v4_parts.json"), "w") as f:
    json.dump(data, f, separators=(",", ":"))


# ============================================================ checks
def vol_common(a, b):
    if not a.BoundBox.intersect(b.BoundBox):
        return 0.0
    try:
        return a.common(b).Volume
    except Exception:
        return -1.0


def moved(shape, rig, pan_deg, tilt_deg):
    s = shape.copy()
    sp = rig.get("spin")
    if sp:
        a = sp.get("kP", 0) * pan_deg + sp.get("kT", 0) * tilt_deg
        s.rotate(V(sp["p"][0], sp["p"][1], 0), EZ, a)
    if rig.get("tilt"):
        s.rotate(APEX, EX, tilt_deg)
    if rig.get("pan"):
        s.rotate(V(0, 0, 0), EZ, pan_deg)
    return s


MESH = {("head_gear_48T", "bevel_pinion_24T")}
INTENDED = {("head_drum", "tilt_axle_L"), ("head_drum", "tilt_axle_R"), ("head_drum", "head_gear_48T"),
            ("head_gear_48T", "tilt_axle_R"), ("bevel_pinion_24T", "tilt_inner_shaft_d1.5")}


def pair_in(n1, n2, s):
    return (n1, n2) in s or (n2, n1) in s


report = ["== static interference (volume > 0.002 mm^3, FPC excluded) =="]
for i in range(len(parts)):
    for j in range(i + 1, len(parts)):
        n1, s1, g1, _ = parts[i]
        n2, s2, g2, _ = parts[j]
        if "fpc" in (g1, g2) or pair_in(n1, n2, INTENDED):
            continue
        v = vol_common(s1, s2)
        if v > 0.002 or v < 0:
            report.append("%-24s x %-24s %8.4f%s" % (n1, n2, v, "  (meshing pair)" if pair_in(n1, n2, MESH) else ""))

report += ["", "== tilt sweep (differential: pinion turns %.0f x tilt) ==" % RATIO]
near = ("head_drum", "sensor_module", "lens_barrel", "head_gear_48T", "tilt_axle_L", "tilt_axle_R",
        "bevel_pinion_24T", "yoke", "fpc_arm", "fpc_under_bar", "tilt_inner_shaft_d1.5", "pan_tube_OD3_ID2")
sel = [p for p in parts if p[0] in near]
for ang in sorted(set(list(range(TILT_MIN, TILT_MAX + 1, 15)) + [TILT_MAX])):
    hits, mesh = [], 0.0
    posed = [(n, moved(s, r, 0, ang), r) for n, s, g, r in sel]
    for i in range(len(posed)):
        for j in range(i + 1, len(posed)):
            n1, s1, r1 = posed[i]
            n2, s2, r2 = posed[j]
            if r1 is r2 or pair_in(n1, n2, INTENDED):
                continue
            v = vol_common(s1, s2)
            if pair_in(n1, n2, MESH):
                mesh = v
            elif v > 0.002:
                hits.append("%s/%s=%.3f" % (n1, n2, v))
    report.append("tilt %+4d (pinion %+5.0f) : %s   [gear overlap %.4f]" %
                  (ang, ang * RATIO, ", ".join(hits) if hits else "clear", mesh))

# engagement sanity check: shift the pinion by half a tooth -> teeth must collide (proves they interleave)
hg0 = [p[1] for p in parts if p[0] == "head_gear_48T"][0]
pg0 = [p[1] for p in parts if p[0] == "bevel_pinion_24T"][0].copy()
pg0.rotate(V(0, 0, 0), EZ, 180.0 / Z_PIN)
report.append("engagement check (pinion +half pitch): overlap %.4f mm^3 -> %s" %
              (vol_common(hg0, pg0), "teeth interleave" if vol_common(hg0, pg0) > 0.002 else "NOT ENGAGED"))

# field of view: lens glass (r1.3) -> frustum.  realistic 16:9 (H38/V30 deg incl. margin) and worst case 39 deg cone
report += ["", "== field of view vs head gear band / drum =="]
def frustum(hh, hv, L=12.0, w0=1.3):
    th, tv = math.tan(math.radians(hh)), math.tan(math.radians(hv))
    y0 = y_lens + 0.15
    Q = [V(sx_ * (w0 + L * th), y0 + L, ZT + sz_ * (w0 + L * tv)) for sx_, sz_ in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    q = [V(sx_ * w0, y0, ZT + sz_ * w0) for sx_, sz_ in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    return hexa(Q, q)
fovs = {"16:9 frustum H38/V30": frustum(38, 30),
        "39deg cone (diag, all directions)": Part.makeCone(1.3, 1.3 + 12 * math.tan(math.radians(39)), 12, V(0, y_lens + 0.15, ZT), EY)}
for nm in ("head_gear_48T", "head_drum"):
    shp = [p[1] for p in parts if p[0] == nm][0]
    for k, fv in fovs.items():
        v = vol_common(fv, shp)
        report.append("%-36s x %-14s %.4f mm^3 -> %s" % (k, nm, v, "clear" if v < 0.002 else "BLOCKED"))

report += ["", "== pan sweep (tilt 0): moving parts vs fixed parts =="]
fixed = [p for p in parts if p[3] is RIG_STATIC and p[2] != "fpc"]
moving = [p for p in parts if p[3] is not RIG_STATIC and p[2] != "fpc"]
for ang in range(0, 360, 30):
    hits = []
    for n1, s1, _, r1 in moving:
        s = moved(s1, r1, ang, 0)
        for n2, s2, _, _ in fixed:
            v = vol_common(s, s2)
            if v > 0.002:
                hits.append("%s/%s=%.3f" % (n1, n2, v))
    report.append("pan %3d : %s" % (ang, ", ".join(hits) if hits else "clear"))

report.append("")
for nm in ("head_drum", "head_gear_48T", "bevel_pinion_24T", "yoke"):
    b = [p[1] for p in parts if p[0] == nm][0].BoundBox
    report.append("%-18s x %.2f..%.2f  y %.2f..%.2f  z %.2f..%.2f" % (nm, b.XMin, b.XMax, b.YMin, b.YMax, b.ZMin, b.ZMax))
with open(os.path.join(OUT, "interference_v4.txt"), "w") as f:
    f.write("\n".join(report))
print("\n".join(report))
print("parts:", len(parts))
