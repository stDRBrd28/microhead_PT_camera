# -*- coding: utf-8 -*-
"""
micro PTZ camera head v3 - coaxial differential tilt with a crown-gear sector (FreeCAD 0.18+ / Python 3.6)

Run (headless):
  "C:\\Program Files\\FreeCAD 0.18\\bin\\FreeCADCmd.exe" micro_ptz_v3.py

Outputs (OUT folder):
  micro_ptz_v3.step, stl_v3/*.stl, micro_ptz_v3_parts.json, interference_v3.txt

Concept:
  * A 0.3M 10T pinion sits on the right end of the phi1 tilt axle, just outside the head.
  * It meshes with a crown-gear SECTOR (54T equivalent, +-28 deg) that is coaxial with the pan axis.
  * Inner shaft = pan (carries the yoke). Outer tube = tilt input (carries web + skirt + crown sector).
  * tilt = K * (tube - pan), K = 54/10 = 5.4  ->  hold tilt while panning: tube = pan + tilt / K
  * Tilt angle is read directly on the tilt axle (magnet on the left axle end + small QFN angle sensor),
    so crown/pinion backlash is inside the control loop.

Coordinates [mm]: Z up = pan axis, X = tilt axis, camera looks toward +Y. Base top face z = 0.
"""
import os
import json
import math
import FreeCAD as App
import Part
from FreeCAD import Vector as V

OUT = os.environ.get("MICROPTZ_OUT", r"D:\Downloads\claude_microPTZ\cad\old\v3")

# ---------------------------------------------------------------- parameters
M = 0.3
SENSOR = (8.5, 3.5, 8.5)          # W(x) x D(y, without lens) x H(z)   ** measure **
LENS_R, LENS_L = 2.3, 1.5
HEAD_R, HEAD_HW = 6.0, 4.8
ZT = 11.5                         # tilt axis height above base top
FPC_W = 6.0                       #                                     ** measure **

Z_PIN, Z_CROWN = 10, 54
K = Z_CROWN / float(Z_PIN)        # 5.4
R_CROWN_IN, R_CROWN_OUT = 7.4, 8.8   # inner edge must clear the head when the sector swings +-tilt/K
R_SKIRT_OUT = 9.3
SECTOR_HALF = 28.0                # deg  = 90/K + ~11 (pinion engagement)
CROWN_PITCH_ANG = 360.0 / Z_CROWN # 7.5 deg
Z_CROWN_PITCH = ZT - M * Z_PIN / 2.0       # pinion pitch circle bottom
Z_CROWN_ROOT = Z_CROWN_PITCH - 1.25 * M
Z_CROWN_TIP = Z_CROWN_PITCH + M

ARM_L = (-6.7, -5.2)              # left arm x range
ARM_R = (5.1, 6.6)                # right arm x range (must stay inside R_CROWN_IN)
ARM_R_HW = 1.6                    # right arm half width (y)
Z_BAR0, Z_BAR1 = ZT - 8.0, ZT - 6.5
Z_WEB0, Z_WEB1 = ZT - 10.5, ZT - 9.5

A_TUBE = 0.15 * (10 + 60)         # 10.5 tilt-input motor (drives the tube 60T)
A_PAN = 0.15 * (10 + 40)          # 7.5  pan motor (drives the inner shaft 40T)
A_IDLER = 0.15 * (40 + 40)        # 12.0 tube encoder idler

BASE_R, BASE_WALL, BASE_BOTTOM = 21.0, 1.5, -47.5
MOTOR_R, MOTOR_GH_L, MOTOR_CAN_L = 3.0, 10.0, 11.0

parts = []

RIG_STATIC = {}
RIG_PAN = {"pan": 1}
RIG_HEAD = {"pan": 1, "tilt": 1}
RIG_TUBE = {"spin": {"ax": "z", "p": [0, 0], "kP": 1, "kT": 1 / K}}
RIG_TUBEPIN = {"spin": {"ax": "z", "p": [A_TUBE, 0], "kP": -6, "kT": -6 / K}}
RIG_IDLER = {"spin": {"ax": "z", "p": [0, A_IDLER], "kP": -1, "kT": -1 / K}}
RIG_PANPIN = {"spin": {"ax": "z", "p": [-A_PAN, 0], "kP": -4}}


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


def spur_x(z, th, bore, x0, yc, zc, phase=0.0):
    """Spur gear with axis +X. Local +x of the gear maps to global -Z."""
    s = spur(z, th, bore, 0, 0, 0, phase)
    s.rotate(V(0, 0, 0), V(0, 1, 0), 90)
    s.translate(V(x0, yc, zc))
    return s


def mesh_phase(z_driven, alpha):
    p = 2 * math.pi / z_driven
    return alpha + math.pi - 0.5 * p


def sector(r_in, r_out, a0, a1, z0, z1):
    """Annular sector about the Z axis, angles in degrees from +X."""
    body = cyl(r_out, z1 - z0, (0, 0, z0))
    if r_in > 0:
        body = body.cut(cyl(r_in, z1 - z0 + 0.2, (0, 0, z0 - 0.1)))
    R = r_out * 2.5
    pts = [V(0, 0, z0 - 0.1)]
    n = max(2, int(abs(a1 - a0) / 10) + 1)
    for i in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * i / n)
        pts.append(V(R * math.cos(a), R * math.sin(a), z0 - 0.1))
    wedge = Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, 0, z1 - z0 + 0.2))
    return body.common(wedge)


# ======================================================= moving head (tilt)
sx, sy, sz = SENSOR
y_back, y_front = -sy / 2 - 0.75, sy / 2 - 0.75
add("sensor_module", box(-sx / 2, sx / 2, y_back, y_front, ZT - sz / 2, ZT + sz / 2), "sensor", RIG_HEAD)
add("lens_barrel", cyl(LENS_R, LENS_L, (0, y_front, ZT), (0, 1, 0)), "lens", RIG_HEAD)
add("lens_glass", cyl(1.3, 0.15, (0, y_front + LENS_L, ZT), (0, 1, 0)), "glass", RIG_HEAD)

drum = cyl(HEAD_R, 2 * HEAD_HW, (-HEAD_HW, 0, ZT), (1, 0, 0))
try:
    drum = drum.makeFillet(1.2, [e for e in drum.Edges if e.Curve.__class__.__name__ == "Circle"])
except Exception:
    pass
drum = drum.cut(box(-sx / 2 - 0.1, sx / 2 + 0.1, y_back - 0.5, y_front + 0.1, ZT - sz / 2 - 0.1, ZT + sz / 2 + 0.1))
drum = drum.cut(cyl(LENS_R + 0.15, LENS_L + 0.3, (0, y_front - 0.1, ZT), (0, 1, 0)))
drum = drum.cut(Part.makeCone(LENS_R + 0.15, 5.6, HEAD_R - y_front - LENS_L + 0.3,
                              V(0, y_front + LENS_L - 0.2, ZT), V(0, 1, 0)))
drum = drum.cut(box(-HEAD_HW - 0.1, -sx / 2, y_back - 0.5, y_back - 0.1, ZT - FPC_W / 2, ZT + FPC_W / 2))
add("head_drum", drum, "head", RIG_HEAD)

X_AXLE_L = ARM_L[0] - 0.1
X_AXLE_R = R_CROWN_OUT + 0.15
add("tilt_axle_L", cyl(0.5, -HEAD_HW + 0.3 - X_AXLE_L, (X_AXLE_L, 0, ZT), (1, 0, 0)), "steel", RIG_HEAD)
add("tilt_axle_R", cyl(0.5, X_AXLE_R - HEAD_HW + 0.3, (HEAD_HW - 0.3, 0, ZT), (1, 0, 0)), "steel", RIG_HEAD)
add("tilt_pinion_10T", spur_x(Z_PIN, 1.5, 1.0, R_CROWN_IN, 0, ZT, 0.0), "brass", RIG_HEAD)
add("magnet_tilt_3x0.7", cyl(1.5, 0.7, (X_AXLE_L - 0.7, 0, ZT), (1, 0, 0)), "magnet", RIG_HEAD)
add("fpc_head", box(-9.5, -sx / 2, y_back - 0.4, y_back - 0.2, ZT - FPC_W / 2, ZT + FPC_W / 2), "fpc", RIG_HEAD)

# ================================================================== yoke (pan)
yoke = box(ARM_L[0], ARM_R[1], -ARM_R_HW, ARM_R_HW, Z_BAR0, Z_BAR1)
yoke = yoke.fuse(box(ARM_L[0], ARM_L[1], -3.0, 3.0, Z_BAR0, ZT + 3.0))
yoke = yoke.fuse(box(ARM_R[0], ARM_R[1], -ARM_R_HW, ARM_R_HW, Z_BAR0, ZT + 2.5))
yoke = yoke.fuse(box(-8.9, ARM_L[0], -2.2, 2.2, ZT + 1.9, ZT + 2.7))          # sensor bracket
yoke = yoke.cut(cyl(0.55, 30, (-15, 0, ZT), (1, 0, 0)))                         # axle bores
yoke = yoke.cut(cyl(0.75, 3.0, (0, 0, Z_BAR0 - 0.5)))                           # inner shaft
yoke = yoke.cut(box(ARM_L[0] - 0.1, ARM_L[1] + 0.1, y_back - 0.5, y_back - 0.1, ZT - FPC_W / 2 - 0.2, ZT + FPC_W / 2 + 0.2))
add("yoke", yoke, "yoke", RIG_PAN)
add("chip_tilt_QFN3x3", box(-8.9, -8.0, -1.5, 1.5, ZT - 1.5, ZT + 1.5), "chip", RIG_PAN)
add("flex_tilt_sensor", box(-9.1, -8.9, -2.2, 2.2, ZT - 2.2, ZT + 2.7), "pcb", RIG_PAN)

# camera FPC in the pan frame
add("fpc_arm", box(-9.5, -9.3, -FPC_W / 2, FPC_W / 2, 2.6, ZT + FPC_W / 2), "fpc", RIG_PAN)
add("fpc_neck", box(-9.5, -4.4, -FPC_W / 2, FPC_W / 2, 2.4, 2.6), "fpc", RIG_PAN)
add("fpc_drop", box(-4.6, -4.4, -FPC_W / 2, FPC_W / 2, -3.0, 2.6), "fpc", RIG_PAN)

# ================================================ tilt input: crown sector + web + tube
crown = sector(R_CROWN_IN, R_SKIRT_OUT, -SECTOR_HALF, SECTOR_HALF, ZT - 2.6, Z_CROWN_ROOT)
for k in range(-4, 4):
    tooth_pts = [V(R_CROWN_IN, -0.25, Z_CROWN_ROOT - 0.05), V(R_CROWN_IN, 0.25, Z_CROWN_ROOT - 0.05),
                 V(R_CROWN_IN, 0.10, Z_CROWN_TIP), V(R_CROWN_IN, -0.10, Z_CROWN_TIP)]
    tooth = Part.Face(Part.makePolygon(tooth_pts + [tooth_pts[0]])).extrude(V(R_CROWN_OUT - R_CROWN_IN, 0, 0))
    tooth.rotate(V(0, 0, 0), V(0, 0, 1), (k + 0.5) * CROWN_PITCH_ANG)
    crown = crown.fuse(tooth)
crown = crown.fuse(sector(R_CROWN_OUT, R_SKIRT_OUT, -SECTOR_HALF, SECTOR_HALF, Z_WEB1 - 0.01, ZT - 2.6 + 0.01))
crown = crown.fuse(sector(0, R_SKIRT_OUT, -SECTOR_HALF, SECTOR_HALF, Z_WEB0, Z_WEB1))
crown = crown.fuse(cyl(2.5, Z_WEB1 - Z_WEB0, (0, 0, Z_WEB0)))
crown = crown.cut(cyl(0.8, 5, (0, 0, Z_WEB0 - 1)))
add("crown_sector_54T", crown, "crown", RIG_TUBE)

Z_TUBE0 = -20.0
add("tilt_tube_OD3_ID2", ring(1.5, 1.0, Z_WEB0 - Z_TUBE0, (0, 0, Z_TUBE0)), "brass", RIG_TUBE)
add("bushing_top", ring(1.0, 0.75, 2.0, (0, 0, Z_WEB0 - 2.0)), "bearing", RIG_TUBE)
add("bushing_bottom", ring(1.0, 0.75, 2.0, (0, 0, Z_TUBE0)), "bearing", RIG_TUBE)
add("gear_tube_60T", spur(60, 1.5, 3.0, 0, 0, -14.5, 0.0), "brass", RIG_TUBE)
add("gear_tubeenc_40T", spur(40, 1.5, 3.0, 0, 0, -16.5, math.pi / 2), "brass", RIG_TUBE)

# clock spring (free spool riding on the tube, dragged by the FPC)
add("fpc_spool_free", ring(3.5, 1.55, 7.0, (0, 0, -9.5)), "yoke", RIG_PAN)
for i, r in enumerate((4.2, 5.4, 6.6, 7.8)):
    add("fpc_clockspring_%d" % i, ring(r + 0.08, r - 0.08, FPC_W, (0, 0, -9.0)), "fpc", RIG_STATIC)
add("fpc_exit", box(-0.1, 0.1, -24.0, -7.8, -9.0, -9.0 + FPC_W), "fpc", RIG_STATIC)
add("bearing_MR63_upper", ring(3.0, 1.5, 2.5, (0, 0, -12.5)), "bearing", RIG_STATIC)
add("bearing_MR63_lower", ring(3.0, 1.5, 2.5, (0, 0, -20.0)), "bearing", RIG_STATIC)

# ================================================================ pan: inner shaft
Z_SH0 = -24.8
add("pan_inner_shaft_d1.5", cyl(0.75, Z_BAR1 - Z_SH0, (0, 0, Z_SH0)), "steel", RIG_PAN)
add("gear_pan_40T", spur(40, 1.5, 1.5, 0, 0, -22.5, math.pi), "brass", RIG_PAN)
add("magnet_pan_6x2.5", cyl(3.0, 2.5, (0, 0, -27.3)), "magnet", RIG_PAN)
add("pcb_pan_AS5600", box(-4, 4, -4, 18.8, -29.7, -28.7), "pcb", RIG_STATIC)
add("chip_pan_AS5600", box(-2.5, 2.5, -2.0, 2.0, -28.7, -27.9), "chip", RIG_STATIC)

# tube encoder idler (reads tube angle for the differential feed-forward)
IY = A_IDLER
add("gear_idler_40T", spur(40, 1.5, 1.5, 0, IY, -16.5, mesh_phase(40, math.pi / 2)), "brass", RIG_IDLER)
add("idler_shaft", cyl(0.75, 4.3, (0, IY, -16.8)), "steel", RIG_IDLER)
add("magnet_tube_6x2.5", cyl(3.0, 2.5, (0, IY, -19.3)), "magnet", RIG_IDLER)
add("pcb_tube_AS5600", box(-4, 4, IY - 4, 18.8, -21.4, -20.4), "pcb", RIG_STATIC)
add("chip_tube_AS5600", box(-2.5, 2.5, IY - 2.0, IY + 2.0, -20.4, -19.8), "chip", RIG_STATIC)


def gearmotor(prefix, x, y, z_top_body, pin_z0, pin_rig, pin_phase):
    add(prefix + "_gearhead", cyl(MOTOR_R, MOTOR_GH_L, (x, y, z_top_body - MOTOR_GH_L)), "gearhead")
    z_can = z_top_body - MOTOR_GH_L - MOTOR_CAN_L
    add(prefix + "_motor", cyl(MOTOR_R, MOTOR_CAN_L, (x, y, z_can)), "motor")
    add(prefix + "_terminals", box(x - 1.5, x + 1.5, y - 0.4, y + 0.4, z_can - 1.2, z_can), "chip")
    add(prefix + "_shaft", cyl(0.75, 2.7, (x, y, z_top_body)), "steel", pin_rig)
    add(prefix + "_pinion_10T", spur(10, 1.5, 1.5, x, y, pin_z0, pin_phase), "brass", pin_rig)
    add(prefix + "_sleeve", ring(3.6, 3.0, 6.0, (x, y, z_can + 2.5)), "sleeve")


gearmotor("tiltin", A_TUBE, 0, -15.5, -14.5, RIG_TUBEPIN, mesh_phase(10, 0.0))
gearmotor("pan", -A_PAN, 0, -23.5, -22.5, RIG_PANPIN, mesh_phase(10, math.pi))

# ================================================================ housing
housing = cyl(BASE_R, -BASE_BOTTOM, (0, 0, BASE_BOTTOM))
housing = housing.cut(cyl(BASE_R - BASE_WALL, -BASE_BOTTOM - 2.0 - 1.5, (0, 0, BASE_BOTTOM + 1.5)))
housing = housing.cut(cyl(5.5, 3.0, (0, 0, -2.5)))
housing = housing.cut(box(-0.3, 0.3, -BASE_R - 1, -BASE_R + 2, -9.2, -9.0 + FPC_W + 0.2))
mid_plate = cyl(BASE_R - BASE_WALL, 2.5, (0, 0, -12.5)).cut(cyl(3.0, 3.0, (0, 0, -13))).cut(cyl(0.8, 3.0, (0, IY, -13)))
bracket = box(-3, 3, -(BASE_R - BASE_WALL), 0, -20.0, -17.5).fuse(cyl(4.0, 2.5, (0, 0, -20.0))).cut(cyl(3.0, 3.0, (0, 0, -20.5)))
holder1 = box(A_TUBE + 3.0, BASE_R - BASE_WALL, -2, 2, -32.0, -27.0).cut(cyl(3.6, 6, (A_TUBE, 0, -33)))
holder2 = box(-(BASE_R - BASE_WALL), -A_PAN - 3.0, -2, 2, -42.0, -37.0).cut(cyl(3.6, 6, (-A_PAN, 0, -43)))
housing = housing.fuse(mid_plate).fuse(bracket).fuse(holder1).fuse(holder2)
add("base_housing", housing, "housing")

# =================================================================== export
doc = App.newDocument("microPTZ_v3")
objs = []
for name, shp, grp, rig in parts:
    o = doc.addObject("Part::Feature", name)
    o.Shape = shp
    o.Label = name
    objs.append(o)
doc.recompute()
import Import
Import.export(objs, os.path.join(OUT, "micro_ptz_v3.step"))

import MeshPart
os.makedirs(os.path.join(OUT, "stl_v3"), exist_ok=True)
for name, shp, grp, rig in parts:
    if name in ("base_housing", "yoke", "head_drum", "crown_sector_54T"):
        MeshPart.meshFromShape(Shape=shp, LinearDeflection=0.02, AngularDeflection=0.2).write(
            os.path.join(OUT, "stl_v3", name + ".stl"))

data = {"zt": ZT, "tiltRange": 90, "K": K, "parts": []}
for name, shp, grp, rig in parts:
    pts, tris = shp.tessellate(0.02)
    data["parts"].append({"name": name, "group": grp, "rig": rig,
                          "pos": [round(c, 3) for p in pts for c in (p.x, p.y, p.z)],
                          "idx": [i for t in tris for i in t]})
with open(os.path.join(OUT, "micro_ptz_v3_parts.json"), "w") as f:
    json.dump(data, f, separators=(",", ":"))


# ============================================================ interference
def vol_common(a, b):
    if not a.BoundBox.intersect(b.BoundBox):
        return 0.0
    try:
        return a.common(b).Volume
    except Exception:
        return -1.0


def moved(shape, rig, pan_deg, tilt_deg):
    s = shape.copy()
    if rig.get("spin"):
        sp = rig["spin"]
        a = sp.get("kP", 0) * pan_deg + sp.get("kT", 0) * tilt_deg
        if sp["ax"] == "z":
            s.rotate(V(sp["p"][0], sp["p"][1], 0), V(0, 0, 1), a)
        else:
            s.rotate(V(0, sp["p"][0], sp["p"][1]), V(1, 0, 0), a)
    if rig.get("tilt"):
        s.rotate(V(0, 0, ZT), V(1, 0, 0), tilt_deg)
    if rig.get("pan"):
        s.rotate(V(0, 0, 0), V(0, 0, 1), pan_deg)
    return s


MESH_PAIRS = {("tilt_pinion_10T", "crown_sector_54T")}
INTENDED = {("head_drum", "tilt_axle_L"), ("head_drum", "tilt_axle_R"),
            ("tilt_axle_L", "magnet_tilt_3x0.7")}

report = ["== static interference (volume > 0.002 mm^3, FPC excluded) =="]
for i in range(len(parts)):
    for j in range(i + 1, len(parts)):
        n1, s1, g1, _ = parts[i]
        n2, s2, g2, _ = parts[j]
        if "fpc" in (g1, g2) or (n1, n2) in INTENDED or (n2, n1) in INTENDED:
            continue
        v = vol_common(s1, s2)
        if v > 0.002 or v < 0:
            tag = "  (meshing pair, simplified teeth)" if (n1, n2) in MESH_PAIRS or (n2, n1) in MESH_PAIRS else ""
            report.append("%-24s x %-24s %8.4f%s" % (n1, n2, v, tag))

report += ["", "== tilt sweep (differential: crown sector turns tilt/K) =="]
near = ("head_drum", "sensor_module", "lens_barrel", "tilt_pinion_10T", "magnet_tilt_3x0.7",
        "yoke", "chip_tilt_QFN3x3", "flex_tilt_sensor", "crown_sector_54T",
        "fpc_arm", "fpc_neck", "fpc_drop", "pan_inner_shaft_d1.5")
sel = [p for p in parts if p[0] in near]
for ang in range(-90, 91, 10):
    hits, mesh = [], 0.0
    posed = [(n, moved(s, r, 0, ang), r) for n, s, g, r in sel]
    for i in range(len(posed)):
        for j in range(i + 1, len(posed)):
            n1, s1, r1 = posed[i]
            n2, s2, r2 = posed[j]
            if r1 is r2 or (n1, n2) in INTENDED or (n2, n1) in INTENDED:
                continue
            v = vol_common(s1, s2)
            if (n1, n2) in MESH_PAIRS or (n2, n1) in MESH_PAIRS:
                mesh = v
            elif v > 0.002:
                hits.append("%s/%s=%.3f" % (n1, n2, v))
    report.append("tilt %+4d (crown %+6.2f deg) : %s   [pinion/crown overlap %.3f]" %
                  (ang, ang / K, ", ".join(hits) if hits else "clear", mesh))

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
for nm in ("head_drum", "yoke", "crown_sector_54T", "base_housing"):
    b = [p[1] for p in parts if p[0] == nm][0].BoundBox
    report.append("%-18s %.1f x %.1f x %.1f mm  (x %.1f..%.1f, z %.1f..%.1f)" %
                  (nm, b.XLength, b.YLength, b.ZLength, b.XMin, b.XMax, b.ZMin, b.ZMax))
with open(os.path.join(OUT, "interference_v3.txt"), "w") as f:
    f.write("\n".join(report))
print("\n".join(report))
print("parts:", len(parts))
