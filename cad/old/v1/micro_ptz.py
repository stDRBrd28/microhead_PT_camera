# -*- coding: utf-8 -*-
"""
micro PTZ camera head - concept model (FreeCAD 0.18+ / Python 3.6)

Run (headless):
  "C:\\Program Files\\FreeCAD 0.18\\bin\\FreeCADCmd.exe" micro_ptz.py

Outputs (same folder as OUT):
  micro_ptz.step       all parts as named solids
  stl/*.stl            printable parts (housing, yoke, head shell)
  micro_ptz_parts.json tessellated parts for viewer.html
  interference.txt     static interference + tilt sweep check

Coordinates [mm]: Z up = pan axis, X = tilt axis, camera looks toward +Y.
Base top face is z = 0.
"""
import os
import json
import math
import FreeCAD as App
import Part
from FreeCAD import Vector as V

OUT = os.environ.get("MICROPTZ_OUT", r"D:\Downloads\claude_microPTZ\cad\old\v1")

# ---------------------------------------------------------------- parameters
M = 0.3            # spur gear module
SENSOR = (8.5, 3.5, 8.5)   # sensor block W(x) x D(y, without lens) x H(z)  ** measure **
LENS_R, LENS_L = 2.3, 1.5  # lens barrel radius / protrusion
HEAD_R, HEAD_HW = 6.0, 4.8  # moving head drum radius / half width (x)
ZT = 14.6          # tilt axis height above base top
FPC_W = 6.0        # FPC width                               ** measure **

A_TRANSFER = 0.15 * (28 + 28)   # 8.4  countershaft offset (28T:28T)
A_PAN = 0.15 * (10 + 60)        # 10.5 pan motor offset  (10T:60T)
A_TILT = 0.15 * (10 + 40)       # 7.5  tilt motor offset (10T:40T)
A_IDLER = 0.15 * (40 + 40)      # 12.0 pan encoder idler (40T:40T)

BASE_R, BASE_WALL = 21.0, 1.5
BASE_BOTTOM = -47.5

MOTOR_R, MOTOR_GH_L, MOTOR_CAN_L = 3.0, 10.0, 11.0   # 6D x 21L gearmotor

parts = []   # (name, shape, group, rig)


def add(name, shape, group, rig="static"):
    parts.append((name, shape, group, rig))


# ------------------------------------------------------------------ helpers
def cyl(r, h, base, axis=(0, 0, 1)):
    return Part.makeCylinder(r, h, V(*base), V(*axis))


def ring(ro, ri, h, base, axis=(0, 0, 1)):
    return cyl(ro, h, base, axis).cut(cyl(ri, h + 0.2, _shift(base, axis, -0.1), axis))


def _shift(p, axis, d):
    return (p[0] + axis[0] * d, p[1] + axis[1] * d, p[2] + axis[2] * d)


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def spur(z, th, bore, cx, cy, z0, phase=0.0, m=M):
    """Simplified spur gear (trapezoid teeth) for visual / clearance study."""
    r = m * z / 2.0
    ra, rf = r + m, r - 1.25 * m
    p = 2 * math.pi / z
    pts = []
    for k in range(z):
        t = phase + k * p
        for rad, dt in ((rf, -0.27), (ra, -0.12), (ra, 0.12), (rf, 0.27)):
            a = t + dt * p
            pts.append(V(cx + rad * math.cos(a), cy + rad * math.sin(a), z0))
    face = Part.Face(Part.makePolygon(pts + [pts[0]]))
    s = face.extrude(V(0, 0, th))
    return s.cut(cyl(bore / 2.0, th + 0.2, (cx, cy, z0 - 0.1)))


def mesh_phase(z_driven, alpha):
    """Phase for a gear whose tooth gap must face direction alpha+pi."""
    p = 2 * math.pi / z_driven
    return alpha + math.pi - 0.5 * p


# ======================================================= moving head (tilt)
sx, sy, sz = SENSOR
sensor = box(-sx / 2, sx / 2, -sy / 2 - 0.75, sy / 2 - 0.75, ZT - sz / 2, ZT + sz / 2)
y_front = sy / 2 - 0.75
lens = cyl(LENS_R, LENS_L, (0, y_front, ZT), (0, 1, 0))
glass = cyl(1.3, 0.15, (0, y_front + LENS_L, ZT), (0, 1, 0))
add("sensor_module", sensor, "sensor", "head")
add("lens_barrel", lens, "lens", "head")
add("lens_glass", glass, "glass", "head")

drum = cyl(HEAD_R, 2 * HEAD_HW, (-HEAD_HW, 0, ZT), (1, 0, 0))
try:
    drum = drum.makeFillet(1.2, [e for e in drum.Edges if e.Curve.__class__.__name__ == "Circle"])
except Exception:
    pass
cavity = box(-sx / 2 - 0.1, sx / 2 + 0.1, -sy / 2 - 1.2, y_front + 0.1, ZT - sz / 2 - 0.1, ZT + sz / 2 + 0.1)
lens_bore = cyl(LENS_R + 0.15, LENS_L + 0.3, (0, y_front - 0.1, ZT), (0, 1, 0))
window = Part.makeCone(LENS_R + 0.15, 5.6, HEAD_R - y_front - LENS_L + 0.3,
                       V(0, y_front + LENS_L - 0.2, ZT), V(0, 1, 0))
fpc_slot_head = box(-HEAD_HW - 0.1, -sx / 2, -sy / 2 - 1.2, -sy / 2 - 0.6, ZT - FPC_W / 2, ZT + FPC_W / 2)
head_shell = drum.cut(cavity).cut(lens_bore).cut(window).cut(fpc_slot_head)
add("head_shell", head_shell, "head", "head")

# tilt axle stubs (fixed to head shell, run in yoke bushings)
add("tilt_axle_L", cyl(0.5, 8.2 - HEAD_HW + 0.3, (-8.2, 0, ZT), (1, 0, 0)), "steel", "head")
add("tilt_axle_R", cyl(0.5, 13.6 - HEAD_HW + 0.3, (HEAD_HW - 0.3, 0, ZT), (1, 0, 0)), "steel", "head")

# bevel pair 0.4M 12T 1:1 (apex at countershaft axis / tilt axis crossing)
XC = A_TRANSFER
bevel_axle = Part.makeCone(2.4, 1.4, 1.0, V(XC - 2.4, 0, ZT), V(1, 0, 0)).fuse(
    cyl(2.4, 0.3, (XC - 2.7, 0, ZT), (1, 0, 0))).cut(cyl(0.5, 2.0, (XC - 2.9, 0, ZT), (1, 0, 0)))
add("bevel_tilt_axle_12T", bevel_axle, "brass", "head")

# FPC inside head and through left arm (flexes with tilt)
add("fpc_head", box(-8.9, -sx / 2, -sy / 2 - 1.05, -sy / 2 - 0.85, ZT - FPC_W / 2, ZT + FPC_W / 2), "fpc", "head")

# ============================================================ yoke (pan rotor)
Z_BAR0, Z_BAR1 = ZT - 10.6, ZT - 6.8           # 4.0 .. 7.8
bar = box(-8.2, 13.6, -5.2, 5.2, Z_BAR0, Z_BAR1)
arm_L = box(-8.2, -6.6, -3.0, 3.0, Z_BAR0, ZT + 3.0)
arm_R = box(5.1, 13.6, -3.5, 3.5, Z_BAR0, ZT + 3.2)
yoke = bar.fuse(arm_L).fuse(arm_R)
yoke = yoke.cut(box(-4.9, 13.0, -4.7, 4.7, Z_BAR0 + 0.6, Z_BAR1 - 0.4))      # gear cavity
yoke = yoke.cut(box(5.6, 13.0, -2.9, 2.9, Z_BAR0 + 0.6, ZT + 2.6))           # bevel cavity
yoke = yoke.cut(cyl(0.55, 25, (-9, 0, ZT), (1, 0, 0)))                         # axle bores
yoke = yoke.cut(cyl(1.5, 1.0, (0, 0, Z_BAR0 - 0.2)))                           # pan tube
yoke = yoke.cut(box(-8.3, -6.5, -sy / 2 - 1.2, -sy / 2 - 0.6, ZT - FPC_W / 2 - 0.2, ZT + FPC_W / 2 + 0.2))  # FPC slot
add("yoke", yoke, "yoke", "pan")

# transfer gears 28T:28T
Z_TR = Z_BAR0 + 1.3
add("gear_transfer_in_28T", spur(28, 1.5, 1.5, 0, 0, Z_TR, 0.0), "brass", "inner")
add("gear_transfer_cs_28T", spur(28, 1.5, 1.0, XC, 0, Z_TR, mesh_phase(28, 0.0)), "brass", "counter")
cs_top = ZT - 1.4
add("countershaft", cyl(0.5, cs_top - Z_TR, (XC, 0, Z_TR)), "steel", "counter")
bevel_cs = Part.makeCone(2.4, 1.4, 1.0, V(XC, 0, ZT - 2.4), V(0, 0, 1)).fuse(
    cyl(2.4, 0.3, (XC, 0, ZT - 2.7))).cut(cyl(0.5, 2.0, (XC, 0, ZT - 2.9)))
add("bevel_countershaft_12T", bevel_cs, "brass", "counter")

# FPC outside the yoke, down to the base
add("fpc_arm", box(-9.1, -8.9, -FPC_W / 2, FPC_W / 2, 2.8, ZT + FPC_W / 2), "fpc", "pan")
add("fpc_neck", box(-9.1, -4.4, -FPC_W / 2, FPC_W / 2, 2.6, 2.8), "fpc", "pan")
add("fpc_drop", box(-4.6, -4.4, -FPC_W / 2, FPC_W / 2, -3.0, 2.8), "fpc", "pan")

# ============================================================== pan column
Z_TUBE0 = -20.0
add("pan_tube_OD3_ID2", ring(1.5, 1.0, Z_BAR0 + 0.6 - Z_TUBE0, (0, 0, Z_TUBE0)), "brass", "pan")
add("fpc_spool_hub", ring(3.5, 1.5, 7.0, (0, 0, -9.5)), "yoke", "pan")
for i, r in enumerate((4.2, 5.4, 6.6, 7.8)):
    add("fpc_clockspring_%d" % i, ring(r + 0.08, r - 0.08, FPC_W, (0, 0, -9.0)), "fpc", "static")
add("fpc_exit", box(-0.1, 0.1, -24.0, -7.8, -9.0, -9.0 + FPC_W), "fpc", "static")

add("bearing_MR63_upper", ring(3.0, 1.5, 2.5, (0, 0, -12.5)), "bearing", "static")
add("bearing_MR63_lower", ring(3.0, 1.5, 2.5, (0, 0, -20.0)), "bearing", "static")

add("gear_pan_60T", spur(60, 1.5, 3.0, 0, 0, -14.5, 0.0), "brass", "pan")
add("gear_panenc_40T", spur(40, 1.5, 3.0, 0, 0, -16.5, math.pi / 2), "brass", "pan")

# inner (tilt) shaft
Z_SH0 = -24.8   # shaft end glued on top of the magnet
add("inner_shaft_d1.5", cyl(0.75, Z_TR + 1.5 - Z_SH0, (0, 0, Z_SH0)), "steel", "inner")
add("gear_tilt_40T", spur(40, 1.5, 1.5, 0, 0, -22.5, math.pi), "brass", "inner")
add("magnet_tilt_6x2.5", cyl(3.0, 2.5, (0, 0, -27.3)), "magnet", "inner")
add("pcb_tilt_AS5600", box(-4, 4, -4, 18.8, -29.7, -28.7), "pcb", "static")
add("chip_tilt_AS5600", box(-2.5, 2.5, -2.0, 2.0, -28.7, -27.9), "chip", "static")

# pan encoder idler
IY = A_IDLER
add("gear_idler_40T", spur(40, 1.5, 1.5, 0, IY, -16.5, mesh_phase(40, math.pi / 2)), "brass", "idler")
add("idler_shaft", cyl(0.75, 4.3, (0, IY, -16.8)), "steel", "idler")
add("magnet_pan_6x2.5", cyl(3.0, 2.5, (0, IY, -19.3)), "magnet", "idler")
add("pcb_pan_AS5600", box(-4, 4, IY - 4, 18.8, -21.4, -20.4), "pcb", "static")
add("chip_pan_AS5600", box(-2.5, 2.5, IY - 2.0, IY + 2.0, -20.4, -19.8), "chip", "static")


# ================================================================== motors
def gearmotor(prefix, x, y, z_top_body, pin_z0, pin_rig, pin_phase):
    add(prefix + "_gearhead", cyl(MOTOR_R, MOTOR_GH_L, (x, y, z_top_body - MOTOR_GH_L)), "gearhead")
    z_can = z_top_body - MOTOR_GH_L - MOTOR_CAN_L
    add(prefix + "_motor", cyl(MOTOR_R, MOTOR_CAN_L, (x, y, z_can)), "motor")
    add(prefix + "_terminals", box(x - 1.5, x + 1.5, y - 0.4, y + 0.4, z_can - 1.2, z_can), "chip")
    add(prefix + "_shaft", cyl(0.75, 2.7, (x, y, z_top_body)), "steel", pin_rig)
    add(prefix + "_pinion_10T", spur(10, 1.5, 1.5, x, y, pin_z0, pin_phase), "brass", pin_rig)
    add(prefix + "_sleeve", ring(3.6, 3.0, 6.0, (x, y, z_can + 2.5)), "sleeve")


gearmotor("pan", A_PAN, 0, -15.5, -14.5, "panpin", mesh_phase(10, 0.0))
gearmotor("tilt", -A_TILT, 0, -23.5, -22.5, "tiltpin", mesh_phase(10, math.pi))

# ================================================================ housing
housing = cyl(BASE_R, -BASE_BOTTOM, (0, 0, BASE_BOTTOM))
housing = housing.cut(cyl(BASE_R - BASE_WALL, -BASE_BOTTOM - 2.0 - 1.5, (0, 0, BASE_BOTTOM + 1.5)))
housing = housing.cut(cyl(5.5, 3.0, (0, 0, -2.5)))                               # top opening
housing = housing.cut(box(-0.3, 0.3, -BASE_R - 1, -BASE_R + 2, -9.2, -9.0 + FPC_W + 0.2))  # FPC exit slit
mid_plate = cyl(BASE_R - BASE_WALL, 2.5, (0, 0, -12.5)).cut(cyl(3.0, 3.0, (0, 0, -13))).cut(
    cyl(0.8, 3.0, (0, IY, -13)))
bracket = box(-3, 3, -(BASE_R - BASE_WALL), 0, -20.0, -17.5).fuse(cyl(4.0, 2.5, (0, 0, -20.0))).cut(
    cyl(3.0, 3.0, (0, 0, -20.5)))
pan_holder = box(A_PAN + 3.0, BASE_R - BASE_WALL, -2, 2, -32.0, -27.0).cut(cyl(3.6, 6, (A_PAN, 0, -33)))
tilt_holder = box(-(BASE_R - BASE_WALL), -A_TILT - 3.0, -2, 2, -42.0, -37.0).cut(cyl(3.6, 6, (-A_TILT, 0, -43)))
housing = housing.fuse(mid_plate).fuse(bracket).fuse(pan_holder).fuse(tilt_holder)
add("base_housing", housing, "housing")

# =================================================================== export
doc = App.newDocument("microPTZ")
objs = []
for name, shp, grp, rig in parts:
    o = doc.addObject("Part::Feature", name)
    o.Shape = shp
    o.Label = name
    objs.append(o)
doc.recompute()

import Import
Import.export(objs, os.path.join(OUT, "micro_ptz.step"))

import MeshPart
os.makedirs(os.path.join(OUT, "stl"), exist_ok=True)
for name, shp, grp, rig in parts:
    if name in ("base_housing", "yoke", "head_shell"):
        m = MeshPart.meshFromShape(Shape=shp, LinearDeflection=0.02, AngularDeflection=0.2)
        m.write(os.path.join(OUT, "stl", name + ".stl"))

# tessellation for viewer
data = {"zt": ZT, "xc": XC, "a_pan": A_PAN, "a_tilt": A_TILT, "a_idler": A_IDLER, "parts": []}
for name, shp, grp, rig in parts:
    pts, tris = shp.tessellate(0.02)
    data["parts"].append({
        "name": name, "group": grp, "rig": rig,
        "pos": [round(c, 3) for p in pts for c in (p.x, p.y, p.z)],
        "idx": [i for t in tris for i in t],
    })
with open(os.path.join(OUT, "micro_ptz_parts.json"), "w") as f:
    json.dump(data, f, separators=(",", ":"))

# ============================================================ interference
report = []
INTENDED = {  # pairs that overlap on purpose (axle stubs pressed into the head shell)
    ("head_shell", "tilt_axle_L"), ("head_shell", "tilt_axle_R"),
}
skip_groups = {"fpc"}


def vol_common(a, b):
    if not a.BoundBox.intersect(b.BoundBox):
        return 0.0
    try:
        return a.common(b).Volume
    except Exception:
        return -1.0


report.append("== static interference (volume > 0.002 mm^3) ==")
for i in range(len(parts)):
    for j in range(i + 1, len(parts)):
        n1, s1, g1, _ = parts[i]
        n2, s2, g2, _ = parts[j]
        if g1 in skip_groups or g2 in skip_groups or (n1, n2) in INTENDED or (n2, n1) in INTENDED:
            continue
        v = vol_common(s1, s2)
        if v > 0.002 or v < 0:
            report.append("%-28s x %-28s %8.4f" % (n1, n2, v))

report.append("")
report.append("== tilt sweep: head vs yoke / drive parts ==")
moving = [p for p in parts if p[0] in ("head_shell", "sensor_module", "lens_barrel")]
fixed = [p for p in parts if p[0] in ("yoke", "bevel_countershaft_12T", "countershaft",
                                       "gear_transfer_in_28T", "gear_transfer_cs_28T")]
for ang in range(-90, 91, 15):
    hits = []
    for n1, s1, _, _ in moving:
        s = s1.copy()
        s.rotate(V(0, 0, ZT), V(1, 0, 0), ang)
        for n2, s2, _, _ in fixed:
            v = vol_common(s, s2)
            if v > 0.002:
                hits.append("%s/%s=%.3f" % (n1, n2, v))
    report.append("tilt %+4d deg : %s" % (ang, ", ".join(hits) if hits else "clear"))

bb = None
for name, shp, grp, rig in parts:
    bb = shp.BoundBox if bb is None else bb.united(shp.BoundBox)
report.append("")
report.append("overall bbox: x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f" %
              (bb.XMin, bb.XMax, bb.YMin, bb.YMax, bb.ZMin, bb.ZMax))
for nm in ("head_shell", "yoke", "base_housing"):
    b = [p[1] for p in parts if p[0] == nm][0].BoundBox
    report.append("%-12s %.1f x %.1f x %.1f mm" % (nm, b.XLength, b.YLength, b.ZLength))

with open(os.path.join(OUT, "interference.txt"), "w") as f:
    f.write("\n".join(report))
print("\n".join(report))
print("parts:", len(parts))
