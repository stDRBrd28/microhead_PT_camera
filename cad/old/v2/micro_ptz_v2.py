# -*- coding: utf-8 -*-
"""
micro PTZ camera head v2 - tendon (cable) driven tilt, concept model (FreeCAD 0.18+ / Python 3.6)

Run (headless):
  "C:\\Program Files\\FreeCAD 0.18\\bin\\FreeCADCmd.exe" micro_ptz_v2.py

Outputs (OUT folder):
  micro_ptz_v2.step, stl_v2/*.stl, micro_ptz_v2_parts.json, interference_v2.txt

Concept:
  * No gears near the head. The head drum (r6) is the tilt pulley: two PE lines in two grooves,
    wound in opposite directions (antagonistic, pre-tensioned).
  * The lines run straight down to a capstan (r3, axis parallel to the tilt axis) in a carriage
    that rotates with pan, so the lines never twist and pan/tilt are decoupled.
  * Carriage carries: tilt gearmotor (horizontal) -> 10T:36T -> capstan, tilt AS5600 on the capstan
    shaft, pan gearmotor (vertical) whose 10T pinion walks around a fixed 70T gear.
  * Pan AS5600 sits on the pan axis below the carriage (fixed), camera FPC + motor/encoder wires
    pass to the housing through a clock spring below the carriage.

Coordinates [mm]: Z up = pan axis, X = tilt axis, camera looks toward +Y. Base top face z = 0.
"""
import os
import json
import math
import FreeCAD as App
import Part
from FreeCAD import Vector as V

OUT = os.environ.get("MICROPTZ_OUT", r"D:\Downloads\claude_microPTZ\cad\old\v2")

# ---------------------------------------------------------------- parameters
M = 0.3
SENSOR = (8.5, 3.5, 8.5)          # W(x) x D(y, without lens) x H(z)   ** measure **
LENS_R, LENS_L = 2.3, 1.5
HEAD_R, HEAD_HW = 6.0, 4.8        # head drum radius / half width
ZT = 9.0                          # tilt axis height above base top
FPC_W = 6.0                       # camera FPC width                    ** measure **

ARM_IN, ARM_OUT = 5.2, 6.7        # yoke arm inner / outer x
GROOVE_A, GROOVE_B = 2.0, 3.2     # x of the two line grooves
R_LINE_HEAD = 5.8                 # line radius on the head drum (groove bottom 5.7)
R_CAP = 3.0                       # capstan radius -> tilt ratio R_LINE_HEAD/R_CAP ~ 2
ZC = -10.5                        # capstan axis height
A_TILT = 0.15 * (10 + 36)         # 6.9  tilt pinion -> capstan gear
ZM = ZC - A_TILT                  # tilt motor axis height
A_PAN = 0.15 * (10 + 70)          # 12.0 pan pinion orbit radius around the fixed 70T

HOUSING_RI, HOUSING_WALL, BASE_BOTTOM = 16.0, 1.5, -47.5
CAR_R = 15.5                      # carriage plate radius
MOTOR_R, MOTOR_GH_L, MOTOR_CAN_L = 3.0, 10.0, 11.0

parts = []   # (name, shape, group, rig)

RIG_STATIC = {}
RIG_ROTOR = {"pan": 1}
RIG_HEAD = {"pan": 1, "tilt": 1}
TILT_RATIO = R_LINE_HEAD / R_CAP
RIG_CAPSTAN = {"pan": 1, "spin": {"ax": "x", "p": [0, ZC], "kT": TILT_RATIO}}
RIG_TILTPIN = {"pan": 1, "spin": {"ax": "x", "p": [0, ZM], "kT": -TILT_RATIO * 36 / 10.0}}
RIG_PANPIN = {"pan": 1, "spin": {"ax": "z", "p": [0, A_PAN], "kP": 70 / 10.0}}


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
    """Spur gear whose axis is +X. Local gear +x direction maps to global -Z."""
    s = spur(z, th, bore, 0, 0, 0, phase)
    s.rotate(V(0, 0, 0), V(0, 1, 0), 90)
    s.translate(V(x0, yc, zc))
    return s


def mesh_phase(z_driven, alpha):
    p = 2 * math.pi / z_driven
    return alpha + math.pi - 0.5 * p


def arc_band_x(xc, w, r_in, r_out, a0, a1, yc, zc):
    """Thin band around an X axis through (yc, zc), angles in deg from +Y toward +Z."""
    rng = ring(r_out, r_in, w, (xc - w / 2, yc, zc), (1, 0, 0))
    R = r_out * 2.5
    pts = [V(xc - w, yc, zc)]
    n = max(2, int(abs(a1 - a0) / 15) + 1)
    for i in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * i / n)
        pts.append(V(xc - w, yc + R * math.cos(a), zc + R * math.sin(a)))
    wedge = Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(2 * w, 0, 0))
    return rng.common(wedge)


def line(p1, p2, r=0.075):
    d = V(*p2) - V(*p1)
    return Part.makeCylinder(r, d.Length, V(*p1), d)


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
for xg in (GROOVE_A, GROOVE_B):   # line grooves, 0.5 wide x 0.3 deep
    drum = drum.cut(ring(HEAD_R + 0.2, HEAD_R - 0.3, 0.5, (xg - 0.25, 0, ZT), (1, 0, 0)))
add("head_drum", drum, "head", RIG_HEAD)
add("tilt_axle_L", cyl(0.5, ARM_OUT - HEAD_HW + 0.3, (-ARM_OUT, 0, ZT), (1, 0, 0)), "steel", RIG_HEAD)
add("tilt_axle_R", cyl(0.5, ARM_OUT - HEAD_HW + 0.3, (HEAD_HW - 0.3, 0, ZT), (1, 0, 0)), "steel", RIG_HEAD)
add("fpc_head", box(-ARM_OUT - 2.2, -sx / 2, y_back - 0.4, y_back - 0.2, ZT - FPC_W / 2, ZT + FPC_W / 2), "fpc", RIG_HEAD)

# ================================================================== yoke
Z_BAR0, Z_BAR1 = 1.0, 2.5
yoke = box(-ARM_OUT, ARM_OUT, -3.5, 3.5, Z_BAR0, Z_BAR1)
yoke = yoke.fuse(box(-ARM_OUT, -ARM_IN, -3.0, 3.0, Z_BAR0, ZT + 3.0))
yoke = yoke.fuse(box(ARM_IN, ARM_OUT, -3.0, 3.0, Z_BAR0, ZT + 3.0))
yoke = yoke.cut(cyl(0.55, 2 * ARM_OUT + 2, (-ARM_OUT - 1, 0, ZT), (1, 0, 0)))
yoke = yoke.cut(cyl(1.5, 3.0, (0, 0, Z_BAR0 - 0.5)))
yoke = yoke.cut(box(-ARM_OUT - 0.1, -ARM_IN + 0.1, y_back - 0.5, y_back - 0.1, ZT - FPC_W / 2 - 0.2, ZT + FPC_W / 2 + 0.2))
add("yoke", yoke, "yoke", RIG_ROTOR)

# ================================================================ tendons
add("line_A_on_head", arc_band_x(GROOVE_A, 0.15, 5.72, 5.87, 30, 180, 0, ZT), "line", RIG_ROTOR)
add("line_B_on_head", arc_band_x(GROOVE_B, 0.15, 5.72, 5.87, 0, 150, 0, ZT), "line", RIG_ROTOR)
add("line_A", line((GROOVE_A, -R_LINE_HEAD - 0.05, ZT - 0.2), (GROOVE_A, -R_CAP, ZC)), "line", RIG_ROTOR)
add("line_B", line((GROOVE_B, R_LINE_HEAD + 0.05, ZT - 0.2), (GROOVE_B, R_CAP, ZC)), "line", RIG_ROTOR)
add("line_A_on_capstan", arc_band_x(GROOVE_A, 0.15, 2.93, 3.08, 180, 300, 0, ZC), "line", RIG_ROTOR)
add("line_B_on_capstan", arc_band_x(GROOVE_B, 0.15, 2.93, 3.08, 240, 360, 0, ZC), "line", RIG_ROTOR)

# ================================================================ neck
add("neck_tube_OD3_ID2", ring(1.5, 1.0, Z_BAR0 + 0.6 + 4.5, (0, 0, -4.5)), "brass", RIG_ROTOR)

# camera FPC (rotor side)
add("fpc_arm", box(-ARM_OUT - 2.4, -ARM_OUT - 2.2, -FPC_W / 2, FPC_W / 2, 0.3, ZT + FPC_W / 2), "fpc", RIG_ROTOR)
add("fpc_neck", box(-ARM_OUT - 2.4, -4.4, -FPC_W / 2, FPC_W / 2, 0.1, 0.3), "fpc", RIG_ROTOR)
add("fpc_drop1", box(-4.6, -4.4, -FPC_W / 2, FPC_W / 2, -6.0, 0.3), "fpc", RIG_ROTOR)
add("fpc_shift", box(-7.3, -1.3, -9.8, -FPC_W / 2, -6.2, -6.0), "fpc", RIG_ROTOR)
add("fpc_drop2", box(-7.3, -1.3, -9.8, -9.6, -28.8, -6.0), "fpc", RIG_ROTOR)
add("fpc_to_spool", box(-7.3, -1.3, -9.8, -3.4, -29.0, -28.8), "fpc", RIG_ROTOR)

# ================================================================ carriage
Z_CT0, Z_CT1 = -4.5, -3.5         # carriage top plate
Z_CB0, Z_CB1 = -28.0, -27.0       # carriage bottom plate
car = cyl(CAR_R, Z_CT1 - Z_CT0, (0, 0, Z_CT0))
car = car.fuse(cyl(CAR_R, Z_CB1 - Z_CB0, (0, 0, Z_CB0)))
car = car.fuse(box(-11.0, -10.0, -5.0, 5.0, Z_CB1, Z_CT0))                       # wall 1
car = car.fuse(box(4.2, 4.8, -3.0, 3.0, Z_CB1, Z_CT0))                           # wall 2
car = car.fuse(box(10.0, 12.5, -3.0, 3.0, Z_CB1, ZM))                            # tilt motor cradle
car = car.fuse(box(-3.6, 3.6, 8.4, 15.0, Z_CB1, -20.0))                          # pan motor cradle
car = car.cut(cyl(MOTOR_R, 30, (-8.0, 0, ZM), (1, 0, 0)))                        # tilt motor
car = car.cut(cyl(MOTOR_R, 25, (0, A_PAN, Z_CB1 - 1)))                           # pan motor
car = car.cut(cyl(0.8, 2.0, (0, A_PAN, Z_CT0 - 0.5)))                            # pan motor shaft
car = car.cut(cyl(0.8, 20, (-12, 0, ZC), (1, 0, 0)))                             # capstan shaft
car = car.cut(cyl(1.5, 2.0, (0, 0, Z_CT0 - 0.5)))                                # neck tube
car = car.cut(cyl(1.5, 2.0, (0, 0, Z_CB0 - 0.5)))                                # pan shaft
for s in (-1, 1):                                                                 # line slots
    car = car.cut(box(1.5, 3.7, min(3.2 * s, 5.0 * s), max(3.2 * s, 5.0 * s), Z_CT0 - 0.5, Z_CT1 + 0.5))
car = car.cut(box(-4.8, -4.2, -3.2, 3.2, Z_CT0 - 0.5, Z_CT1 + 0.5))              # FPC slot top
car = car.cut(box(-7.5, -1.1, -10.0, -9.4, Z_CB0 - 0.5, Z_CB1 + 0.5))            # FPC slot bottom
add("carriage", car, "yoke", RIG_ROTOR)

# capstan + its gear, shaft, magnet
cap = cyl(2.9, 2.4, (1.4, 0, ZC), (1, 0, 0))
for xf in (1.2, 2.5, 3.8):
    cap = cap.fuse(cyl(3.5, 0.2, (xf, 0, ZC), (1, 0, 0)))
cap = cap.cut(cyl(0.75, 5, (0, 0, ZC), (1, 0, 0)))
add("capstan_r3", cap, "brass", RIG_CAPSTAN)
add("capstan_shaft", cyl(0.75, 5.3 + 10.5, (-10.5, 0, ZC), (1, 0, 0)), "steel", RIG_CAPSTAN)
add("gear_capstan_36T", spur_x(36, 1.5, 1.5, -9.0, 0, ZC, 0.0), "brass", RIG_CAPSTAN)
add("magnet_tilt_6x2.5", cyl(3.0, 2.5, (5.3, 0, ZC), (1, 0, 0)), "magnet", RIG_CAPSTAN)
add("chip_tilt_AS5600", box(8.3, 8.9, -2.5, 2.5, ZC - 2.0, ZC + 2.0), "chip", RIG_ROTOR)
add("pcb_tilt_AS5600", box(8.9, 9.7, -4.0, 4.0, -14.0, Z_CT0), "pcb", RIG_ROTOR)


# gearmotors
def gearmotor_z(prefix, x, y, z_body_top, rig_pin, pin_z0, pin_th, pin_phase, rig_body):
    add(prefix + "_gearhead", cyl(MOTOR_R, MOTOR_GH_L, (x, y, z_body_top - MOTOR_GH_L)), "gearhead", rig_body)
    zc = z_body_top - MOTOR_GH_L - MOTOR_CAN_L
    add(prefix + "_motor", cyl(MOTOR_R, MOTOR_CAN_L, (x, y, zc)), "motor", rig_body)
    add(prefix + "_terminals", box(x - 1.5, x + 1.5, y - 0.4, y + 0.4, zc - 1.2, zc), "chip", rig_body)
    add(prefix + "_shaft", cyl(0.75, pin_z0 + pin_th - z_body_top + 0.05, (x, y, z_body_top)), "steel", rig_pin)
    add(prefix + "_pinion_10T", spur(10, pin_th, 1.5, x, y, pin_z0, pin_phase), "brass", rig_pin)


# pan motor rides on the carriage, shaft up, pinion walks around the fixed 70T
gearmotor_z("pan", 0, A_PAN, Z_CT0, RIG_PANPIN, -3.0, 1.4, mesh_phase(10, math.pi / 2), RIG_ROTOR)

# tilt motor horizontal (+X body), output toward -X
x_out = -7.0
add("tilt_gearhead", cyl(MOTOR_R, MOTOR_GH_L, (x_out, 0, ZM), (1, 0, 0)), "gearhead", RIG_ROTOR)
add("tilt_motor", cyl(MOTOR_R, MOTOR_CAN_L, (x_out + MOTOR_GH_L, 0, ZM), (1, 0, 0)), "motor", RIG_ROTOR)
x_end = x_out + MOTOR_GH_L + MOTOR_CAN_L
add("tilt_terminals", box(x_end, x_end + 1.2, -0.4, 0.4, ZM - 1.5, ZM + 1.5), "chip", RIG_ROTOR)
add("tilt_shaft", cyl(0.75, 2.6, (-9.6, 0, ZM), (1, 0, 0)), "steel", RIG_TILTPIN)
add("tilt_pinion_10T", spur_x(10, 1.5, 1.5, -9.0, 0, ZM, mesh_phase(10, 0.0)), "brass", RIG_TILTPIN)

# pan shaft below the carriage, clock spring, pan encoder
add("pan_shaft_d3", cyl(1.5, Z_CB0 + 0.8 + 41.5, (0, 0, -41.5)), "steel", RIG_ROTOR)
add("fpc_spool_hub", ring(3.5, 1.5, 6.0, (0, 0, -35.0)), "yoke", RIG_ROTOR)
for i, r in enumerate((4.2, 5.4, 6.6, 7.8)):
    add("fpc_clockspring_%d" % i, ring(r + 0.08, r - 0.08, FPC_W, (0, 0, -35.0)), "fpc", RIG_STATIC)
add("fpc_exit", box(-0.1, 0.1, -HOUSING_RI - 1.8, -7.8, -35.0, -35.0 + FPC_W), "fpc", RIG_STATIC)
add("magnet_pan_6x2.5", cyl(3.0, 2.5, (0, 0, -44.0)), "magnet", RIG_ROTOR)
add("chip_pan_AS5600", box(-2.5, 2.5, -2.0, 2.0, -45.0, -44.5), "chip", RIG_STATIC)
add("pcb_pan_AS5600", box(-4, 4, -4, 15.5, -46.0, -45.0), "pcb", RIG_STATIC)
add("bearing_MR63_upper", ring(3.0, 1.5, 2.5, (0, 0, -38.0)), "bearing", RIG_STATIC)
add("bearing_MR63_lower", ring(3.0, 1.5, 2.5, (0, 0, -41.5)), "bearing", RIG_STATIC)

# fixed 70T (glued under the housing top plate, bore = top opening)
add("gear_fixed_70T", spur(70, 1.5, 15.0, 0, 0, -3.0, math.pi / 2), "brass", RIG_STATIC)

# ================================================================ housing
ro = HOUSING_RI + HOUSING_WALL
housing = cyl(ro, -BASE_BOTTOM, (0, 0, BASE_BOTTOM))
housing = housing.cut(cyl(HOUSING_RI, -BASE_BOTTOM - 1.5 - 1.5, (0, 0, BASE_BOTTOM + 1.5)))
housing = housing.cut(cyl(7.5, 3.0, (0, 0, -2.0)))
housing = housing.cut(box(-0.4, 0.4, -ro - 1, -HOUSING_RI + 0.5, -35.2, -35.0 + FPC_W + 0.2))
block = cyl(HOUSING_RI, 2.5, (0, 0, -38.0)).fuse(cyl(4.5, 3.5, (0, 0, -41.5))).cut(cyl(3.0, 8, (0, 0, -42)))
housing = housing.fuse(block)
add("base_housing", housing, "housing", RIG_STATIC)

# =================================================================== export
doc = App.newDocument("microPTZ_v2")
objs = []
for name, shp, grp, rig in parts:
    o = doc.addObject("Part::Feature", name)
    o.Shape = shp
    o.Label = name
    objs.append(o)
doc.recompute()
import Import
Import.export(objs, os.path.join(OUT, "micro_ptz_v2.step"))

import MeshPart
os.makedirs(os.path.join(OUT, "stl_v2"), exist_ok=True)
for name, shp, grp, rig in parts:
    if name in ("base_housing", "yoke", "head_drum", "carriage", "capstan_r3"):
        MeshPart.meshFromShape(Shape=shp, LinearDeflection=0.02, AngularDeflection=0.2).write(
            os.path.join(OUT, "stl_v2", name + ".stl"))

data = {"zt": ZT, "tiltRange": 80, "parts": []}
for name, shp, grp, rig in parts:
    pts, tris = shp.tessellate(0.02)
    data["parts"].append({"name": name, "group": grp, "rig": rig,
                          "pos": [round(c, 3) for p in pts for c in (p.x, p.y, p.z)],
                          "idx": [i for t in tris for i in t]})
with open(os.path.join(OUT, "micro_ptz_v2_parts.json"), "w") as f:
    json.dump(data, f, separators=(",", ":"))


# ============================================================ interference
def vol_common(a, b):
    if not a.BoundBox.intersect(b.BoundBox):
        return 0.0
    try:
        return a.common(b).Volume
    except Exception:
        return -1.0


INTENDED = {("head_drum", "tilt_axle_L"), ("head_drum", "tilt_axle_R")}
report = ["== static interference (volume > 0.002 mm^3, FPC excluded) =="]
for i in range(len(parts)):
    for j in range(i + 1, len(parts)):
        n1, s1, g1, _ = parts[i]
        n2, s2, g2, _ = parts[j]
        if "fpc" in (g1, g2) or (n1, n2) in INTENDED or (n2, n1) in INTENDED:
            continue
        v = vol_common(s1, s2)
        if v > 0.002 or v < 0:
            report.append("%-24s x %-24s %8.4f" % (n1, n2, v))

report += ["", "== tilt sweep: head vs yoke / lines =="]
head = [p for p in parts if p[3] is RIG_HEAD and p[2] != "fpc" and not p[0].startswith("tilt_axle")]
around = [p for p in parts if p[0] in ("yoke", "line_A", "line_B", "line_A_on_head", "line_B_on_head", "neck_tube_OD3_ID2")]
for ang in range(-80, 81, 10):
    hits = []
    for n1, s1, _, _ in head:
        s = s1.copy()
        s.rotate(V(0, 0, ZT), V(1, 0, 0), ang)
        for n2, s2, _, _ in around:
            v = vol_common(s, s2)
            if v > 0.002:
                hits.append("%s/%s=%.3f" % (n1, n2, v))
    report.append("tilt %+4d : %s" % (ang, ", ".join(hits) if hits else "clear"))

report += ["", "== pan sweep: rotating parts vs fixed parts =="]
fixed = [p for p in parts if p[3] is RIG_STATIC and p[2] != "fpc"]
rotating = [p for p in parts if p[3] is not RIG_STATIC and p[2] != "fpc"]
for ang in range(0, 360, 30):
    hits = []
    for n1, s1, _, _ in rotating:
        s = s1.copy()
        s.rotate(V(0, 0, 0), V(0, 0, 1), ang)
        for n2, s2, _, _ in fixed:
            if n1.startswith("pan_pinion") and n2 == "gear_fixed_70T":
                continue   # meshing pair (phase changes with rotation)
            v = vol_common(s, s2)
            if v > 0.002:
                hits.append("%s/%s=%.3f" % (n1, n2, v))
    report.append("pan %3d : %s" % (ang, ", ".join(hits) if hits else "clear"))

report.append("")
for nm in ("head_drum", "yoke", "carriage", "base_housing"):
    b = [p[1] for p in parts if p[0] == nm][0].BoundBox
    report.append("%-12s %.1f x %.1f x %.1f mm  (z %.1f..%.1f)" % (nm, b.XLength, b.YLength, b.ZLength, b.ZMin, b.ZMax))
with open(os.path.join(OUT, "interference_v2.txt"), "w") as f:
    f.write("\n".join(report))
print("\n".join(report))
print("parts:", len(parts))
