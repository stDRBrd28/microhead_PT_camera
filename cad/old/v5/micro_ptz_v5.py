# -*- coding: utf-8 -*-
"""
micro PTZ camera head v5 - detail study of v4 (FreeCAD 0.18+ / Python 3.6)

Run (headless):
  "C:\\Program Files\\FreeCAD 0.18\\bin\\FreeCADCmd.exe" micro_ptz_v5.py

Outputs (OUT folder):
  micro_ptz_v5.step, stl_v5/*.stl, micro_ptz_v5_parts.json, interference_v5.txt

Head (gears hidden):
  * Tilt drive = FACE GEAR (40T, pitch radius 6.0) moulded into the head + standard 0.3M 14T brass SPUR
    pinion on the inner shaft (pan axis). Face-gear teeth are generated in this script by sweeping the
    pinion through the meshing motion (virtual hobbing).
  * The pinion runs inside a closed "keel" on the back/bottom of the head. Outside only a 2 mm slit
    for the phi1.5 shaft remains. No exposed teeth, no reachable nip.
  * tilt T = (S - P) / K, K = 40/14 = 2.857. Over T = -30..+90 deg, S-P spans 343 deg < 360,
    so absolute tilt is still decoded from the two base encoders.
  * Backlash: wave washer on the right axle pushes the head to -X = face teeth into the pinion.

Base (smaller):
  * Both motors on the X line: pan motor (+X) pinion UP -> tube 40T; tilt motor (-X) pinion DOWN ->
    inner-shaft 38T at the bottom. Their bodies overlap in height.
  * Pan angle via a 24T:24T idler (+Y) whose long shaft reaches the bottom. Both magnets end on ONE
    bottom PCB (inner shaft on-axis, idler at y = 7.2) together with the motor driver.

Coordinates [mm]: Z up = pan axis, X = tilt axis, camera looks toward +Y. Base top face z = 0.
"""
import os
import json
import math
import FreeCAD as App
import Part
from FreeCAD import Vector as V

OUT = os.environ.get("MICROPTZ_OUT", r"D:\Downloads\claude_microPTZ\cad\old\v5")

# ---------------------------------------------------------------- parameters
M = 0.3
SENSOR = (8.5, 3.5, 8.5)          # W(x) x D(y, without lens) x H(z)   ** measure **
LENS_R, LENS_L = 2.3, 1.5
HEAD_R, HEAD_HW = 5.6, 4.9
ZT = 10.8
FPC_W = 6.0                       #                                     ** measure **
TILT_MIN, TILT_MAX = -30, 90

Z_FACE, Z_PIN = 40, 14
K = Z_FACE / float(Z_PIN)         # 2.857
R_P = M * Z_PIN / 2.0             # 2.1  pinion pitch radius
PIN_W0, PIN_W1 = 5.55, 7.05       # pinion top / bottom, distance below the tilt axis
FACE_RHO = (5.6, 6.8)             # face-gear tooth band (pitch radius 6.0)
CAV_R, CAV_W0, CAV_W1, CAV_RHO = R_P + M + 0.3, PIN_W0 - 0.15, PIN_W1 + 0.3, 7.65
FIN_R, FIN_RHO = CAV_R + 0.75, 8.35
SLOT_HW = 1.05

ARM_L = (-7.2, -5.2)
ARM_R = (5.5, 6.7)
ARM_HW = 3.5
Z_BAR1 = ZT - FIN_RHO - 0.4
Z_BAR0 = Z_BAR1 - 1.4

A_PAN = 0.15 * (10 + 40)          # 7.5  pan motor (+X) -> tube 40T
A_TILT = 0.15 * (10 + 38)         # 7.2  tilt motor (-X) -> inner shaft 38T
A_IDL = 0.15 * (24 + 24)          # 7.2  pan encoder idler (+Y)
BASE_RI, BASE_RO, Z_BOT = 11.4, 12.4, -43.5
MOTOR_R, MOTOR_GH_L, MOTOR_CAN_L = 3.0, 10.0, 11.0

parts = []
RIG_STATIC = {}
RIG_PAN = {"pan": 1}
RIG_HEAD = {"pan": 1, "tilt": 1}
RIG_S = {"spin": {"ax": "z", "p": [0, 0], "kP": 1, "kT": K}}
RIG_PANPIN = {"spin": {"ax": "z", "p": [A_PAN, 0], "kP": -4}}
RIG_TILTPIN = {"spin": {"ax": "z", "p": [-A_TILT, 0], "kP": -3.8, "kT": -3.8 * K}}
RIG_IDLER = {"spin": {"ax": "z", "p": [0, A_IDL], "kP": -1}}


def add(name, shape, group, rig=RIG_STATIC):
    parts.append((name, shape, group, rig))


# ------------------------------------------------------------------ helpers
APEX = V(0, 0, ZT)
O = V(0, 0, 0)
EX, EY, EZ = V(1, 0, 0), V(0, 1, 0), V(0, 0, 1)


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
    if bore:
        s = s.cut(cyl(bore / 2.0, th + 0.2, (cx, cy, z0 - 0.1)))
    return s


def mesh_phase(z_driven, alpha):
    p = 2 * math.pi / z_driven
    return alpha + math.pi - 0.5 * p


def tri(a, b, c):
    return Part.Face(Part.makePolygon([a, b, c, a]))


def hexa(outer, inner):
    Q, q = outer, inner
    f = [tri(Q[0], Q[1], Q[2]), tri(Q[0], Q[2], Q[3]), tri(q[0], q[2], q[1]), tri(q[0], q[3], q[2])]
    for i in range(4):
        j = (i + 1) % 4
        f += [tri(Q[i], q[i], q[j]), tri(Q[i], q[j], Q[j])]
    s = Part.Solid(Part.Shell(f))
    if s.Volume < 0:
        s.reverse()
    return s


def frustum(hh, hv, L, w0, y0):
    th, tv = math.tan(math.radians(hh)), math.tan(math.radians(hv))
    sg = ((-1, -1), (1, -1), (1, 1), (-1, 1))
    Q = [V(a * (w0 + L * th), y0 + L, ZT + b * (w0 + L * tv)) for a, b in sg]
    q = [V(a * w0, y0, ZT + b * w0) for a, b in sg]
    return hexa(Q, q)


def sector_x(x0, x1, r0, r1, a0, a1):
    """Annular sector about the tilt axis; angles in deg from +Y toward +Z (head frame)."""
    pts = [V(x0, 0, ZT + r0), V(x1, 0, ZT + r0), V(x1, 0, ZT + r1), V(x0, 0, ZT + r1)]
    f = Part.Face(Part.makePolygon(pts + [pts[0]]))
    f.rotate(APEX, EX, a0 - 90.0)
    return f.revolve(APEX, EX, a1 - a0)


def swept_pin_cyl(r, w0, w1, n=24):
    """Exact swept volume (head frame) of a cylinder coaxial with the pinion over the tilt range:
    revolved profile |x|<=r, w0<=rho<=sqrt(w1^2+r^2-x^2) over the range + the two end poses."""
    pts = [V(-r, 0, ZT + w0), V(r, 0, ZT + w0)]
    for i in range(n + 1):
        x = r - 2 * r * i / float(n)
        pts.append(V(x, 0, ZT + math.sqrt(w1 * w1 + r * r - x * x)))
    f = Part.Face(Part.makePolygon(pts + [pts[0]]))
    f.rotate(APEX, EX, (270 - TILT_MAX) - 90.0)
    mid = f.revolve(APEX, EX, TILT_MAX - TILT_MIN)
    ends = []
    for t in (TILT_MIN, TILT_MAX):
        c = cyl(r, w1 - w0, (0, 0, ZT - w1))
        c.rotate(APEX, EX, -t)
        ends.append(c)
    return mid.fuse(ends).removeSplitter()


def frange(a, b, s):
    out, x = [], a
    while x <= b + 1e-9:
        out.append(x)
        x += s
    return out


# ======================================================= moving head (tilt)
sx, sy, sz = SENSOR
y_back, y_front = -sy / 2 - 0.75, sy / 2 - 0.75
y_lens = y_front + LENS_L
add("sensor_module", box(-sx / 2, sx / 2, y_back, y_front, ZT - sz / 2, ZT + sz / 2), "sensor", RIG_HEAD)
add("lens_barrel", cyl(LENS_R, LENS_L, (0, y_front, ZT), (0, 1, 0)), "lens", RIG_HEAD)
add("lens_glass", cyl(1.3, 0.15, (0, y_lens, ZT), (0, 1, 0)), "glass", RIG_HEAD)

drum = cyl(HEAD_R, 2 * HEAD_HW, (-HEAD_HW, 0, ZT), (1, 0, 0))
try:
    drum = drum.makeFillet(1.2, [e for e in drum.Edges if e.Curve.__class__.__name__ == "Circle"])
except Exception:
    pass
fin = swept_pin_cyl(FIN_R, 4.6, FIN_RHO + 0.6).common(cyl(FIN_RHO, 10, (-5, 0, ZT), (1, 0, 0)))
cavity = swept_pin_cyl(CAV_R, CAV_W0, CAV_W1).common(cyl(CAV_RHO, 10, (-5, 0, ZT), (1, 0, 0)))
slot = sector_x(-SLOT_HW, SLOT_HW, CAV_W1 - 0.5, FIN_RHO + 0.5, 270 - TILT_MAX - 8, 270 - TILT_MIN + 8)
window = frustum(40, 30, 6.0, 1.45, y_lens - 0.2)

head = drum.fuse(fin)
head = head.cut(box(-sx / 2 - 0.1, sx / 2 + 0.1, y_back - 0.1, y_front + 0.1, ZT - sz / 2 - 0.05, ZT + sz / 2 + 0.05))
head = head.cut(cyl(LENS_R + 0.15, LENS_L + 0.3, (0, y_front - 0.1, ZT), (0, 1, 0)))
head = head.cut(window)
head = head.cut(box(-HEAD_HW - 0.1, -sx / 2, y_back - 0.3, y_back - 0.05, ZT - FPC_W / 2, ZT + FPC_W / 2))
head = head.cut(cavity).cut(slot)
add("head_shell", head, "head", RIG_HEAD)

# face gear: blank on the right cavity wall, teeth generated by the pinion's meshing motion
pin_cutter = spur(Z_PIN, PIN_W1 - PIN_W0, 0, 0, 0, ZT - PIN_W1, 0.0)
# generate ONE tooth pitch (centred at the bottom, 270 deg) and pattern it: the meshing motion is periodic
# (head turns 360/Z_FACE while the pinion turns exactly one pinion pitch)
PITCH = 360.0 / Z_FACE
seg = sector_x(R_P - M, CAV_R + 0.05, FACE_RHO[0], FACE_RHO[1], 270 - PITCH / 2, 270 + PITCH / 2)
bb = seg.BoundBox
clip = box(bb.XMin - 0.05, bb.XMax + 0.05, bb.YMin - 0.05, bb.YMax + 0.05, bb.ZMin - 0.05, bb.ZMax + 0.05)
n_cut = 0
for t in frange(-40.0, 40.0, 0.8):
    c = pin_cutter.copy()
    c.rotate(O, EZ, K * t)
    c.rotate(APEX, EX, -t)
    if not c.BoundBox.intersect(bb):
        continue
    c = c.common(clip)
    if c.Volume < 1e-6 or c.common(seg).Volume < 1e-7:
        continue
    seg = seg.cut(c)
    n_cut += 1
segs = []
for k in range(-12, 6):
    c = seg.copy()
    c.rotate(APEX, EX, k * PITCH)
    segs.append(c)
face = segs[0].fuse(segs[1:]).removeSplitter()
face_raw_out = face.cut(drum.fuse(fin)).Volume
face = face.common(swept_pin_cyl(CAV_R + 0.06, CAV_W0, CAV_W1).common(cyl(CAV_RHO, 10, (-5, 0, ZT), (1, 0, 0))))   # keep the gear inside the pocket (+0.06 into the wall)
add("head_facegear_40T", face, "headgear", RIG_HEAD)

add("tilt_axle_L", cyl(0.5, 6.25 - (HEAD_HW - 0.3), (-6.25, 0, ZT), (1, 0, 0)), "steel", RIG_HEAD)
add("tilt_axle_R", cyl(0.5, 6.35 - (HEAD_HW - 0.3), (HEAD_HW - 0.3, 0, ZT), (1, 0, 0)), "steel", RIG_HEAD)
add("wave_washer", ring(1.4, 0.6, 0.45, (HEAD_HW + 0.05, 0, ZT), (1, 0, 0)), "spring", RIG_PAN)
add("fpc_head", box(-6.55, -sx / 2, y_back - 0.25, y_back - 0.08, ZT - FPC_W / 2, ZT + FPC_W / 2), "fpc", RIG_HEAD)

# pinion on the inner shaft (standard 0.3M 14T brass spur, face width 1.5)
add("pinion_14T", spur(Z_PIN, PIN_W1 - PIN_W0, 1.5, 0, 0, ZT - PIN_W1, 0.0), "brass", RIG_S)

# ================================================================== yoke (pan)
yoke = box(ARM_L[0], ARM_R[1], -ARM_HW, ARM_HW, Z_BAR0, Z_BAR1)
for a0, a1 in (ARM_L, ARM_R):
    yoke = yoke.fuse(box(a0, a1, -ARM_HW, ARM_HW, Z_BAR0, ZT)).fuse(cyl(ARM_HW, a1 - a0, (a0, 0, ZT), (1, 0, 0)))
CRADLE = (165.0, 298.0)   # yoke-frame angles; front end limited by the field of view at tilt -30
yoke = yoke.fuse(sector_x(-FIN_R - 0.5, FIN_R + 0.5, FIN_RHO + 0.3, FIN_RHO + 1.0, CRADLE[0], CRADLE[1]))
yoke = yoke.cut(cyl(0.55, 1.3, (-6.3, 0, ZT), (1, 0, 0))).cut(cyl(0.55, 1.0, (5.4, 0, ZT), (1, 0, 0)))
yoke = yoke.cut(cyl(0.8, 3.0, (0, 0, Z_BAR0 - 0.5)))
yoke = yoke.cut(cyl(1.5, 0.65, (0, 0, Z_BAR0 - 0.01)))
yoke = yoke.cut(box(-6.85, -6.45, -FPC_W / 2 - 0.15, FPC_W / 2 + 0.15, Z_BAR0 - 0.1, ZT + FPC_W / 2 + 0.15))
yoke = yoke.cut(box(-6.5, ARM_L[1] + 0.1, y_back - 0.35, y_back + 0.05, ZT - FPC_W / 2 - 0.1, ZT + FPC_W / 2 + 0.1))
yoke = yoke.cut(box(-6.85, -4.3, -FPC_W / 2 - 0.15, FPC_W / 2 + 0.15, Z_BAR0 - 0.1, Z_BAR0 + 0.35))
add("yoke", yoke, "yoke", RIG_PAN)
add("fpc_arm", box(-6.75, -6.55, -FPC_W / 2, FPC_W / 2, Z_BAR0 + 0.05, ZT + FPC_W / 2), "fpc", RIG_PAN)
add("fpc_in_bar", box(-6.75, -4.4, -FPC_W / 2, FPC_W / 2, Z_BAR0 + 0.05, Z_BAR0 + 0.25), "fpc", RIG_PAN)
add("fpc_drop", box(-4.6, -4.4, -FPC_W / 2, FPC_W / 2, -3.0, Z_BAR0 + 0.05), "fpc", RIG_PAN)

# ================================================================ base
Z_T40, Z_T24 = (-13.9, -12.4), (-15.7, -14.2)
Z_I38 = (-37.8, -36.3)
add("pan_tube_OD3_ID2", ring(1.5, 1.0, Z_BAR0 + 0.6 + 18.3, (0, 0, -18.3)), "brass", RIG_PAN)
add("bushing_top", ring(1.0, 0.75, 2.0, (0, 0, Z_BAR0 - 1.4)), "bearing", RIG_PAN)
add("bushing_bottom", ring(1.0, 0.75, 2.0, (0, 0, -18.3)), "bearing", RIG_PAN)
add("fpc_spool_hub", ring(3.5, 1.5, 6.7, (0, 0, -9.3)), "yoke", RIG_PAN)
for i, r in enumerate((4.2, 5.4, 6.6, 7.8)):
    add("fpc_clockspring_%d" % i, ring(r + 0.08, r - 0.08, FPC_W, (0, 0, -9.0)), "fpc")
add("fpc_exit", box(-0.1, 0.1, -BASE_RO - 0.5, -7.8, -9.0, -9.0 + FPC_W), "fpc")
add("bearing_tube_upper_MR63", ring(3.0, 1.5, 2.5, (0, 0, -12.0)), "bearing")
add("bearing_tube_lower_MR63", ring(3.0, 1.5, 2.5, (0, 0, -18.3)), "bearing")
add("gear_tube_40T", spur(40, 1.5, 3.0, 0, 0, Z_T40[0], 0.0), "brass", RIG_PAN)
add("gear_tube_24T", spur(24, 1.5, 3.0, 0, 0, Z_T24[0], math.pi / 2), "brass", RIG_PAN)

add("gear_idler_24T", spur(24, 1.5, 1.5, 0, A_IDL, Z_T24[0], mesh_phase(24, math.pi / 2)), "brass", RIG_IDLER)
add("idler_shaft", cyl(0.75, 38.0 - 9.6, (0, A_IDL, -38.0)), "steel", RIG_IDLER)
add("bearing_idler_upper_681X", ring(2.0, 0.75, 2.0, (0, A_IDL, -11.4)), "bearing")
add("bearing_idler_lower_681X", ring(2.0, 0.75, 2.0, (0, A_IDL, -36.1)), "bearing")
add("magnet_pan_3x1.5", cyl(1.5, 1.5, (0, A_IDL, -39.5)), "magnet", RIG_IDLER)

Z_SH1 = ZT - PIN_W0 - 0.1
add("tilt_inner_shaft_d1.5", cyl(0.75, Z_SH1 + 38.0, (0, 0, -38.0)), "steel", RIG_S)
add("gear_inner_38T", spur(38, 1.5, 1.5, 0, 0, Z_I38[0], math.pi), "brass", RIG_S)
add("bearing_inner_lower_681X", ring(2.0, 0.75, 2.0, (0, 0, -36.1)), "bearing")
add("magnet_S_3x1.5", cyl(1.5, 1.5, (0, 0, -39.5)), "magnet", RIG_S)

add("pcb_base", cyl(BASE_RI - 0.2, 0.8, (0, 0, -41.55)), "pcb")
add("chip_S_MT6701", box(-1.5, 1.5, -1.5, 1.5, -40.75, -40.0), "chip")
add("chip_pan_MT6701", box(-1.5, 1.5, A_IDL - 1.5, A_IDL + 1.5, -40.75, -40.0), "chip")
add("chip_DRV8833", box(-2.0, 2.0, -8.5, -4.5, -40.75, -39.85), "chip")


def gearmotor(prefix, x, z_top_body, flip, pin_z0, rig, phase, sleeve_z0):
    """flip=False: output shaft up (gearhead on top). flip=True: output shaft down."""
    z_bot = z_top_body - MOTOR_GH_L - MOTOR_CAN_L
    if not flip:
        add(prefix + "_gearhead", cyl(MOTOR_R, MOTOR_GH_L, (x, 0, z_top_body - MOTOR_GH_L)), "gearhead")
        add(prefix + "_motor", cyl(MOTOR_R, MOTOR_CAN_L, (x, 0, z_bot)), "motor")
        add(prefix + "_terminals", box(x - 0.4, x + 0.4, -1.5, 1.5, z_bot - 1.2, z_bot), "chip")
        add(prefix + "_shaft", cyl(0.75, 2.7, (x, 0, z_top_body)), "steel", rig)
    else:
        add(prefix + "_gearhead", cyl(MOTOR_R, MOTOR_GH_L, (x, 0, z_bot)), "gearhead")
        add(prefix + "_motor", cyl(MOTOR_R, MOTOR_CAN_L, (x, 0, z_bot + MOTOR_GH_L)), "motor")
        add(prefix + "_terminals", box(x - 0.4, x + 0.4, -1.5, 1.5, z_top_body, z_top_body + 1.2), "chip")
        add(prefix + "_shaft", cyl(0.75, 2.7, (x, 0, z_bot - 2.7)), "steel", rig)
    add(prefix + "_pinion_10T", spur(10, 1.5, 1.5, x, 0, pin_z0, phase), "brass", rig)
    add(prefix + "_sleeve", ring(3.6, 3.0, 6.0, (x, 0, sleeve_z0)), "sleeve")
    return ring(4.3, 3.6, 6.0, (x, 0, sleeve_z0)).fuse(
        box(min(x, math.copysign(BASE_RI, x)), max(x, math.copysign(BASE_RI, x)) + (0.5 if x > 0 else -0.5) * 0,
            -1.0, 1.0, sleeve_z0, sleeve_z0 + 6.0).cut(cyl(3.6, 6.2, (x, 0, sleeve_z0 - 0.1))))


clamp_p = gearmotor("pan", A_PAN, -14.4, False, Z_T40[0], RIG_PANPIN, mesh_phase(10, 0.0), -32.9)
clamp_t = gearmotor("tilt", -A_TILT, -14.4, True, Z_I38[0], RIG_TILTPIN, mesh_phase(10, math.pi), -24.9)

# housing: shell + mid plate + two bearing strips + motor clamps + PCB ledge
shell = cyl(BASE_RO, -Z_BOT, (0, 0, Z_BOT)).cut(cyl(BASE_RI, -Z_BOT - 2.0, (0, 0, Z_BOT + 1.0)))
shell = shell.cut(cyl(5.5, 1.2, (0, 0, -1.1)))
shell = shell.cut(box(-0.3, 0.3, -BASE_RO - 0.5, -BASE_RI + 0.5, -9.2, -2.8))
mid = cyl(BASE_RI, 1.2, (0, 0, -11.0)).fuse(cyl(3.8, 2.2, (0, 0, -12.0))).fuse(cyl(2.6, 1.6, (0, A_IDL, -11.4)))
mid = mid.cut(cyl(3.0, 3.0, (0, 0, -12.5))).cut(cyl(2.0, 3.0, (0, A_IDL, -12.0)))
strip1 = box(-2.5, 2.5, -BASE_RI, BASE_RI, -18.0, -16.6).fuse(cyl(3.8, 2.3, (0, 0, -18.3)))
strip1 = strip1.cut(cyl(3.0, 3.0, (0, 0, -18.8))).cut(cyl(0.95, 3.0, (0, A_IDL, -18.8)))
strip2 = box(-2.5, 2.5, -BASE_RI, BASE_RI, -35.9, -34.5).fuse(cyl(2.6, 2.0, (0, 0, -36.1))).fuse(cyl(2.6, 2.0, (0, A_IDL, -36.1)))
strip2 = strip2.cut(cyl(2.0, 3.0, (0, 0, -36.5))).cut(cyl(2.0, 3.0, (0, A_IDL, -36.5)))
ledge = ring(BASE_RI + 0.1, BASE_RI - 0.7, 0.95, (0, 0, -42.5))
housing = shell.fuse([mid, strip1, strip2, clamp_p, clamp_t, ledge])
add("base_housing", housing, "housing")

# =================================================================== export
doc = App.newDocument("microPTZ_v5")
objs = []
for name, shp, grp, rig in parts:
    o = doc.addObject("Part::Feature", name)
    o.Shape = shp
    o.Label = name
    objs.append(o)
doc.recompute()
import Import
Import.export(objs, os.path.join(OUT, "micro_ptz_v5.step"))

import MeshPart
os.makedirs(os.path.join(OUT, "stl_v5"), exist_ok=True)
for name, shp, grp, rig in parts:
    if name in ("base_housing", "yoke", "head_shell", "head_facegear_40T"):
        MeshPart.meshFromShape(Shape=shp, LinearDeflection=0.01, AngularDeflection=0.15).write(
            os.path.join(OUT, "stl_v5", name + ".stl"))

data = {"zt": ZT, "tiltMin": TILT_MIN, "tiltMax": TILT_MAX, "K": round(K, 3), "parts": []}
for name, shp, grp, rig in parts:
    pts, tris = shp.tessellate(0.02)
    data["parts"].append({"name": name, "group": grp, "rig": rig,
                          "pos": [round(c, 3) for p in pts for c in (p.x, p.y, p.z)],
                          "idx": [i for t in tris for i in t]})
with open(os.path.join(OUT, "micro_ptz_v5_parts.json"), "w") as f:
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
        s.rotate(O, EZ, pan_deg)
    return s


def pair_in(n1, n2, s):
    return (n1, n2) in s or (n2, n1) in s


MESH = {("head_facegear_40T", "pinion_14T")}
INTENDED = {("head_shell", "tilt_axle_L"), ("head_shell", "tilt_axle_R"), ("head_shell", "head_facegear_40T"),
            ("pinion_14T", "tilt_inner_shaft_d1.5")}
report = ["== static interference (volume > 0.002 mm^3, FPC excluded) =="]
for i in range(len(parts)):
    for j in range(i + 1, len(parts)):
        n1, s1, g1, _ = parts[i]
        n2, s2, g2, _ = parts[j]
        if "fpc" in (g1, g2) or pair_in(n1, n2, INTENDED):
            continue
        v = vol_common(s1, s2)
        if v > 0.002 or v < 0:
            report.append("%-26s x %-26s %8.4f%s" % (n1, n2, v, "  (meshing pair)" if pair_in(n1, n2, MESH) else ""))

report += ["", "== tilt sweep (pinion turns K = %.3f x tilt) ==" % K]
near = ("head_shell", "sensor_module", "lens_barrel", "head_facegear_40T", "tilt_axle_L", "tilt_axle_R",
        "wave_washer", "pinion_14T", "yoke", "fpc_arm", "fpc_in_bar", "tilt_inner_shaft_d1.5", "pan_tube_OD3_ID2")
sel = [p for p in parts if p[0] in near]
for ang in sorted(set(frange(TILT_MIN, TILT_MAX, 15) + [TILT_MAX])):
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
    report.append("tilt %+4.0f (pinion %+6.1f) : %s   [gear overlap %.4f]" %
                  (ang, ang * K, ", ".join(hits) if hits else "clear", mesh))

fg = [p[1] for p in parts if p[0] == "head_facegear_40T"][0]
pn = [p[1] for p in parts if p[0] == "pinion_14T"][0]
res = []
for ang in (-29.5, -0.5, 30.5, 60.5, 89.5):
    res.append("%.1f:%.4f" % (ang, vol_common(moved(fg, RIG_HEAD, 0, ang), moved(pn, RIG_S, 0, ang))))
report.append("mesh residual between generation steps (tilt: overlap mm^3) " + "  ".join(res))
p2 = pn.copy()
p2.rotate(O, EZ, 180.0 / Z_PIN)
v = vol_common(fg, p2)
report.append("engagement check (pinion +half pitch): overlap %.4f mm^3 -> %s" % (v, "teeth interleave" if v > 0.002 else "NOT ENGAGED"))

report += ["", "== head enclosure =="]
report.append("cavity outside the head body (exposed volume)  : %.4f mm^3" % cavity.cut(drum.fuse(fin)).Volume)
report.append("lens window tool x cavity (cavity opened?)    : %.4f mm^3" % vol_common(window, cavity))
report.append("face gear outside head body: before trim %.4f, after trim %.4f mm^3" % (face_raw_out, face.cut(drum.fuse(fin)).Volume))

report += ["", "== field of view: lens glass r1.3, frustum H37/V28 (16:9 and 4:3 of a 78 deg diag lens + margin) =="]
fov = frustum(37, 28, 12.0, 1.3, y_lens + 0.15)
for nm in ("head_shell", "head_facegear_40T"):
    shp = [p[1] for p in parts if p[0] == nm][0]
    v = vol_common(fov, shp)
    report.append("FOV x %-18s %.4f -> %s" % (nm, v, "clear" if v < 0.002 else "BLOCKED"))
fov_long = frustum(37, 28, 40.0, 1.3, y_lens + 0.15)
yk = [p[1] for p in parts if p[0] == "yoke"][0]
for ang in (-30, -25, -20, -15, -10, 0, 45, 90):
    f2 = fov_long.copy()
    f2.rotate(APEX, EX, ang)
    report.append("tilt %+4d : FOV x yoke %.3f   FOV x base housing %.3f mm^3" % (ang, vol_common(f2, yk), vol_common(f2, housing)))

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
for nm in ("head_shell", "head_facegear_40T", "pinion_14T", "yoke", "base_housing", "pcb_base"):
    b = [p[1] for p in parts if p[0] == nm][0].BoundBox
    report.append("%-18s x %.2f..%.2f  y %.2f..%.2f  z %.2f..%.2f" % (nm, b.XMin, b.XMax, b.YMin, b.YMax, b.ZMin, b.ZMax))
nteeth = len(face.Solids)
report.append("face gear volume %.3f mm^3, solids %d" % (face.Volume, nteeth))
with open(os.path.join(OUT, "interference_v5.txt"), "w") as f:
    f.write("\n".join(report))
print("\n".join(report))
print("parts:", len(parts))
