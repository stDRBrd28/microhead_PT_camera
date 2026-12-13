# -*- coding: utf-8 -*-
"""
micro PTZ camera head v6 = v5 mechanism + control electronics (Pi Zero 2 W + RP2040-Zero HAT)
(FreeCAD 0.18+ / Python 3.6)

v6 changes to the v5 column (shared by all electronics variants):
  * motor driver moved to the HAT; the base sensor PCB becomes a stiffened FLEX board whose 10-line tail
    (motors 4 + 3V3/GND + 2x I2C) leaves through the floor, next to the camera FPC.
  * camera FPC no longer exits through the side wall: from the clock spring it runs down the inside wall
    (azimuth 225 deg) and leaves through the same floor slot -> the column is one self-contained module.
  * motor leads modelled (pan: straight down to the PCB, tilt: up, out to the wall, down).
Electronics: B2 only (tag "variant" = "V" in the JSON): Pi Zero 2 W + HAT stand upright behind the column,
  1/4"-20 tripod insert under the pan axis, power / LAN / debug USB on the +X side.  Layout data: hat_layout.py.

Run (headless):
  "C:\\Program Files\\FreeCAD 0.18\\bin\\FreeCADCmd.exe" micro_ptz_v6.py

Outputs (OUT folder):
  micro_ptz_v6_V.step, stl_v6/*.stl, micro_ptz_v6_parts.json, interference_v6.txt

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

OUT = os.environ.get("MICROPTZ_OUT", r"D:\Downloads\claude_microPTZ\cad")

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


def seg_box(p0, p1, wdir, width, t):
    """flat strip from p0 to p1; wdir = width direction (or 'h' = horizontal, perpendicular to the path)."""
    p0, p1 = V(*p0), V(*p1)
    d = p1 - p0
    L = d.Length
    d.normalize()
    wd = EZ.cross(d) if wdir == "h" else V(*wdir)
    wd = wd - d * wd.dot(d)
    wd.normalize()
    n = d.cross(wd)
    a = p0 - wd * (width / 2.0) - n * (t / 2.0)
    pts = [a, a + wd * width, a + wd * width + d * L, a + d * L, a]
    return Part.Face(Part.makePolygon(pts)).extrude(n * t)


def ribbon(pts, wdirs, width, t=0.12):
    if isinstance(wdirs, (str, tuple)):
        wdirs = [wdirs] * (len(pts) - 1)
    return Part.makeCompound([seg_box(pts[i], pts[i + 1], wdirs[i], width, t) for i in range(len(pts) - 1)])


def wire(pts, r=0.2):
    sh = []
    for i in range(len(pts) - 1):
        a, b = V(*pts[i]), V(*pts[i + 1])
        sh.append(Part.makeCylinder(r, (b - a).Length, a, b - a))
        if 0 < i:
            sh.append(Part.makeSphere(r, a))
    return Part.makeCompound(sh)


def plen(pts):
    return sum((V(*pts[i + 1]) - V(*pts[i])).Length for i in range(len(pts) - 1))


CAB_AZ = 225.0          # azimuth of the in-column cable run (between the tilt motor and the -Y strip ends)
NV = V(math.cos(math.radians(CAB_AZ)), math.sin(math.radians(CAB_AZ)), 0)
TV = V(-NV.y, NV.x, 0)


def P(r, s_, z):
    q = NV * r + TV * s_
    return (q.x, q.y, z)


def nbox(r0, r1, s0, s1, z0, z1):
    b = box(r0, r1, s0, s1, z0, z1)
    b.rotate(O, EZ, CAB_AZ)
    return b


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
R_CAM, R_TAIL, Z_UNDER = 10.8, 10.4, -43.6
CAM_COL = [P(7.9, 0, -6.0), P(R_CAM, 0, -6.0), P(R_CAM, 0, Z_UNDER)]
add("fpc_cam_column", Part.makeCompound([seg_box(CAM_COL[0], CAM_COL[1], (0, 0, 1), FPC_W, 0.12),
                                          seg_box(CAM_COL[1], CAM_COL[2], tuple(TV), FPC_W, 0.12)]), "fpc")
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

add("pcb_base", cyl(BASE_RI - 0.2, 0.8, (0, 0, -41.55)).cut(nbox(10.15, 12.0, -6, 6, -42, -40)), "pcb")
add("chip_S_MT6701", box(-1.5, 1.5, -1.5, 1.5, -40.75, -40.0), "chip")
add("chip_pan_MT6701", box(-1.5, 1.5, A_IDL - 1.5, A_IDL + 1.5, -40.75, -40.0), "chip")
TAIL_COL = [P(9.9, 0, -41.15), P(R_TAIL, 0, -41.15), P(R_TAIL, 0, Z_UNDER)]
add("flex_tail_column", ribbon(TAIL_COL, tuple(TV), 6.0, 0.12), "fpc")
# motor leads (pan: terminals at the bottom -> straight down; tilt: terminals on top -> out to the wall -> down)
for k, yy in enumerate((0.8, -0.8)):
    add("wire_pan_%d" % k, wire([(A_PAN, yy, -36.6), (A_PAN, yy, -40.75)]), "wire")
add("wire_tilt_0", wire([(-A_TILT, 0.8, -13.2), (-A_TILT, 0.8, -12.6), (-10.5, 3.6, -12.6), (-10.5, 3.6, -40.75)]), "wire")
add("wire_tilt_1", wire([(-A_TILT, -0.8, -13.2), (-A_TILT, -0.8, -12.0), (-10.1, 4.4, -12.0), (-10.1, 4.4, -40.75)]), "wire")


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
shell = shell.cut(nbox(10.0, 11.25, -3.4, 3.4, Z_BOT - 0.5, Z_BOT + 1.5))      # floor slot for FPC + flex tail
mid = cyl(BASE_RI, 1.2, (0, 0, -11.0)).fuse(cyl(3.8, 2.2, (0, 0, -12.0))).fuse(cyl(2.6, 1.6, (0, A_IDL, -11.4)))
mid = mid.cut(cyl(3.0, 3.0, (0, 0, -12.5))).cut(cyl(2.0, 3.0, (0, A_IDL, -12.0))).cut(nbox(10.4, 11.5, -3.4, 3.4, -11.5, -9.5))
strip1 = box(-2.5, 2.5, -BASE_RI, BASE_RI, -18.0, -16.6).fuse(cyl(3.8, 2.3, (0, 0, -18.3)))
strip1 = strip1.cut(cyl(3.0, 3.0, (0, 0, -18.8))).cut(cyl(0.95, 3.0, (0, A_IDL, -18.8)))
strip2 = box(-2.5, 2.5, -BASE_RI, BASE_RI, -35.9, -34.5).fuse(cyl(2.6, 2.0, (0, 0, -36.1))).fuse(cyl(2.6, 2.0, (0, A_IDL, -36.1)))
strip2 = strip2.cut(cyl(2.0, 3.0, (0, 0, -36.5))).cut(cyl(2.0, 3.0, (0, A_IDL, -36.5)))
ledge = ring(BASE_RI + 0.1, BASE_RI - 0.7, 0.95, (0, 0, -42.5)).cut(nbox(9.5, 12.0, -3.6, 3.6, -43, -41))
housing = shell.fuse([mid, strip1, strip2, clamp_p, clamp_t, ledge])
add("base_housing", housing, "housing")

# ================================================================ electronics (v6)
import sys
sys.path.insert(0, OUT)
import hat_layout as HL

VAR = {}            # part name -> variant ("V" = B2); missing = mechanism (shared)
ELEC_NOTES = []


def addv(variant, name, shape, group):
    add(name, shape, group)
    VAR[name] = variant


def rrect(x0, x1, y0, y1, r, z0, z1):
    s = box(x0 + r, x1 - r, y0, y1, z0, z1).fuse(box(x0, x1, y0 + r, y1 - r, z0, z1))
    for cx, cy in ((x0 + r, y0 + r), (x1 - r, y0 + r), (x0 + r, y1 - r), (x1 - r, y1 - r)):
        s = s.fuse(cyl(r, z1 - z0, (cx, cy, z0)))
    return s.removeSplitter()


def xf(shape, cols, t):
    (a, b, c) = cols
    m = App.Matrix(a[0], b[0], c[0], t[0], a[1], b[1], c[1], t[1], a[2], b[2], c[2], t[2], 0, 0, 0, 1)
    s = shape.copy()
    s.transformShape(m)
    return s


def xp(p, cols, t):
    (a, b, c) = cols
    return (t[0] + a[0] * p[0] + b[0] * p[1] + c[0] * p[2], t[1] + a[1] * p[0] + b[1] * p[1] + c[1] * p[2],
            t[2] + a[2] * p[0] + b[2] * p[1] + c[2] * p[2])


def holes_cut(s, w0, w1):
    for u, v in HL.HOLES:
        s = s.cut(cyl(HL.HOLE_D / 2, w1 - w0 + 0.2, (u, v, w0 - 0.1)))
    return s


# ---- the stack in its own frame (u, v, w)
STACK = [("hat_pcb", holes_cut(rrect(0, HL.PCB_U, 0, HL.PCB_V, 3.0, HL.W_HAT0, HL.W_HAT1), HL.W_HAT0, HL.W_HAT1), "pcb"),
         ("pi_pcb", holes_cut(rrect(0, HL.PCB_U, 0, HL.PCB_V, 3.0, HL.W_PI0, HL.W_PI1), HL.W_PI0, HL.W_PI1), "pipcb"),
         ("hdr_spacer", box(*(HL.HDR_SPACER + (HL.W_PI1, HL.W_HAT0))), "conn"),
         ("hdr_pins", Part.makeCompound([box(u - 0.32, u + 0.32, v - 0.32, v + 0.32, HL.W_PI0 - 1.0, HL.W_HAT1 + 1.0)
                                         for u, v in (HL.header_pin_uv(n) for n in range(1, HL.HDR_PINS + 1))]), "pins")]
for r, lab, u, v in HL.POGO:
    STACK.append(("pogo_" + r, cyl(0.6, HL.W_HAT0 - HL.W_PI1, (u, v, HL.W_PI1)), "steel"))
STYLE_MAP = {"conn": "conn", "chip": "chip", "cap": "cap", "module": "module", "isp": "isp"}
for r, lab, st, u0, u1, v0, v1, w0, w1 in HL.HAT + HL.PI:
    STACK.append((("hat_" if not r.startswith("PI_") else "") + r, box(u0, u1, v0, v1, w0, w1), STYLE_MAP[st]))
ISPS = [(r, box(a0, a1, b0, b1, c0, c1), STYLE_MAP[st]) for r, lab, st, a0, a1, b0, b1, c0, c1 in HL.ISP]
ISP_SOCK = [x for x in HL.ISP if x[0] == "ISP_sh5"][0]


def place_stack(vr, cols, t):
    for n, shp, g in STACK:
        addv(vr, "%s_%s" % (vr, n), xf(shp, cols, t), g)


def place_isp(vr, cols, t):
    for n, shp, g in ISPS:
        addv(vr, "%s_%s" % (vr, n), xf(shp, cols, t), g)


def hole_posts(vr, cols, t, w_from, w_to, which=None):
    out = []
    for i, (u, v) in enumerate(HL.HOLES):
        if which is None or i in which:
            a, b = xp((u, v, w_from), cols, t), xp((u, v, w_to), cols, t)
            d = V(*b) - V(*a)
            out.append(Part.makeCylinder(1.25, d.Length, V(*a), d))
    return out


def j3_entry(cols, t):        # middle of the FFC connector's opening (the v0 side, faces -v), on the HAT surface
    j = [x for x in HL.HAT if x[0] == "J3"][0]
    return xp(((j[3] + j[4]) / 2, j[5] - 0.3, 0.6), cols, t)


def j2_entry(cols, t):
    j = [x for x in HL.HAT if x[0] == "J2"][0]
    return xp(((j[3] + j[4]) / 2, j[5] - 0.3, 1.5), cols, t)


CAB = {}                       # variant -> {cable: polyline length}
COL_CAM = plen(CAM_COL)
COL_TAIL = plen(TAIL_COL)
UNDER_C = P(R_CAM, 0, Z_UNDER)
UNDER_T = P(R_TAIL, 0, Z_UNDER)

WALL = 1.2


def hull2d(pts):
    pts = sorted(set(pts))
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and (lo[-1][0] - lo[-2][0]) * (p[1] - lo[-2][1]) - (lo[-1][1] - lo[-2][1]) * (p[0] - lo[-2][0]) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and (hi[-1][0] - hi[-2][0]) * (p[1] - hi[-2][1]) - (hi[-1][1] - hi[-2][1]) * (p[0] - hi[-2][0]) <= 0:
            hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]


# ------------------------------------------------------------- V (B2) : stack upright behind the column, tripod mount
CV = ((0, 0, -1), (-1, 0, 0), (0, 1, 0))     # u -> down (J1 at the top), v -> -x, w -> +y (HAT parts face the column)
ZV_SURF = -11.2                              # top surface of the rear block; only the column rises above it
YV, ZV_TOP = -17.9, ZV_SURF - 1.9
T_V = (15.0, YV, ZV_TOP)
place_stack("V", CV, T_V)
CIV = ((1, 0, 0), (0, 0, -1), (0, 1, 0))     # ISP under the column: a -> +x, b -> down (MIPI edge up), c -> +y
TIV = (-13.5, -12.3, -45.0)
place_isp("V", CIV, TIV)
ZV_FLOOR = ZV_TOP - 66.0 - 0.3               # microSD end (u = 66) + clearance
ZV_BOT = ZV_FLOOR - WALL
VC = ((14.6, -24.0), (-14.6, -24.0), (14.6, -13.0), (-14.6, -13.0))


def vshape(r_front, r_corner, z0, z1, n=96):
    pts = []
    for i in range(n):
        a = 2 * math.pi * i / n
        pts.append((round(r_front * math.cos(a), 5), round(r_front * math.sin(a), 5)))
        for cx, cy in VC:
            pts.append((round(cx + r_corner * math.cos(a), 5), round(cy + r_corner * math.sin(a), 5)))
    h = hull2d(pts)
    f = Part.Face(Part.makePolygon([V(x, y, z0) for x, y in h] + [V(h[0][0], h[0][1], z0)]))
    return f.extrude(V(0, 0, z1 - z0))


encl_v = vshape(BASE_RO + 1.25, 3.0, ZV_BOT, ZV_SURF).cut(vshape(BASE_RO + 0.05, 1.8, ZV_FLOOR, ZV_SURF - WALL))
encl_v = encl_v.cut(cyl(BASE_RO + 0.2, 3.0, (0, 0, ZV_SURF - 2.0)))                           # column passes through
seat = ring(BASE_RO + 0.1, BASE_RI, 1.0, (0, 0, Z_BOT - 1.0))                                   # ledge under the column rim
encl_v = encl_v.fuse(seat.cut(cyl(20, 3, (0, 0, Z_BOT - 2)).common(nbox(0, 20, -9.0, 9.0, Z_BOT - 2, Z_BOT + 1))))
encl_v = encl_v.fuse(hole_posts("V", CV, T_V, HL.W_PI0, -7.9 - 0.5))
TRI_R_INS, TRI_R_BOSS, TRI_H = 4.6, 6.5, 9.5                                                    # 1/4"-20 heat-set insert, OD 9.2
encl_v = encl_v.fuse(cyl(TRI_R_BOSS, TRI_H + 0.1, (0, 0, ZV_FLOOR - 0.1)))
encl_v = encl_v.cut(cyl(TRI_R_INS, TRI_H + WALL - 0.5, (0, 0, ZV_BOT - 0.1)))
X_OUT = 14.6 + 3.0                           # flat +X side of the case


def side_port(u0, u1, w0, w1, hole_m, pocket_m, depth=0.7):
    """+X side opening for a HAT connector spanning u0..u1 (z) and w0..w1 (y): through hole + outside pocket
    so that the plug overmold gets close to the receptacle face."""
    zc, yc = ZV_TOP - (u0 + u1) / 2, YV + (w0 + w1) / 2
    hz, hy = (u1 - u0) / 2, (w1 - w0) / 2
    hole = box(X_OUT - 2.0, X_OUT + 0.3, yc - hy - hole_m, yc + hy + hole_m, zc - hz - hole_m, zc + hz + hole_m)
    pocket = box(X_OUT - depth, X_OUT + 0.3, yc - hy - pocket_m, yc + hy + pocket_m, zc - hz - pocket_m, zc + hz + pocket_m)
    return hole.fuse(pocket), (zc, yc, hz, hy)


PORTS = {}
for ref, hm, pm in (("J1", 0.45, 2.0), ("J4", 0.45, 2.0), ("U1b", 0.45, 1.6)):
    c = [x for x in HL.HAT if x[0] == ref][0]
    w0 = c[7] if ref != "U1b" else c[7]
    cut, PORTS[ref] = side_port(c[3], c[4], c[7], c[8], hm, pm)
    encl_v = encl_v.cut(cut)
encl_v = encl_v.cut(box(-6.6, 6.6, YV - 6.3, YV - 3.7, ZV_BOT - 0.3, ZV_FLOOR + 0.3))            # microSD (bottom)
addv("V", "V_enclosure_B2", encl_v, "encl")
addv("V", "V_tripod_insert_1/4-20", ring(TRI_R_INS, 3.175, 8.0, (0, 0, ZV_BOT + 0.3)), "brass")
camv = [UNDER_C, (UNDER_C[0], UNDER_C[1], -43.9), (0.0, -10.3, -43.9), (0.0, -10.3, -45.0)]
addv("V", "V_fpc_cam", ribbon(camv, [tuple(TV), "h", (1, 0, 0)], FPC_W), "fpc")
j3 = j3_entry(CV, T_V)
tailv = [UNDER_T, (UNDER_T[0], UNDER_T[1], -44.3), (j3[0], -13.05, -44.3), (j3[0], -13.05, j3[2])]
addv("V", "V_flex_tail", ribbon(tailv, [tuple(TV), "h", (1, 0, 0)], 6.0), "fpc")
so = xp(((ISP_SOCK[3] + ISP_SOCK[4]) / 2, (ISP_SOCK[5] + ISP_SOCK[6]) / 2, 2.5), CIV, TIV)
j2 = j2_entry(CV, T_V)
usbv = [(12.9, so[1], so[2]), (12.9, so[1], -44.25), (12.9, -13.05, -44.25), (12.9, -13.05, j2[2]), (j2[0], -13.05, j2[2])]
addv("V", "V_cable_cam_usb", ribbon(usbv, [(0, 1, 0), "h", (1, 0, 0), (0, 0, 1)], 5.0, 0.6), "cable")
CAB["V"] = {"cam": COL_CAM + plen(camv), "tail": COL_TAIL + plen(tailv), "usb": plen(usbv)}

# removable cap for the RP2040 debug USB-C (flange in the pocket + plug into the hole); remove it for debugging
zc, yc, hz, hy = PORTS["U1b"]
cap = box(X_OUT - 0.7, X_OUT, yc - hy - 1.55, yc + hy + 1.55, zc - hz - 1.55, zc + hz + 1.55).fuse(
    box(X_OUT - 1.15, X_OUT - 0.7, yc - hy - 0.4, yc + hy + 0.4, zc - hz - 0.4, zc + hz + 0.4))
addv("V", "V_cap_rp2040_usb", cap, "cap_part")

ENCL = {"V": encl_v}


# =================================================================== export
doc = App.newDocument("microPTZ_v6")
objs = []
for name, shp, grp, rig in parts:
    o = doc.addObject("Part::Feature", name)
    o.Shape = shp
    o.Label = name
    objs.append((name, o))
doc.recompute()
import Import
for vr in ("V",):
    Import.export([o for n, o in objs if VAR.get(n, vr) == vr], os.path.join(OUT, "micro_ptz_v6_%s.step" % vr))

import MeshPart
os.makedirs(os.path.join(OUT, "stl_v6"), exist_ok=True)
for name, shp, grp, rig in parts:
    if name in ("base_housing", "yoke", "head_shell", "head_facegear_40T", "pcb_base") or grp in ("encl", "cap_part"):
        MeshPart.meshFromShape(Shape=shp, LinearDeflection=0.01, AngularDeflection=0.15).write(
            os.path.join(OUT, "stl_v6", name + ".stl"))

data = {"zt": ZT, "tiltMin": TILT_MIN, "tiltMax": TILT_MAX, "K": round(K, 3), "parts": []}
for name, shp, grp, rig in parts:
    pts, tris = shp.tessellate(0.02 if name not in VAR else 0.05)
    data["parts"].append({"name": name, "group": grp, "rig": rig, "variant": VAR.get(name, ""),
                          "pos": [round(c, 3) for p in pts for c in (p.x, p.y, p.z)],
                          "idx": [i for t in tris for i in t]})
with open(os.path.join(OUT, "micro_ptz_v6_parts.json"), "w") as f:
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
        if "fpc" in (g1, g2) or "pins" in (g1, g2) or pair_in(n1, n2, INTENDED):
            continue
        if n1 in VAR and n2 in VAR and VAR[n1] != VAR[n2]:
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
report += ["", "== electronics variants =="]
fov_l = frustum(37, 28, 60.0, 1.3, y_lens + 0.15)
for vr in ("V",):
    bb = ENCL[vr].BoundBox
    report.append("%s enclosure  x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f  (%.1f x %.1f, base height %.1f mm, head top %.1f mm)" %
                  (vr, bb.XMin, bb.XMax, bb.YMin, bb.YMax, bb.ZMin, bb.ZMax, bb.XLength, bb.YLength, -bb.ZMin,
                   -bb.ZMin + 16.4))
    obst = housing.fuse(ENCL[vr])
    worst = []
    for pa in range(0, 360, 30):
        lim = None
        for ta in range(-30, 35, 5):
            f2 = fov_l.copy()
            f2.rotate(APEX, EX, ta)
            f2.rotate(O, EZ, pa)
            if vol_common(f2, obst) < 0.01:
                lim = ta
                break
        worst.append("%d:%s" % (pa, lim))
    report.append("   lowest tilt with a clear frame (60 mm frustum, column + enclosure) per pan angle: " + " ".join(worst))
    c = CAB[vr]
    report.append("   cable runs (polyline): camera MIPI FPC column %.0f + %.0f below = %.0f mm after the clock spring; "
                  "sensor flex tail %.0f mm; camera USB cable %.0f mm" % (COL_CAM, c["cam"] - COL_CAM, c["cam"], c["tail"], c["usb"]))
head_fpc = (ZT + FPC_W / 2 - Z_BAR0) + (6.75 - 4.4) + (Z_BAR0 + 0.05 + 3.0) + 2 * math.pi * (4.2 + 5.4 + 6.6 + 7.8) + 6.0
report.append("camera FPC head -> clock spring exit (arm, bar, drop, 4-turn spring, head side) approx %.0f mm" % head_fpc)
with open(os.path.join(OUT, "interference_v6.txt"), "w") as f:
    f.write("\n".join(report))
print("\n".join(report))
print("parts:", len(parts))
