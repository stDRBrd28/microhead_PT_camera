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

r2 (assembly review): v6 as first drawn could not be put together (head, base column and case were closed
one-piece shells). r2 keeps the outer size and splits them:
  * head = left / right halves on the pan plane x = 0 (sensor and pinion go in from the seam; the face gear is
    part of the right half); 1x M1.2 screw + 2 dowel pins.
  * tilt axles are pushed in from outside through the arms; the left arm carries the FPC in an open channel that
    a glued cover closes. The FPC spool hub is part of the yoke (longer glue joint for the pan tube).
  * base column = two half shells split on x = 0 (all shafts lie on that plane); motors slide in from below
    through the floor; bearings and sensor PCB are trapped by lips; 3x M1.4 screws, hidden inside the case.
  * case = front body + back cover. 4x M2.5 screws clamp cover / Pi / spacers / HAT / body in one go.
    The column is held by 2x M2 screws from behind.

r3 (camera flex): r2 drew the flex as pieces that did not connect and needed about 230 mm. The real one is 6 mm wide and
90 mm long, so its route was designed first and the parts around it (outer size of the case unchanged):
  * the flex leaves the bottom edge of the module (r4; r3 assumed the side edge): hairpin, up behind the module, one fold to the
    left, one fold down. A module with the flex at the top is mounted upside down and the picture turned 180 deg in software.
  * lane for the flex on the left of the head, beside the keel: the head is 15.3 mm wide, the sensor is on the pan axis,
    0.4 mm above the tilt axis. The flex loops freely about the tilt axis there; no channel or cover on the arm any more.
  * the yoke has a round disc that closes the top of the column; the flex goes through it and is folded under it.
  * pan loop = one U-shaped loop in the chamber (was: 4-turn spring). +-170 deg kept.
  * the ISP board stands right behind the column (was: below it), so the flex leaves the column at z = -14.
  * pan loop 28.5 mm (r3: 36); 26 to 36 mm works, which takes up the tolerance of the flex length.
  Loop shapes: fpc_path.py -> fpc_path.json.

r5 (real camera module, from its drawing): 12.5 x 12.5 LED plate with four IR LEDs (1.65 high) in front of an 8.5 x 8.5 x 5.3 camera
body; the flex leaves the bottom edge of the body at its back; ISP board 26 x 14 with the flex connector 3.8 mm off its middle.
  * the LEDs lie flush with the open front of the head; a separate dark ring with two wings, pushed in from the front, is meant to
    keep their light out of the lens. It also holds the module and ties the two head halves together.
  * a cap closes the back of the flex lane; without it the 12.6 mm wide end of the flex passes straight through the left half.
  * the head grew (diameter 17.4, 20.7 long) but stays inside the circle of the column; the arms are cut to that circle.
  * drive: 48T face gear, 16T pinion (K = 3 exactly; was 40T / 14T, 2.857); tilt axis 1.2 mm higher.
  * tilt range -20..+90 (was -30): further down the pinion would sit in front of the LEDs, and the base fills the picture there anyway.
  * the flex end is a 12.6 mm wide stiffened tab: it goes edge-on through the slot in the yoke disc.
  * flex length counted from the camera body to the edge of the ISP board. The pan loop takes 24 to 38 mm, so 90 mm and the
    95.75 mm of the drawing both fit.

r6 (flex over the top): the flex leaves the TOP edge of the module (the module is mounted upside down, the picture is turned 180 deg in
software), passes back through a groove in the top of the head and is taped to the back of the yoke.
  * no creased folds any more: two loosely rolled 90 deg turns (radius 0.8) inside the pan chamber, neither of them moves.
  * the head lost the flex lane and its cap and is 15.6 wide (was 20.7); the yoke arms moved in with it.
  * between head and yoke the flex hangs free: slack rises above and behind the head and does not rub when tilting.
  * a plug in the yoke disc closes the notch the flex is laid into from behind. Nothing has to be threaded over the wide end of the flex.
  * tilt range -20..+75 (was +90): the picture still reaches past straight down when the camera hangs from a ceiling.

Head (gears hidden):
  * Tilt drive = FACE GEAR (48T, pitch radius 7.2) moulded into the head + standard 0.3M 16T brass SPUR
    pinion on the inner shaft (pan axis). Face-gear teeth are generated in this script by sweeping the
    pinion through the meshing motion (virtual hobbing).
  * The pinion runs inside a closed "keel" on the back/bottom of the head. Outside only a 2 mm slit
    for the phi1.5 shaft remains. No exposed teeth, no reachable nip.
  * tilt T = (S - P) / K, K = 48/16 = 3. Over T = -20..+75 deg, S-P spans 285 deg < 360,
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
CAM = (8.5, 5.3, 8.5)             # camera body W(x) x D(y) x H(z), from the drawing (depth +-0.2)
PLATE, PLATE_R, PLATE_T = 12.5, 2.2, 0.15   # LED plate, flush with the front of the camera body (corner radius and thickness scaled from the drawing)
LED_H, LED_C, LED_A, LED_B = 1.65, 4.4, 3.0, 2.2   # IR LEDs: height, centre (+-x, +-z), size along / across the corner (scaled from the drawing)
APEX_D, PUPIL_R = 1.3, 0.9        # the 78 deg cone starts 1.3 behind the front of the module; f 3.57 / F2.0
SX0, SY0, SZ0 = 0.0, 1.9, 1.05     # module: SY0 = front face, SZ0 = optical axis above the tilt axis
HEAD_R, HEAD_XL, HEAD_XR = 8.7, -7.9, 7.7
FPC_L = 90.0                      # camera flex, user's figure (6 x 90); the drawing gives 95.75 from the camera body to the ISP board
FPC_L_DRW = 95.75
ZT = 12.0
FPC_W = 6.0                       # measured
TILT_MIN, TILT_MAX = -20, 75

Z_FACE, Z_PIN = 48, 16
K = Z_FACE / float(Z_PIN)         # 3.0
R_P = M * Z_PIN / 2.0             # 2.4  pinion pitch radius
PIN_W0, PIN_W1 = 6.75, 8.25       # pinion top / bottom, distance below the tilt axis
FACE_RHO = (6.8, 8.0)             # face-gear tooth band (pitch radius 7.2)
CAV_R, CAV_W0, CAV_W1, CAV_RHO = R_P + M + 0.3, PIN_W0 - 0.15, PIN_W1 + 0.3, 8.9
FIN_R, FIN_RHO = CAV_R + 0.6, 9.55
SLOT_HW = 1.05

ARM_L, ARM_R = (-10.05, -8.3), (8.35, 10.1)
ARM_HW = 3.4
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
sx, sy, sz = CAM
y_front, y_back = SY0, SY0 - sy
ZC = ZT + SZ0                     # optical axis
y_led = y_front + LED_H           # front of the LEDs


def rbox_y(w, r, y0, y1):
    """Rounded square, side w, on the optical axis, from y0 to y1."""
    h = w / 2.0
    b = box(-h + r, h - r, y0, y1, ZC - h, ZC + h).fuse(box(-h, h, y0, y1, ZC - h + r, ZC + h - r))
    for a_ in (-1, 1):
        for b_ in (-1, 1):
            b = b.fuse(cyl(r, y1 - y0, (a_ * (h - r), y0, ZC + b_ * (h - r)), (0, 1, 0)))
    return b.removeSplitter()


cam_body = box(-sx / 2, sx / 2, y_back, y_front, ZC - sz / 2, ZC + sz / 2).fuse(rbox_y(PLATE, PLATE_R, y_front - PLATE_T, y_front)).removeSplitter()
cam_body = cam_body.cut(cyl(3.0, 0.6, (0, y_front - 0.6, ZC), (0, 1, 0)))
add("sensor_module", cam_body, "sensor", RIG_HEAD)
add("lens_barrel", ring(3.0, 1.65, 0.4, (0, y_front - 0.6, ZC), (0, 1, 0)), "lens", RIG_HEAD)
add("lens_glass", cyl(1.65, 0.3, (0, y_front - 0.6, ZC), (0, 1, 0)), "glass", RIG_HEAD)
LEDS = []
for i, (a_, b_) in enumerate(((-1, 1), (1, 1), (1, -1), (-1, -1))):
    q = box(-LED_A / 2, LED_A / 2, y_front, y_led, -LED_B / 2, LED_B / 2)
    q.rotate(O, EY, 45.0 if a_ * b_ > 0 else -45.0)
    q.translate(V(a_ * LED_C, 0, ZC + b_ * LED_C))
    LEDS.append(q)
    add("ir_led_%d" % i, q, "led", RIG_HEAD)

Y_FACE = y_led + 0.1               # flat front of the head: LEDs 0.1 mm behind it
drum = cyl(HEAD_R, HEAD_XR - HEAD_XL, (HEAD_XL, 0, ZT), (1, 0, 0))
drum = drum.makeFillet(1.6, [e for e in drum.Edges if e.Curve.__class__.__name__ == "Circle"])
drum = drum.cut(box(-20, 20, Y_FACE, 20, ZT - 20, ZT + 20))
fin = swept_pin_cyl(FIN_R, 4.6, FIN_RHO + 0.6).common(cyl(FIN_RHO, 10, (-5, 0, ZT), (1, 0, 0)))
cavity = swept_pin_cyl(CAV_R, CAV_W0, CAV_W1).common(cyl(CAV_RHO, 10, (-5, 0, ZT), (1, 0, 0)))
slot = sector_x(-SLOT_HW, SLOT_HW, CAV_W1 - 0.5, FIN_RHO + 0.5, 270 - TILT_MAX - 8, 270 - TILT_MIN + 8)

FRONT_W = PLATE + 0.2
front_open = rbox_y(FRONT_W, PLATE_R, y_front - PLATE_T - 0.15, Y_FACE + 1)
head = drum.cut(front_open).fuse(fin)                             # the fin may reach up in front of the plate's lower edge, not into the LEDs
# module: camera body and LED plate; the front stays open over the whole plate
head = head.cut(box(-sx / 2 - 0.1, sx / 2 + 0.1, y_back - 0.2, y_front, ZC - sz / 2 - 0.1, ZC + sz / 2 + 0.1))
head = head.cut(rbox_y(FRONT_W, PLATE_R, y_front - PLATE_T - 0.15, y_led + 0.02))
# light ring: separate part, pushed in from the front after the halves are closed; its wings sit in notches left and right
RING_RO, RING_R0, RING_R1 = 4.7, 3.1, 3.8
WING, WING_X = 1.4, 7.1                                           # half height, reach
bezel = ring(RING_RO, 2.0, Y_FACE - y_front, (0, y_front, ZC), (0, 1, 0)).fuse(
    [box(RING_RO - 0.6, WING_X, y_front, Y_FACE, ZC - WING, ZC + WING), box(-WING_X, -RING_RO + 0.6, y_front, Y_FACE, ZC - WING, ZC + WING)])
bezel = bezel.cut(Part.makeCone(RING_R0, RING_R1 + (RING_R1 - RING_R0) * 0.2, (Y_FACE - y_front) * 1.2, V(0, y_front, ZC), V(0, 1, 0))).removeSplitter()
head = head.cut(cyl(RING_RO + 0.1, 12, (0, y_front, ZC), (0, 1, 0)))        # way in for the ring, and the field of view past the fin
head = head.cut(Part.makeCone(PUPIL_R + 0.25 + APEX_D * 0.81, PUPIL_R + 0.25 + (APEX_D + 12) * 0.81, 12, V(0, y_front, ZC), V(0, 1, 0)))
head = head.cut(box(-WING_X - 0.05, WING_X + 0.05, y_front, Y_FACE + 1, ZC - WING - 0.05, ZC + WING + 0.05))


def prism_x(x0, x1, yz):
    """Polygon in the y-z plane (z relative to the tilt axis), extruded along x."""
    q = [V(x0, y, ZT + z) for y, z in yz]
    return Part.Face(Part.makePolygon(q + [q[0]])).extrude(V(x1 - x0, 0, 0))


# The flex leaves the TOP edge of the module at its back and goes straight up into a groove that opens to the top and back of the head.
# The groove floor behind the flex is round: the flex rolls over it when the head looks down.
GR_W = 6.6                                                       # groove width
GR_F, GR_C, GR_R = y_back + 0.9, (y_back - 2.35, 5.2), 2.3      # front wall; centre and radius of the round floor
groove = box(-GR_W / 2, GR_W / 2, GR_C[0], GR_F, ZT + 4.9, ZT + 10).fuse(box(-GR_W / 2, GR_W / 2, -10, GR_C[0] + 0.01, ZT + GR_C[1] + GR_R, ZT + 10))
groove = groove.cut(cyl(GR_R, GR_W + 1, (-GR_W / 2 - 0.5, GR_C[0], ZT + GR_C[1]), (1, 0, 0)))
head = head.cut(groove)
head = head.cut(cavity).cut(slot)
AXLE_L, AXLE_R = -6.5, 6.5                                       # inner ends of the axles
head = head.cut(cyl(0.525, 2.0, (AXLE_L + 0.1, 0, ZT), (-1, 0, 0))).cut(cyl(0.525, 2.0, (AXLE_R - 0.1, 0, ZT), (1, 0, 0)))
HS_Y, HS_Z = -5.3, 0.5                                                     # M1.2 x 5 clamping screw behind the sensor
head = head.cut(cyl(1.15, 9.0, (-3.0, HS_Y, ZT + HS_Z), (-1, 0, 0))).cut(cyl(0.65, 3.1, (-3.1, HS_Y, ZT + HS_Z), (1, 0, 0)))
head = head.cut(cyl(0.5, 2.6, (-0.1, HS_Y, ZT + HS_Z), (1, 0, 0)))
PINS = ((0.3, 6.9), (-4.6, -2.7))                                 # dowel pins d1 x 2 (y, z - ZT)
for py, pz in PINS:
    head = head.cut(cyl(0.5, 2.2, (-1.1, py, ZT + pz), (1, 0, 0)))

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
face = sorted(face.Solids, key=lambda q: -q.Volume)[0]           # drop the trimming crumbs
BIG = 30.0
head_L = head.common(box(-BIG, 0, -BIG, BIG, -BIG, BIG))
head_R = head.common(box(0, BIG, -BIG, BIG, -BIG, BIG)).fuse(face).removeSplitter()
add("head_left", head_L, "head", RIG_HEAD)
add("head_right", head_R, "head", RIG_HEAD)
add("light_ring", bezel, "ring", RIG_HEAD)
for i, (py, pz) in enumerate(PINS):
    add("head_pin_%d" % i, cyl(0.5, 2.0, (-1.0, py, ZT + pz), (1, 0, 0)), "steel", RIG_HEAD)
add("head_screw_M1.2x5", cyl(0.6, 5.0, (-3.0, HS_Y, ZT + HS_Z), (1, 0, 0)).fuse(cyl(1.05, 0.8, (-3.0, HS_Y, ZT + HS_Z), (-1, 0, 0))), "screw", RIG_HEAD)

add("tilt_axle_L", cyl(0.5, 3.0, (AXLE_L, 0, ZT), (-1, 0, 0)), "steel", RIG_PAN)     # pressed into the arms
add("tilt_axle_R", cyl(0.5, 3.0, (AXLE_R, 0, ZT), (1, 0, 0)), "steel", RIG_PAN)
add("wave_washer", ring(1.4, 0.6, 0.45, (HEAD_XR + 0.05, 0, ZT), (1, 0, 0)), "spring", RIG_PAN)


# ---------------------------------------------------------------- camera flex (one strip; fixed lengths add up in the report)
with open(os.path.join(OUT, "fpc_path.json")) as f:
    FP = json.load(f)
FT = 0.12                         # drawn thickness
FPC_RUN = []                      # (what, length)


def strip2d(pts, t=FT):
    """Offset polygon of an open 2D curve."""
    pts = [q for i, q in enumerate(pts) if i == 0 or math.hypot(q[0] - pts[i - 1][0], q[1] - pts[i - 1][1]) > 1e-6]
    L_, R_ = [], []
    for i in range(len(pts)):
        a, b = pts[max(i - 1, 0)], pts[min(i + 1, len(pts) - 1)]
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        nx, ny = -(b[1] - a[1]) / d * t / 2, (b[0] - a[0]) / d * t / 2
        L_.append((pts[i][0] + nx, pts[i][1] + ny))
        R_.append((pts[i][0] - nx, pts[i][1] - ny))
    return L_ + R_[::-1]


def len2d(pts):
    return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))


def arc2d(c, r, a0, a1, n=8):
    return [(c[0] + r * math.cos(math.radians(a0 + (a1 - a0) * i / float(n))), c[1] + r * math.sin(math.radians(a0 + (a1 - a0) * i / float(n)))) for i in range(n + 1)]


h_ = FPC_W / 2


def tilt_strip(deg, t=FT):        # yoke frame
    return prism_x(-h_, h_, strip2d(FP["tilt"][str(deg)], t))


def sheet(sections, t=FT):
    """Solid strip through cross lines (edge point a, edge point b, normal); neighbouring cross lines need not be parallel."""
    q = [[V(*a) - V(*n) * (t / 2), V(*a) + V(*n) * (t / 2), V(*b) + V(*n) * (t / 2), V(*b) - V(*n) * (t / 2)] for a, b, n in sections]
    f = [tri(q[0][0], q[0][1], q[0][2]), tri(q[0][0], q[0][2], q[0][3]), tri(q[-1][0], q[-1][2], q[-1][1]), tri(q[-1][0], q[-1][3], q[-1][2])]
    for u, v in zip(q[:-1], q[1:]):
        for i in range(4):
            j = (i + 1) % 4
            f += [tri(u[i], v[i], v[j]), tri(u[i], v[j], u[j])]
    r = Part.Solid(Part.makeShell(f))
    if r.Volume < 0:
        r.reverse()
    return r


def rolled(x0, y0, z0, out, r, down_first, t=FT, n=12):
    """Loosely rolled 90 deg turn: the strip goes half round a cylinder that lies at 45 deg in its plane, and comes out 2 r behind (out = -1 / +1
    along y). (x0, y0, z0) = middle of the strip where the roll starts. down_first: heading -z in, -x out; otherwise heading +x in, -z out."""
    w = h_ * math.sqrt(2)                                          # half length of a cross line
    a = V(-1, 0, -1) if down_first else V(1, 0, -1)
    p = V(1, 0, -1) if down_first else V(1, 0, 1)
    a.normalize()
    p.normalize()
    sec = []
    for i in range(n + 1):
        f = math.pi * i / n
        c = V(x0, y0 + out * r, z0) + a * (r * f) + p * (r * math.sin(f)) + V(0, -out * r * math.cos(f), 0)
        nn = p * math.sin(f) + V(0, -out * math.cos(f), 0)
        sec.append((c - a * w, c + a * w, nn))
    return sec


def edges_x(sec):                 # smallest and largest x of the roll's end lines
    return min(q[0] for q in sec[-1][:2]), max(q[0] for q in sec[-1][:2])


# head: from the module into the groove (the first millimetres of the tilt loop turn with the head)
N_HD = 9
fpc_head = prism_x(-h_, h_, strip2d([(FP["tilt"]["0"][0][0], SZ0 + sz / 2)] + FP["tilt"]["0"][:N_HD + 1]))
assert abs(FP["tilt"]["0"][0][0] - (y_back + 0.2)) < 1e-3 and abs(FP["tilt"]["0"][0][1] - (SZ0 + sz / 2 + 0.05)) < 1e-3, "fpc_path.py T_START does not match the head"
add("fpc_head", fpc_head, "fpc", RIG_HEAD)
FPC_RUN += [("module edge -> tilt loop", FP["tilt"]["0"][0][1] - (SZ0 + sz / 2))]


# pinion on the inner shaft (standard 0.3M 16T brass spur, face width 1.5)
add("pinion_16T", spur(Z_PIN, PIN_W1 - PIN_W0, 1.5, 0, 0, ZT - PIN_W1, 0.0), "brass", RIG_S)

# ================================================================== yoke (pan)
DISC_R, DISC_Z0, DISC_Z1 = 11.05, -1.1, 0.0                          # disc that closes the top of the column
yoke = box(ARM_L[0], ARM_R[1], -ARM_HW, ARM_HW, DISC_Z1, Z_BAR1)
for (a0, a1) in (ARM_L, ARM_R):
    yoke = yoke.fuse(box(a0, a1, -ARM_HW, ARM_HW, DISC_Z1, ZT)).fuse(cyl(ARM_HW, a1 - a0, (a0, 0, ZT), (1, 0, 0)))
CRADLE = (220.0, 298.0)   # yoke-frame angles; front end limited by the field of view at tilt -20, rear end by the flex at full tilt
yoke = yoke.fuse(sector_x(-FIN_R - 0.05, FIN_R + 0.5, FIN_RHO + 0.3, FIN_RHO + 1.0, CRADLE[0], CRADLE[1]))
Y_DROP = -5.4                                                     # the flex goes straight down behind the yoke in this plane
back = box(-FIN_R - 0.05, FIN_R + 0.5, Y_DROP + FT / 2 + 0.03, -ARM_HW + 0.1, DISC_Z1, 4.2)     # block it is taped to, under the cradle
yoke = yoke.fuse(back.cut(cyl(FIN_RHO + 0.6, 20, (-10, 0, ZT), (1, 0, 0))))
yoke = yoke.common(cyl(BASE_RO, 40, (0, 0, DISC_Z1)))             # everything above the disc stays inside the circle of the column
yoke = yoke.fuse(cyl(DISC_R, DISC_Z1 - DISC_Z0, (0, 0, DISC_Z0)))
yoke = yoke.fuse(cyl(3.5, Z_BAR0 + 9.0 + 0.2, (0, 0, -9.0)))        # FPC hub, one piece with the yoke
yoke = yoke.cut(cyl(0.5, 3.0, (ARM_L[0] - 0.5, 0, ZT), (1, 0, 0))).cut(cyl(0.5, 3.0, (ARM_R[0] - 0.3, 0, ZT), (1, 0, 0)))   # through, press fit
yoke = yoke.cut(cyl(0.8, 3.0, (0, 0, Z_BAR0 - 0.5)))
yoke = yoke.cut(cyl(1.5, Z_BAR0 + 0.64 + 9.1, (0, 0, -9.1)))
# notch in the disc: the flex is laid in from behind; a plug slides in after it on two tongues and is held in by the column
NT_W, PL_Y = 3.3, Y_DROP - 0.25                                    # half width; front face of the plug
yoke = yoke.cut(box(-NT_W, NT_W, -12, Y_DROP + 0.2, DISC_Z0 - 0.1, DISC_Z1 + 0.1).cut(box(-5, 5, Y_DROP + FT / 2 + 0.03, 0, DISC_Z1, 1)))
yoke = yoke.cut(box(-NT_W - 0.5, NT_W + 0.5, -12, PL_Y - 0.1, -0.8, -0.3)).removeSplitter()
plug = box(-NT_W + 0.08, NT_W - 0.08, -12, PL_Y, DISC_Z0, DISC_Z1).fuse(box(-NT_W - 0.42, NT_W + 0.42, -12, PL_Y - 0.2, -0.74, -0.36))
plug = plug.common(cyl(DISC_R, 2, (0, 0, -1.5))).removeSplitter()
add("yoke", yoke, "yoke", RIG_PAN)
add("disc_plug", plug, "yoke", RIG_PAN)
# flex on the yoke: free loop, bend off the cradle, straight down through the disc, rolled turn to the left, level
Z_FC = -6.1                                                          # middle of the pan loop
FR = FP["fold_r"]
SHF = math.pi * FR / math.sqrt(2)                                    # sideways and down shift of a rolled turn
be_, re_ = FP["anchor"]
ay, az = re_ * math.cos(math.radians(be_)), re_ * math.sin(math.radians(be_))
RB = (Y_DROP - ay) / (1 - math.cos(math.radians(be_ - 180)))          # bend from the cradle to straight down
drop = arc2d((Y_DROP - RB, az - RB * math.sin(math.radians(be_ - 180))), RB, be_ - 180, 0, 10)
z_r1 = Z_FC + SHF                                                    # start of the roll
side = FP["tilt"]["0"][N_HD:-1] + drop + [(Y_DROP, z_r1 + h_ + 0.05 - ZT)]
r1 = rolled(0, Y_DROP, z_r1, +1, FR, True)
ys_ = Y_DROP + 2 * FR
assert abs(FP["pan"]["0"][0][1] - ys_) < 1e-3 and abs(FP["pan"]["0"][0][0] - (-SHF - h_)) < 1e-3, "fpc_path.py P_START does not match the yoke"
sd_ = [side[0]] + [q for i, q in enumerate(side[1:]) if math.hypot(q[0] - side[i][0], q[1] - side[i][1]) > 1e-3]
fpc_tilt = prism_x(-h_, h_, strip2d(sd_))
fpc_turn1 = sheet([((h_, Y_DROP, z_r1 + h_ + 0.05), (-h_, Y_DROP, z_r1 + h_ + 0.05), (0, -1, 0))] + r1 +
                  [((-SHF - h_ - 0.02, ys_, Z_FC + h_), (-SHF - h_ - 0.02, ys_, Z_FC - h_), (0, 1, 0))])
add("fpc_tilt_loop", fpc_tilt, "fpc", RIG_PAN)
add("fpc_turn_1", fpc_turn1, "fpc", RIG_PAN)
FPC_RUN += [("tilt loop, free", FP["tilt_len"]), ("down the back of the yoke", len2d(drop) + (drop[-1][1] + ZT - z_r1)), ("rolled turn 1", math.pi * FR * math.sqrt(2)), ("turn 1 -> pan loop", h_)]

# ================================================================ base
Z_T40, Z_T24 = (-13.9, -12.4), (-15.7, -14.2)
Z_I38 = (-37.8, -36.3)
add("pan_tube_OD3_ID2", ring(1.5, 1.0, Z_BAR0 + 0.6 + 18.3, (0, 0, -18.3)), "brass", RIG_PAN)
add("bushing_top", ring(1.0, 0.75, 2.0, (0, 0, Z_BAR0 - 1.4)), "bearing", RIG_PAN)
add("bushing_bottom", ring(1.0, 0.75, 2.0, (0, 0, -18.3)), "bearing", RIG_PAN)


def pan_strip(deg, t=FT, w=FPC_W):
    q = [V(x, y, Z_FC - w / 2) for x, y in strip2d(FP["pan"][str(deg)], t)]
    return Part.Face(Part.makePolygon(q + [q[0]])).extrude(V(0, 0, w))


add("fpc_pan_loop", pan_strip(0), "fpc")
FPC_RUN.append(("pan loop", FP["pan_len"]))
R_TAIL, Z_UNDER = 10.4, -43.6
X_F, YP_ = FP["x_f"], FP["pan"]["0"][-1][1]                          # middle of the flex behind the column; plane at the end of the pan loop
YW = YP_ - 2 * FR                                                    # plane after the second turn
assert abs(FP["pan"]["0"][-1][0] - (X_F - SHF - h_)) < 1e-3, "fpc_path.py P_END"
ISP_Y, ISP_ZT = -13.7, -19.2                         # ISP board: back face, top edge
ISP_X = X_F + 3.78 - 13.0                                            # left edge; the connector is 3.78 off the middle
YF_ = ISP_Y + 1.0 + 0.35                                             # flex plane at the connector
r2 = rolled(X_F - SHF, YP_, Z_FC, -1, FR, False)
Z_R2 = Z_FC - SHF                                                    # end of the roll (middle of the strip)
ZS0, ZS1 = -11.3, -17.6                                              # S-bend from there to the plane of the board
ph = 2 * math.atan((YW - YF_) / (ZS0 - ZS1))
RS = (ZS0 - ZS1) / 2 / math.sin(ph)
s1_ = [(YW - RS + RS * math.cos(ph * i / 8), ZS0 - RS * math.sin(ph * i / 8)) for i in range(9)]
s2_ = [(YF_ + RS - RS * math.cos(ph * i / 8), ZS1 + RS * math.sin(ph * i / 8)) for i in range(8)][::-1]
down = [(YW, Z_R2 - h_ - 0.05)] + s1_ + s2_ + [(YF_, ISP_ZT)]
q3 = [V(X_F - h_, y, z) for y, z in strip2d(down)]
fpc_turn2 = sheet([((X_F - SHF - h_ - 0.02, YP_, Z_FC + h_), (X_F - SHF - h_ - 0.02, YP_, Z_FC - h_), (0, 1, 0))] + r2 +
                  [((X_F - h_, YW, down[0][1]), (X_F + h_, YW, down[0][1]), (0, -1, 0))])
add("fpc_turn_2", fpc_turn2, "fpc")
add("fpc_out", Part.Face(Part.makePolygon(q3 + [q3[0]])).extrude(V(FPC_W, 0, 0)), "fpc")
FPC_RUN += [("pan loop -> turn 2", h_), ("rolled turn 2", math.pi * FR * math.sqrt(2)), ("turn 2 -> edge of the ISP board", Z_R2 - down[0][1] + len2d(down))]
add("bearing_tube_upper_MR63", ring(3.0, 1.5, 2.5, (0, 0, -12.0)), "bearing")
add("bearing_tube_lower_MR63", ring(3.0, 1.5, 2.5, (0, 0, -18.3)), "bearing")
add("gear_tube_40T", spur(40, 1.5, 3.0, 0, 0, Z_T40[0], 0.0), "brass", RIG_PAN)
add("gear_tube_24T", spur(24, 1.5, 3.0, 0, 0, Z_T24[0], math.pi / 2), "brass", RIG_PAN)

add("gear_idler_24T", spur(24, 1.5, 1.5, 0, A_IDL, Z_T24[0], mesh_phase(24, math.pi / 2)), "brass", RIG_IDLER)
add("idler_shaft", cyl(0.75, 38.0 - 9.6, (0, A_IDL, -38.0)), "steel", RIG_IDLER)
add("bearing_idler_upper_681X", ring(2.0, 0.75, 2.0, (0, A_IDL, -11.4)), "bearing")
add("bearing_idler_lower_681X", ring(2.0, 0.75, 2.0, (0, A_IDL, -35.8)), "bearing")
add("magnet_pan_3x1.5", cyl(1.5, 1.5, (0, A_IDL, -39.5)), "magnet", RIG_IDLER)

Z_SH1 = ZT - PIN_W0 - 0.1
add("tilt_inner_shaft_d1.5", cyl(0.75, Z_SH1 + 38.0, (0, 0, -38.0)), "steel", RIG_S)
add("gear_inner_38T", spur(38, 1.5, 1.5, 0, 0, Z_I38[0], math.pi), "brass", RIG_S)
add("bearing_inner_lower_681X", ring(2.0, 0.75, 2.0, (0, 0, -35.8)), "bearing")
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

# housing: shell + mid plate + two bearing strips + motor clamps + PCB ledge, split on x = 0
shell = cyl(BASE_RO, -Z_BOT, (0, 0, Z_BOT))
shell = shell.makeFillet(0.8, [e for e in shell.Edges if abs(e.BoundBox.ZMin) < 1e-6 and e.Curve.__class__.__name__ == "Circle"])
shell = shell.cut(cyl(BASE_RI, -Z_BOT - 2.0, (0, 0, Z_BOT + 1.0)))
shell = shell.cut(cyl(BASE_RI, 2.0, (0, 0, -1.1)))                               # open top: closed by the yoke disc
shell = shell.fuse(ring(BASE_RI + 0.1, 10.6, 0.9, (0, 0, -2.9)))                  # rim: stiffens the top, keeps the pan loop down
shell = shell.cut(nbox(10.0, 11.25, -3.4, 3.4, Z_BOT - 0.5, Z_BOT + 1.5))      # floor slot for FPC + flex tail
mid = cyl(BASE_RI, 1.2, (0, 0, -11.0)).fuse(cyl(3.6, 2.85, (0, 0, -12.0))).fuse(cyl(2.6, 1.6, (0, A_IDL, -11.4)))
mid = mid.cut(cyl(3.0, 2.5, (0, 0, -12.0))).cut(cyl(2.5, 4.0, (0, 0, -12.5)))  # MR63 seat with a lip above
mid = mid.cut(cyl(2.0, 3.0, (0, A_IDL, -12.0))).cut(box(X_F - 3.4, X_F + 3.4, YW - 0.6, YP_ + 0.3, -12.0, -9.5))      # way down for the flex
strip1 = box(-2.5, 2.5, -BASE_RI, BASE_RI, -18.0, -16.6).fuse(cyl(3.8, 2.6, (0, 0, -18.6)))
strip1 = strip1.cut(cyl(3.0, 3.0, (0, 0, -18.3))).cut(cyl(2.5, 3.0, (0, 0, -19.0))).cut(cyl(0.95, 3.0, (0, A_IDL, -18.8)))   # lip below
strip2 = box(-2.5, 2.5, -BASE_RI, BASE_RI, -35.9, -34.5)
for yy in (0, A_IDL):
    strip2 = strip2.fuse(cyl(2.6, 2.6, (0, yy, -36.1)))
for yy in (0, A_IDL):                                                          # 681X seats with lips on both sides
    strip2 = strip2.cut(cyl(2.0, 2.0, (0, yy, -35.8))).cut(cyl(1.6, 4.0, (0, yy, -37.0)))
ledge = ring(BASE_RI + 0.1, BASE_RI - 0.7, 0.95, (0, 0, -42.5)).cut(nbox(9.5, 12.0, -3.6, 3.6, -43, -41))


def az_box(r0, r1, hw, z0, z1, az):
    b_ = box(r0, r1, -hw, hw, z0, z1)
    b_.rotate(O, EZ, az)
    return b_


hold = [az_box(10.6, 11.6, 1.6, -40.6, -39.9, az).common(cyl(BASE_RI + 0.1, 2, (0, 0, -41))) for az in (45, -45, 135, 262)]   # PCB hold-downs
housing = shell.fuse([mid, strip1, strip2, clamp_p, clamp_t, ledge] + hold)
for mx in (A_PAN, -A_TILT):                                                    # the motors slide in from below, sleeve and all
    housing = housing.cut(cyl(3.8, 3.4, (mx, 0, Z_BOT - 0.5)))
# clamping screws M1.4 x 5 along x, heads on the +X side: (y, z, boss radius)
COL_SCREWS = ((10.0, -12.4, 1.35, 1.65), (-9.2, -30.0, 1.9, 1.9), (10.0, -26.0, 1.75, 1.75))
XS = 2.0                                                                       # seat of the screw head
for sy_, sz_, r_in, r_out in COL_SCREWS:
    bs = cyl(r_in, XS + 3.6, (-3.6, sy_, sz_), (1, 0, 0)).fuse(cyl(r_out, 9.0, (XS, sy_, sz_), (1, 0, 0)))
    housing = housing.fuse(bs.common(cyl(BASE_RI + 0.3, 50, (0, 0, -46))))
for sy_, sz_, r_in, r_out in COL_SCREWS:
    housing = housing.cut(cyl(1.3, 12, (XS, sy_, sz_), (1, 0, 0))).cut(cyl(0.8, XS + 0.1, (0, sy_, sz_), (1, 0, 0)))
    housing = housing.cut(cyl(0.6, 3.3, (-3.2, sy_, sz_), (1, 0, 0)))
# shadow groove just above the case deck (the mid plate backs it up)
housing = housing.cut(ring(BASE_RO + 1, BASE_RO - 0.4, 0.6, (0, 0, -11.0)))
# two lugs under the floor for the screws that hold the column in the case (M2 x 6 from behind)
LUG_X, LUG_Z, LUG_Y = 5.0, -46.0, (6.0, 8.0)
for sg in (-1, 1):
    housing = housing.fuse(box(sg * LUG_X - 2.0, sg * LUG_X + 2.0, LUG_Y[0], LUG_Y[1], LUG_Z - 2.0, Z_BOT + 0.5).common(cyl(BASE_RO - 0.2, 20, (0, 0, -55))))
    housing = housing.cut(cyl(1.1, 4.0, (sg * LUG_X, LUG_Y[0] - 1, LUG_Z), (0, 1, 0)))
housing = housing.cut(box(X_F - 3.4, X_F + 3.4, -13.0, -10.3, -16.45, -11.6))              # the flex leaves here, on the seam, below the case deck
housing = housing.cut(box(-12, 12, -13.0, -11.9, -35.0, -16.4))                 # flat for the ISP board
housing = housing.cut(box(-12, 12, -13.0, -10.3, -26.4, -18.9)).cut(box(-5.4, 5.4, -13.0, -9.8, -26.4, -18.9))   # window: its flex connector reaches in here
# key above the flex exit: fills the notch in the case deck that lets the flex and its connector end through
housing = housing.fuse(box(X_F - 6.6, X_F + 6.6, -14.5, -9.5, -12.4, -11.2).cut(cyl(BASE_RI + 0.2, 3, (0, 0, -13))))
housing = housing.removeSplitter()
col_L = housing.common(box(-BIG, 0, -BIG, BIG, -60, BIG))
col_R = housing.common(box(0, BIG, -BIG, BIG, -60, BIG))
add("column_left", col_L, "housing")
add("column_right", col_R, "housing")
for i, (sy_, sz_, r_in, r_out) in enumerate(COL_SCREWS):
    add("column_screw_M1.4x5_%d" % i, cyl(0.7, 5.0, (XS, sy_, sz_), (-1, 0, 0)).fuse(cyl(1.2, 0.8, (XS, sy_, sz_), (1, 0, 0))), "screw")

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
ih_ = cyl(1.125, 2, (2.0, 12.25, -0.5)).fuse([cyl(1.125, 2, (24.0, 1.7, -0.5)), cyl(1.125, 2, (24.0, 3.5, -0.5)), box(22.875, 25.125, 1.7, 3.5, -0.5, 1.5)])
ISPS[0] = (ISPS[0][0], ISPS[0][1].cut(ih_), ISPS[0][2])             # mounting hole and slot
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
COL_TAIL = plen(TAIL_COL)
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
CIV = ((1, 0, 0), (0, 0, -1), (0, 1, 0))     # ISP: a -> +x, b -> down (MIPI edge up), c -> +y
TIV = (ISP_X, ISP_Y, ISP_ZT)                 # right behind the column, flex connector at the top
place_isp("V", CIV, TIV)
ZV_FLOOR = ZV_TOP - 66.0 - 0.3               # microSD end (u = 66) + clearance
ZV_BOT = ZV_FLOOR - WALL
VC = ((14.6, -24.0), (-14.6, -24.0), (14.6, -13.0), (-14.6, -13.0))


def vshape(r_front, r_corner, z0, z1):
    """Outline = convex hull of the column circle and the four corner circles, drawn with true arcs."""
    cs = [(0.0, 0.0, r_front)] + [(x, y, r_corner) for x, y in (VC[3], VC[1], VC[0], VC[2])]      # counter-clockwise from the front
    n = len(cs)
    nrm = []
    for i in range(n):
        (x0, y0, r0), (x1, y1, r1) = cs[i], cs[(i + 1) % n]
        dx, dy = x1 - x0, y1 - y0
        L = math.hypot(dx, dy)
        sb = (r0 - r1) / L
        cb = math.sqrt(1 - sb * sb)
        nrm.append(math.atan2(-dx / L * cb + dy / L * sb, dy / L * cb + dx / L * sb))
    edges = []
    for i in range(n):
        x, y, r = cs[i]
        a0, a1 = nrm[i - 1], nrm[i]
        while a1 < a0:
            a1 += 2 * math.pi
        q = [V(x + r * math.cos(t), y + r * math.sin(t), z0) for t in (a0, (a0 + a1) / 2, a1)]
        edges.append(Part.Arc(*q).toShape())
        x2, y2, r2 = cs[(i + 1) % n]
        edges.append(Part.makeLine(q[2], V(x2 + r2 * math.cos(nrm[i]), y2 + r2 * math.sin(nrm[i]), z0)))
    return Part.Face(Part.Wire(edges)).extrude(V(0, 0, z1 - z0))


Y_SPLIT = -24.4                              # body / back cover
outer_v = vshape(BASE_RO + 1.25, 3.0, ZV_BOT, ZV_SURF)
try:
    outer_v = outer_v.makeFillet(0.8, [e for e in outer_v.Edges if e.BoundBox.ZLength < 1e-6])
except Exception as ex:
    print("case fillet skipped", ex)
encl_v = outer_v.cut(vshape(BASE_RO + 0.1, 1.8, ZV_FLOOR, ZV_SURF - WALL))
encl_v = encl_v.cut(cyl(BASE_RO + 0.2, WALL + 1.0, (0, 0, ZV_SURF - WALL)))                  # column passes through
# shadow line round the back cover joint
encl_v = encl_v.cut(box(X_F - 6.75, X_F + 6.75, -14.65, -8.0, ZV_SURF - WALL - 0.1, ZV_SURF + 0.1))             # notch for the flex and its 12.6 mm wide end, closed by the key on the column
g_ = box(-20, 20, Y_SPLIT - 0.2, Y_SPLIT + 0.2, ZV_BOT - 1, ZV_SURF + 1)
encl_v = encl_v.cut(g_.cut(vshape(BASE_RO + 0.85, 2.6, ZV_BOT + 0.4, ZV_SURF - 0.4)))
HP = [(xp((u, v, 0), CV, T_V)[0], xp((u, v, 0), CV, T_V)[2]) for u, v in HL.HOLES]              # board holes (x, z)
Y_HATF, Y_PIB = YV, YV + HL.W_PI0                                                               # HAT front face, Pi back face
cover_v = encl_v.common(box(-20, 20, -30, Y_SPLIT, -90, 0))
body_v = encl_v.common(box(-20, 20, Y_SPLIT, 20, -90, 0))
seat = ring(BASE_RO + 0.3, BASE_RI, 1.0, (0, 0, Z_BOT - 1.0))                                   # ledge under the column rim (front only: the rear stays open for the cables and the screwdriver)
body_v = body_v.fuse(seat.cut(cyl(20, 3, (0, 0, Z_BOT - 2)).common(box(-20, 20, -20, -5.0, Z_BOT - 2, Z_BOT + 1))))
YC0 = -27.0                                                                                     # outer face of the cover
adds, holes = [], []
for hx, hz in HP:                                                                               # one screw clamps cover / Pi / HAT / body
    sg = 1 if hx > 0 else -1
    cover_v = cover_v.fuse(cyl(2.4, Y_PIB + 26.3, (hx, -26.3, hz), (0, 1, 0)))
    cover_v = cover_v.cut(cyl(1.4, 8, (hx, -28, hz), (0, 1, 0))).cut(Part.makeCone(2.55, 1.3, 1.25, V(hx, YC0, hz), V(0, 1, 0)))
    adds.append(cyl(2.3, 5.5, (hx, Y_HATF, hz), (0, 1, 0)))
    adds.append(box(min(hx, sg * 17), max(hx, sg * 17), Y_HATF, Y_HATF + 5.5, hz - 1.2, hz + 1.2))
    zz = (hz, ZV_SURF - 0.5) if hz > -40 else (ZV_BOT + 0.5, hz)
    adds.append(box(hx - 1.2, hx + 1.2, Y_HATF, Y_HATF + 5.5, zz[0], zz[1]))
    holes.append(cyl(1.05, 5.3, (hx, Y_HATF - 0.1, hz), (0, 1, 0)))
for sg in (-1, 1):                                                                              # M2 bosses for the column lugs
    adds.append(box(sg * LUG_X - 2.2, sg * LUG_X + 2.2, LUG_Y[1] + 0.05, 14, LUG_Z - 2.4, Z_BOT - 0.1))
    holes.append(cyl(0.8, 3.7, (sg * LUG_X, LUG_Y[1], LUG_Z), (0, 1, 0)))
ISP_F = ISP_Y + 1.0                                                                             # component side of the ISP board (faces the column)
for x0, x1, z0, z1 in ((-17, ISP_X + 2.9, ISP_ZT - 13.6, ISP_ZT - 10.6), (-17, ISP_X + 0.6, ISP_ZT - 6, ISP_ZT - 2), (ISP_X + 22.6, 17, ISP_ZT - 5.0, ISP_ZT - 0.6)):
    adds.append(box(x0, x1, ISP_F + 0.05, ISP_F + 1.3, z0, z1))
for x0, z0, l_ in ((ISP_X + 2.0, ISP_ZT - 12.25, 0.0), (ISP_X + 24.0, ISP_ZT - 1.7, 1.8)):       # pegs in the two mounting holes of the board
    adds.append(cyl(0.95, 2.2, (x0, ISP_Y - 0.0, z0 - l_ / 2), (0, 1, 0)))
body_v = body_v.fuse([q.common(vshape(BASE_RO + 0.65, 2.4, ZV_BOT + 0.5, ZV_SURF - 0.5)) for q in adds])
for q in holes:
    body_v = body_v.cut(q)
TRI_R_INS, TRI_R_BOSS, TRI_H = 4.6, 6.5, 9.5                                                    # 1/4"-20 heat-set insert, OD 9.2
body_v = body_v.fuse(cyl(TRI_R_BOSS, TRI_H + 0.1, (0, 0, ZV_FLOOR - 0.1)))
body_v = body_v.cut(cyl(TRI_R_INS, TRI_H + WALL - 0.5, (0, 0, ZV_BOT - 0.1)))
# vent grille in the back cover, in front of the Pi's processor
for i in range(7):
    xg, zg, hl = (i - 3) * 2.6, -45.9, 11.0
    cover_v = cover_v.cut(box(xg - 0.6, xg + 0.6, -28, -25, zg - hl, zg + hl))
    for ze in (zg - hl, zg + hl):
        cover_v = cover_v.cut(cyl(0.6, 3, (xg, -28, ze), (0, 1, 0)))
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
    body_v = body_v.cut(cut)
body_v = body_v.cut(box(-6.6, 6.6, Y_SPLIT - 0.1, YV - 3.7, ZV_BOT - 0.3, ZV_FLOOR + 0.3))            # microSD (bottom)


def engrave(txt, h, zc, yc, depth=0.3):
    """Text on the +X side of the case, reading upward."""
    try:
        chars = Part.makeWireString(txt, "C:/Windows/Fonts/", "arialbd.ttf", h)
    except Exception as ex:
        print("no text:", ex)
        return None
    fs = [Part.makeFace(c, "Part::FaceMakerBullseye") for c in chars if c]
    c = Part.makeCompound([f.extrude(V(0, 0, 2 * depth)) for f in fs])
    bb_ = c.BoundBox
    # text x -> +z, text y -> -y, thickness -> +x
    return xf(c, ((0, 0, 1), (0, -1, 0), (1, 0, 0)), (X_OUT - depth, yc + (bb_.YMin + bb_.YMax) / 2, zc - (bb_.XMin + bb_.XMax) / 2))


for ref, txt in (("J1", "5V"), ("J4", "LAN"), ("U1b", "DEBUG")):
    t_ = engrave(txt, 1.9, PORTS[ref][0], -22.0)
    if t_:
        for q in t_.Solids:
            body_v = body_v.cut(q)
encl_v = body_v.fuse(cover_v)
addv("V", "V_case_body", body_v, "encl")
addv("V", "V_case_cover", cover_v, "encl")
for i, (hx, hz) in enumerate(HP):
    addv("V", "V_spacer_%d" % i, ring(2.5, 1.35, HL.W_HAT0 - HL.W_PI1, (hx, YV + HL.W_PI1, hz), (0, 1, 0)), "spacer")
    addv("V", "V_screw_M2.5x14_%d" % i, cyl(1.25, 14, (hx, YC0, hz), (0, 1, 0)).fuse(Part.makeCone(2.35, 1.25, 1.1, V(hx, YC0, hz), V(0, 1, 0))), "screw")
for i, sg in enumerate((-1, 1)):
    addv("V", "V_screw_M2x5_%d" % i, cyl(1.0, 5.0, (sg * LUG_X, LUG_Y[0], LUG_Z), (0, 1, 0)).fuse(cyl(1.75, 1.3, (sg * LUG_X, LUG_Y[0], LUG_Z), (0, -1, 0))), "screw")
addv("V", "V_tripod_insert_1/4-20", ring(TRI_R_INS, 3.175, 8.0, (0, 0, ZV_BOT + 0.3)), "brass")
j3 = j3_entry(CV, T_V)
tailv = [UNDER_T, (UNDER_T[0], UNDER_T[1], -44.3), (j3[0], -16.9, -44.3), (j3[0], -16.9, j3[2])]
addv("V", "V_flex_tail", ribbon(tailv, [tuple(TV), "h", (1, 0, 0)], 6.0), "fpc")
so = xp(((ISP_SOCK[3] + ISP_SOCK[4]) / 2, ISP_SOCK[6] + 0.05, 2.5), CIV, TIV)
j2 = j2_entry(CV, T_V)
YU, ZU = -15.2, so[2] - 2.6                                                                      # turns up behind the ISP board
usbv = [(so[0], so[1], so[2]), (so[0], so[1], ZU), (so[0], YU, ZU), (-1.5, YU, ZU), (-1.5, YU, j2[2]), (j2[0] + 0.1, j2[1], j2[2])]
addv("V", "V_cable_cam_usb", ribbon(usbv, [(1, 0, 0), (1, 0, 0), (0, 0, 1), (1, 0, 0), (0, 0, 1)], 5.0, 0.6), "cable")
CAB["V"] = {"tail": COL_TAIL + plen(tailv), "usb": plen(usbv)}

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
    if grp in ("head", "ring", "yoke", "housing", "encl", "cap_part") or name == "pcb_base":
        MeshPart.meshFromShape(Shape=shp, LinearDeflection=0.01, AngularDeflection=0.15).write(
            os.path.join(OUT, "stl_v6", name + ".stl"))

if os.environ.get("MICROPTZ_PARTS"):          # one STEP per part, for the assembly model
    PD = os.environ["MICROPTZ_PARTS"]
    os.makedirs(PD, exist_ok=True)
    for name, o in objs:
        Import.export([o], os.path.join(PD, name.replace("/", "_") + ".step"))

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


MESH = {("head_right", "pinion_16T")}
INTENDED = {("head_right", "head_screw_M1.2x5"),
            ("pinion_16T", "tilt_inner_shaft_d1.5")}
report = ["== static interference (volume > 0.002 mm^3, FPC excluded) =="]
for i in range(len(parts)):
    for j in range(i + 1, len(parts)):
        n1, s1, g1, _ = parts[i]
        n2, s2, g2, _ = parts[j]
        if "fpc" in (g1, g2) or "pins" in (g1, g2) or pair_in(n1, n2, INTENDED):
            continue
        if "screw" in (g1, g2) and {g1, g2} & {"housing", "encl"}:       # self-tapping threads
            continue
        if n1 in VAR and n2 in VAR and VAR[n1] != VAR[n2]:
            continue
        v = vol_common(s1, s2)
        if v > 0.002 or v < 0:
            report.append("%-26s x %-26s %8.4f%s" % (n1, n2, v, "  (meshing pair)" if pair_in(n1, n2, MESH) else ""))

report += ["", "== tilt sweep (pinion turns K = %.3f x tilt) ==" % K]
near = ("head_left", "head_right", "light_ring", "sensor_module", "ir_led_0", "ir_led_1", "ir_led_2", "ir_led_3", "head_screw_M1.2x5", "tilt_axle_L", "tilt_axle_R",
        "wave_washer", "pinion_16T", "yoke", "disc_plug", "tilt_inner_shaft_d1.5", "pan_tube_OD3_ID2")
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

fg = face
pn = [p[1] for p in parts if p[0] == "pinion_16T"][0]
res = []
for ang in (-19.5, -0.5, 30.5, 60.5, 74.5):
    res.append("%.1f:%.4f" % (ang, vol_common(moved(fg, RIG_HEAD, 0, ang), moved(pn, RIG_S, 0, ang))))
report.append("mesh residual between generation steps (tilt: overlap mm^3) " + "  ".join(res))
p2 = pn.copy()
p2.rotate(O, EZ, 180.0 / Z_PIN)
v = vol_common(fg, p2)
report.append("engagement check (pinion +half pitch): overlap %.4f mm^3 -> %s" % (v, "teeth interleave" if v > 0.002 else "NOT ENGAGED"))

report += ["", "== head enclosure =="]
report.append("cavity outside the head body (exposed volume)  : %.4f mm^3" % cavity.cut(drum.fuse(fin)).Volume)
report.append("open front x cavity (cavity opened?)          : %.4f mm^3" % vol_common(front_open, cavity))
report.append("face gear outside head body: before trim %.4f, after trim %.4f mm^3" % (face_raw_out, face.cut(drum.fuse(fin)).Volume))

T39 = math.tan(math.radians(39.0))
report += ["", "== field of view: 78 deg cone from the drawing (starts 1.3 behind the module front, pupil r 0.9); H37/V28 frustum for the surroundings =="]


def fov_cone(L):
    return Part.makeCone(PUPIL_R + APEX_D * T39, PUPIL_R + (APEX_D + L) * T39, L, V(0, y_front, ZC), V(0, 1, 0))


def led_beam(q, L, half):            # what a LED sees within +-half deg, from the rim of its front face
    c_ = q.BoundBox.Center
    r_ = 1.2
    return Part.makeCone(r_, r_ + L * math.tan(math.radians(half)), L, V(c_.x, y_led, c_.z), V(0, 1, 0))


def fov_box(L):
    f_ = frustum(37, 28, L, 1.6, y_front + 0.1)
    f_.translate(V(SX0, 0, SZ0))
    return f_


fov = fov_cone(12.0)
for nm in ["head_left", "head_right", "light_ring"] + ["ir_led_%d" % i for i in range(4)]:
    shp = [p[1] for p in parts if p[0] == nm][0]
    v = vol_common(fov, shp)
    report.append("FOV x %-18s %.4f -> %s" % (nm, v, "clear" if v < 0.002 else "BLOCKED"))
for i, q in enumerate(LEDS):         # share of a +-60 deg beam that is cut off
    b_ = led_beam(q, 4.0, 60.0)
    v = sum(vol_common(b_, [p[1] for p in parts if p[0] == nm][0]) for nm in ("head_left", "head_right", "light_ring")) / b_.Volume * 100
    b2 = led_beam(q, 15.0, 60.0)
    w = vol_common(b2, [p[1] for p in parts if p[0] == "yoke"][0]) / b2.Volume * 100
    report.append("IR LED %d: +-60 deg beam cut off by the head %.1f %%, by the yoke (tilt 0) %.1f %% -> %s" % (i, v, w, "clear" if v + w < 5 else "SHADED"))
fov_long = fov_box(40.0)
yk = [p[1] for p in parts if p[0] == "yoke"][0]
for ang in (-20, -15, -10, 0, 45, 75):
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
for nm in ("head_left", "head_right", "pinion_16T", "yoke", "column_left", "column_right", "pcb_base"):
    b = [p[1] for p in parts if p[0] == nm][0].BoundBox
    report.append("%-18s x %.2f..%.2f  y %.2f..%.2f  z %.2f..%.2f" % (nm, b.XMin, b.XMax, b.YMin, b.YMax, b.ZMin, b.ZMax))
nteeth = len(face.Solids)
report.append("face gear volume %.3f mm^3, solids %d" % (face.Volume, nteeth))

# ---- can every part reach its place?  Each step moves a set along a straight line into what is already there.
SH = {n: (s, g) for n, s, g, r in parts}


def names(*pre):
    return [n for n in SH if any(n == q or (q.endswith("*") and n.startswith(q[:-1])) for q in pre)]


HEAD_SET = names("head_left", "head_right", "light_ring", "head_pin_*", "head_screw*", "sensor_module", "lens_*", "ir_led_*", "pinion_16T", "tilt_inner_shaft_d1.5")
YOKE_SET = names("yoke", "disc_plug", "pan_tube*", "bushing_*", "tilt_axle_*", "wave_washer")
AXIS_SET = HEAD_SET + YOKE_SET + names("bearing_tube_*", "gear_tube_*", "bearing_inner_lower*", "gear_inner_38T", "magnet_S*")
IDL_SET = names("gear_idler_24T", "idler_shaft", "bearing_idler_*", "magnet_pan*")
PAN_M = names("pan_gearhead", "pan_motor", "pan_terminals", "pan_shaft", "pan_pinion_10T", "pan_sleeve")
TILT_M = names("tilt_gearhead", "tilt_motor", "tilt_terminals", "tilt_shaft", "tilt_pinion_10T", "tilt_sleeve")
PCB_SET = names("pcb_base", "chip_S*", "chip_pan*")
COL_ALL = AXIS_SET + IDL_SET + PAN_M + TILT_M + PCB_SET + names("column_*")
STACK_SET = names("V_hat_*", "V_pi_*", "V_PI_*", "V_hdr_*", "V_pogo_*", "V_spacer_*")
ISP_SET = names("V_ISP_*")
STEPS = [
    ("sensor into right head half", names("sensor_module", "lens_*", "ir_led_*"), (-1, 0, 0), 14, names("head_right")),
    ("pinion + inner shaft into right head half", names("pinion_16T", "tilt_inner_shaft_d1.5"), (-1, 0, 0), 14, names("head_right", "sensor_module", "lens_*", "ir_led_*")),
    ("left head half", names("head_left"), (-1, 0, 0), 16, names("head_right", "head_pin_*", "sensor_module", "lens_*", "ir_led_*", "pinion_16T", "tilt_inner_shaft_d1.5")),
    ("head screw", names("head_screw*"), (-1, 0, 0), 12, names("head_left", "head_right", "sensor_module", "pinion_16T")),
    ("light ring from the front", names("light_ring"), (0, 1, 0), 12, names("head_left", "head_right", "sensor_module", "lens_*", "ir_led_*")),
    ("pan tube into yoke", names("pan_tube*", "bushing_*"), (0, 0, -1), 25, names("yoke")),
    ("head + shaft down into yoke", HEAD_SET, (0, 0, 1), 60, names("yoke", "pan_tube*", "bushing_*")),
    ("wave washer", names("wave_washer"), (0, 0, 1), 12, names("yoke") + HEAD_SET),
    ("left axle", names("tilt_axle_L"), (-1, 0, 0), 8, names("yoke", "wave_washer") + HEAD_SET),
    ("right axle", names("tilt_axle_R"), (1, 0, 0), 8, names("yoke", "wave_washer") + HEAD_SET),
    ("plug behind the flex", names("disc_plug"), (0, -1, 0), 12, names("yoke") + HEAD_SET),
    ("bearings + gears onto pan tube", names("bearing_tube_*", "gear_tube_*"), (0, 0, -1), 30, names("yoke", "pan_tube*") + HEAD_SET),
    ("bearing, gear, magnet onto inner shaft", names("bearing_inner_lower*", "gear_inner_38T", "magnet_S*"), (0, 0, -1), 12, names("tilt_inner_shaft_d1.5", "bearing_tube_*", "gear_tube_*")),
    ("pan motor from below", PAN_M, (0, 0, -1), 40, names("column_right")),
    ("tilt motor from below", TILT_M, (0, 0, -1), 40, names("column_left")),
    ("idler meshed with the main axis", IDL_SET, (0, 1, 0), 20, AXIS_SET),
    ("both axes into left half", AXIS_SET + IDL_SET, (1, 0, 0), 30, names("column_left") + TILT_M),
    ("sensor PCB into left half", PCB_SET, (1, 0, 0), 30, names("column_left") + TILT_M + AXIS_SET + IDL_SET),
    ("right half", names("column_right") + PAN_M, (1, 0, 0), 30, names("column_left") + TILT_M + AXIS_SET + IDL_SET + PCB_SET),
    ("column screws", names("column_screw*"), (1, 0, 0), 15, names("column_right", "column_left") + PAN_M),
    ("tripod insert", names("V_tripod*"), (0, 0, -1), 12, names("V_case_body")),
    ("column down into the case", COL_ALL, (0, 0, 1), 85, names("V_case_body")),
    ("M2 screws from behind", names("V_screw_M2x5*"), (0, -1, 0), 40, names("V_case_body") + COL_ALL),
    ("camera board", ISP_SET, (0, -1, 0), 30, names("V_case_body", "V_screw_M2x5*") + COL_ALL),
    ("Pi + HAT", STACK_SET, (0, -1, 0), 30, names("V_case_body") + COL_ALL + ISP_SET),
    ("back cover", names("V_case_cover"), (0, -1, 0), 20, names("V_case_body") + STACK_SET),
    ("M2.5 screws", names("V_screw_M2.5*"), (0, -1, 0), 20, names("V_case_body", "V_case_cover") + STACK_SET),
    ("debug port cap", names("V_cap*"), (1, 0, 0), 6, names("V_case_body") + STACK_SET),
]
report += ["", "== assembly paths (straight line, rigid parts; cables and FPC excluded) =="]
done = set()
for title, mov, d, dist, base_ in STEPS:
    hits = {}
    ts = [0.0, 0.3, 0.7, 1.2, 2.0, 3.0]
    while ts[-1] < dist:
        ts.append(ts[-1] + 1.5)
    for t in ts:
        for n1 in mov:
            s1 = SH[n1][0].copy()
            s1.translate(V(*d) * t)
            for n2 in base_:
                if n2 in mov or (t == 0 and (pair_in(n1, n2, INTENDED) or "screw" in (SH[n1][1], SH[n2][1]))):
                    continue
                if "screw" in (SH[n1][1], SH[n2][1]) and t < 6:              # thread engagement
                    continue
                v = vol_common(s1, SH[n2][0])
                if v > 0.01:
                    k = (n1, n2)
                    hits[k] = max(hits.get(k, (0, 0)), (v, t))
    done |= set(mov)
    report.append("%-42s %s" % (title, "clear" if not hits else "BLOCKED " + "; ".join("%s/%s %.2f mm3 at %.1f mm" % (a_, b_, v, t) for (a_, b_), (v, t) in sorted(hits.items())[:6])))
left_ = [n for n, s, g, r in parts if n not in done and g not in ("fpc", "wire", "cable", "chip") and "V_ISP" not in n]
report.append("parts without a step: " + (", ".join(left_) if left_ else "none"))

report += ["", "== electronics variants =="]
fov_l = fov_box(60.0)
for vr in ("V",):
    bb = ENCL[vr].BoundBox
    report.append("%s enclosure  x %.1f..%.1f  y %.1f..%.1f  z %.1f..%.1f  (%.1f x %.1f, base height %.1f mm, head top %.1f mm)" %
                  (vr, bb.XMin, bb.XMax, bb.YMin, bb.YMax, bb.ZMin, bb.ZMax, bb.XLength, bb.YLength, -bb.ZMin,
                   -bb.ZMin + ZT + HEAD_R))
    obst = housing.fuse(ENCL[vr])
    worst = []
    for pa in range(0, 360, 30):
        lim = None
        for ta in range(-20, 35, 5):
            f2 = fov_l.copy()
            f2.rotate(APEX, EX, ta)
            f2.rotate(O, EZ, pa)
            if vol_common(f2, obst) < 0.01:
                lim = ta
                break
        worst.append("%d:%s" % (pa, lim))
    report.append("   lowest tilt with a clear frame (60 mm frustum, column + enclosure) per pan angle: " + " ".join(worst))
    c = CAB[vr]
    report.append("   cable runs (polyline): sensor flex tail %.0f mm; camera USB cable %.0f mm" % (c["tail"], c["usb"]))

report += ["", "== camera flex, 6 x %.0f mm ==" % FPC_L]
for what, ln in FPC_RUN:
    report.append("%-40s %5.1f mm" % (what, ln))
tot = sum(x[1] for x in FPC_RUN)
report.append("%-40s %5.1f mm   (user: %.0f mm; drawing: %.2f mm from the camera body to the edge of the ISP board)" % ("total", tot, FPC_L, FPC_L_DRW))
report.append("creased folds: none; two rolled turns of radius %.1f mm that do not move; bend off the yoke %.1f mm, S-bend behind the column %.1f mm" % (FR, RB, RS))
report.append("the pan loop works between %.1f and %.1f mm, so a free flex length of %.1f to %.1f mm fits" %
              (FP["pan_range"][0], FP["pan_range"][1], tot - FP["pan_len"] + FP["pan_range"][0], tot - FP["pan_len"] + FP["pan_range"][1]))
report.append("smallest bend radius of the moving loops: tilt %.1f mm, pan %.1f mm" % (FP["tilt_rmin"], FP["pan_rmin"]))
SOLID = [p for p in parts if p[2] not in ("fpc", "wire", "cable", "glass")]
CLR = 0.3                          # the strips are checked 0.3 mm thick


def flex_hits(shape, skip=()):
    return ["%s=%.3f" % (n, v) for n, v in ((n, vol_common(shape, q)) for n, q in skip) if v > 0.002]


for ang in sorted(int(a) for a in FP["tilt"]):
    st_ = tilt_strip(ang, CLR)
    hits = flex_hits(st_, [(n, moved(q, r, 0, ang)) for n, q, g, r in SOLID if r is not RIG_STATIC])
    report.append("tilt loop %+4d : %s" % (ang, ", ".join(hits) if hits else "clear"))
for ang in range(-170, 171, 20):
    st_ = pan_strip(ang, CLR)
    hits = flex_hits(st_, [(n, moved(q, r, ang, 0)) for n, q, g, r in SOLID])
    report.append("pan loop %+4d : %s" % (ang, ", ".join(hits) if hits else "clear"))
for nm in ("fpc_head", "fpc_tilt_loop", "fpc_turn_1", "fpc_turn_2", "fpc_out"):
    q_, r_ = [(p[1], p[3]) for p in parts if p[0] == nm][0]
    bad = []
    for n, q, g, r in SOLID:
        v = sum(max(0.0, vol_common(e, q)) for e in q_.Solids)
        if v > 0.002:
            bad.append("%s=%.3f" % (n, v))
    report.append("%-14s : %s" % (nm, ", ".join(bad) if bad else "clear"))
top = max(q[1] for c in FP["tilt"].values() for q in c)
back_ = min(q[0] for c in FP["tilt"].values() for q in c)
report.append("free loop: rises %.1f mm above the head, reaches back to y = %.1f (case: %.1f)" % (top - HEAD_R, back_, ENCL["V"].BoundBox.YMin))
VH, VT = 21.6, 25.9                # half the vertical angle of view, 16:9 and 4:3 picture (78 deg diagonal)
report.append("lowest point of the picture with the camera hanging from a ceiling: %.0f deg (16:9) / %.0f deg (4:3) below the horizon at full tilt" % (TILT_MAX + VH, TILT_MAX + VT))
report.append("the wide end of the flex passes no closed opening: groove, disc notch and column seam are all open on one side while assembling")
with open(os.path.join(OUT, "interference_v6.txt"), "w") as f:
    f.write("\n".join(report))
print("\n".join(report))
print("parts:", len(parts))
