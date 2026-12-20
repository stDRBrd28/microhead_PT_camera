# -*- coding: utf-8 -*-
"""
Generate the KiCad 10 project of the micro PTZ v6 control HAT from hat_design.py:

  microptz_hat.kicad_pro / .kicad_sch / .kicad_pcb
  microptz_hat.kicad_sym, microptz_hat.pretty/   (custom symbols / footprints)
  sym-lib-table, fp-lib-table

Run with KiCad's own Python (it has pcbnew):
  "C:/Program Files/KiCad/10.0/bin/python.exe" gen_kicad.py
Then check_kicad.py runs ERC / DRC and writes the PDF, renders and BOM.
"""
import os
import sys
import math
import uuid
import json

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import kisexpr as S                      # noqa: E402
import hat_design as D                   # noqa: E402

KI = os.environ.get("KICAD_SHARE", "C:/Program Files/KiCad/10.0/share/kicad")
PROJ = "microptz_hat"
LIB = PROJ
NS = uuid.UUID("6d1c7c1e-2f43-4c55-9d2e-7a2b0f6f6a01")
ROOT_UUID = str(uuid.uuid5(NS, "root"))
DATE = "2026-12-15"                 # design date: title blocks, and in place of "now" in all outputs
REV = "0.1"


def uid(*k):
    return str(uuid.uuid5(NS, "/".join(map(str, k))))


# ============================================================================ custom symbols
def box_symbol(name, ref, left, right, desc, fp, ds, width=17.78):
    n = max(len(left), len(right))
    top = math.ceil((n - 1) / 2) * 2.54
    xh = width / 2
    out = ['(symbol "%s" (pin_names (offset 1.016)) (exclude_from_sim no) (in_bom yes) (on_board yes)' % name,
           '(property "Reference" "%s" (at %.2f %.2f 0) (effects (font (size 1.27 1.27)) (justify left)))' % (ref, -xh, top + 3.81),
           '(property "Value" "%s" (at %.2f %.2f 0) (effects (font (size 1.27 1.27)) (justify left)))' % (name, -xh, top - n * 2.54 - 1.27),
           '(property "Footprint" "%s" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))' % fp,
           '(property "Datasheet" "%s" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))' % ds,
           '(property "Description" "%s" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))' % desc,
           '(symbol "%s_0_1" (rectangle (start %.2f %.2f) (end %.2f %.2f) (stroke (width 0.254) (type default)) (fill (type background))))'
           % (name, -xh, top + 2.54, xh, top - n * 2.54 + 1.27),
           '(symbol "%s_1_1"' % name]
    for side, lst in ((-1, left), (1, right)):
        for k, p in enumerate(lst):
            if p is None:
                continue
            num, pname, et = p
            x = side * (xh + 2.54)
            out.append('(pin %s line (at %.2f %.2f %d) (length 2.54) (name "%s" (effects (font (size 1.27 1.27)))) '
                       '(number "%s" (effects (font (size 1.27 1.27)))))' % (et, x, top - k * 2.54, 0 if side < 0 else 180, pname, num))
    out.append("))")
    return S.parse("\n".join(out))


B, I, O, PI, PO, NCP = "bidirectional", "input", "output", "power_in", "power_out", "no_connect"
CUSTOM = {
    "CH334F": box_symbol(
        "CH334F", "U",
        [("19", "V5", PI), ("20", "VDD33", PO), None, ("16", "~{RESET}/CDP", I), ("18", "PSELF", I),
         ("1", "~{OVCUR}", I), ("24", "~{PWREN}", O), None, ("22", "LED1", B), ("23", "LED2", B),
         ("13", "LED3/SCL", B), ("21", "LED4/SDA", B), None, ("4", "XI", I), ("3", "XO", O), None,
         ("2", "NC", NCP), ("17", "NC", NCP), ("25", "GND(EP)", PI)],
        [("15", "DPU", B), ("14", "DMU", B), None, ("12", "DP1", B), ("11", "DM1", B), None, ("10", "DP2", B),
         ("9", "DM2", B), None, ("8", "DP3", B), ("7", "DM3", B), None, ("6", "DP4", B), ("5", "DM4", B)],
        "USB2.0 4-port hub (MTT), QFN-24 4x4", "Package_DFN_QFN:QFN-24-1EP_4x4mm_P0.5mm_EP2.6x2.6mm",
        "https://www.wch-ic.com/products/CH334.html", 20.32),
    "RP2040-Zero": box_symbol(
        "RP2040-Zero", "U",
        [("23", "5V", PI), ("21", "3V3", PO), ("22", "GND", PI), None,
         ("17", "GP26/ADC0", B), ("18", "GP27/ADC1", B), ("19", "GP28/ADC2", B), ("20", "GP29/ADC3", B)],
        [(str(i + 1), "GP%d" % i, B) for i in range(16)],
        "Waveshare RP2040-Zero, castellated edge pads (P1 1..23); 5V is tied to its USB VBUS",
        LIB + ":RP2040-Zero_Castellated", "https://www.waveshare.com/wiki/RP2040-Zero", 17.78),
    # host-side (downstream) micro-B receptacle: all pins passive (the stock symbol makes VBUS/GND power outputs)
    "USB_Micro_B_Receptacle": box_symbol(
        "USB_Micro_B_Receptacle", "J",
        [("1", "VBUS", "passive"), ("2", "D-", "passive"), ("3", "D+", "passive"), ("4", "ID", "passive"),
         ("5", "GND", "passive"), ("SH", "Shield", "passive")], [],
        "USB micro-B receptacle (used as a host/downstream port)", "", "", 10.16),
}


# ============================================================================ symbol library access
_libcache = {}


def lib_symbol(lib_id):
    lib, name = lib_id.split(":")
    if lib == LIB:
        return S.parse(S.dump(CUSTOM[name]))          # deep copy
    if lib not in _libcache:
        with open(os.path.join(KI, "symbols", lib + ".kicad_sym"), encoding="utf-8") as f:
            _libcache[lib] = S.top_symbols(S.parse(f.read()))
    return S.flatten(_libcache[lib], name)


def rot(px, py, r):
    a = math.radians(r)
    return px * math.cos(a) - py * math.sin(a), px * math.sin(a) + py * math.cos(a)


def snap(v, g=0.01):
    return round(v / g) * g


def sym_bbox(sym):
    xs, ys = [], []

    def walk(x):
        for c in x:
            if isinstance(c, list) and c:
                if c[0] in ("start", "end", "xy", "center", "mid") and len(c) >= 3:
                    try:
                        xs.append(float(c[1]))
                        ys.append(float(c[2]))
                    except ValueError:
                        pass
                if c[0] != "property":
                    walk(c)
    for sub in S.find_all(sym, "symbol"):
        walk(sub)
    for p in S.pins(sym):
        xs.append(p[3])
        ys.append(p[4])
    return min(xs), min(ys), max(xs), max(ys)


# ============================================================================ schematic
class Sheet:
    def __init__(self):
        self.items = []
        self.libs = {}
        self.pwr = 0
        self.netpins = {}           # net -> [(ref, pin)]

    def fx(self, s=1.27, hide=False, just=None, face=None, bold=False):
        f = ["font"]
        if face:
            f.append(["face", S.esc(face)])
        f.append(["size", s, s])
        if bold:
            f.append(["bold", "yes"])
        e = ["effects", f]
        if just:
            e.append(["justify"] + just.split())
        if hide:
            e.append(["hide", "yes"])
        return e

    def label(self, net, x, y, ang):
        just = "left bottom" if ang in (0, 90) else "right bottom"
        self.items.append(["label", S.esc(net), ["at", snap(x), snap(y), ang], ["fields_autoplaced", "yes"],
                           self.fx(just=just), ["uuid", S.Q(uid("lbl", net, round(x, 2), round(y, 2)))]])

    def wire(self, x1, y1, x2, y2):
        self.items.append(["wire", ["pts", ["xy", snap(x1), snap(y1)], ["xy", snap(x2), snap(y2)]],
                           ["stroke", ["width", 0], ["type", "default"]], ["uuid", S.Q(uid("w", x1, y1, x2, y2))]])

    def noconn(self, x, y):
        self.items.append(["no_connect", ["at", snap(x), snap(y)], ["uuid", S.Q(uid("nc", round(x, 2), round(y, 2)))]])

    def text(self, s, x, y, size=1.5, bold=False):
        self.items.append(["text", S.esc(s), ["exclude_from_sim", "no"], ["at", x, y, 0],
                           self.fx(size, just="left bottom", bold=bold), ["uuid", S.Q(uid("t", s, x, y))]])

    def rect(self, x0, y0, x1, y1):
        self.items.append(["rectangle", ["start", x0, y0], ["end", x1, y1],
                           ["stroke", ["width", 0.2], ["type", "dash"]], ["fill", ["type", "none"]],
                           ["uuid", S.Q(uid("r", x0, y0))]])

    def symbol(self, ref, lib_id, value, fp, pinnets, x, y, r=0, fields=None, power=False):
        sym = lib_symbol(lib_id)
        if lib_id not in self.libs:
            ls = S.parse(S.dump(sym))
            ls[1] = S.Q(lib_id)
            self.libs[lib_id] = ls
        pins = S.pins(sym)
        known = {p[0] for p in pins}
        missing = known - set(pinnets)
        extra = set(pinnets) - known
        assert not missing, "%s: pins without a net entry: %s" % (ref, sorted(missing))
        assert not extra, "%s: nets for unknown pins: %s" % (ref, sorted(extra))
        su = uid("sym", ref)
        # fields: reference above, value below the rotated bbox
        bx0, by0, bx1, by1 = sym_bbox(sym)
        corners = [rot(px, py, r) for px in (bx0, bx1) for py in (by0, by1)]
        dx0, dx1 = min(c[0] for c in corners), max(c[0] for c in corners)
        dy0, dy1 = min(-c[1] for c in corners), max(-c[1] for c in corners)
        fa = 90 if r in (90, 270) else 0
        two_pin = len(known) <= 2
        cx = x + (dx0 + dx1) / 2
        if two_pin:
            rp, vp = (cx, y + dy0 - 1.0, "bottom"), (cx, y + dy1 + 1.0, "top")
        else:
            rp, vp = (x + dx0, y + dy0 - 1.0, "left bottom"), (x + dx0, y + dy1 + 1.0, "left top")
        props = [("Reference", ref, rp, power), ("Value", value, vp, False)]
        inst = ["symbol", ["lib_id", S.Q(lib_id)], ["at", x, y, r], ["unit", 1], ["exclude_from_sim", "no"],
                ["in_bom", "no" if power else "yes"], ["on_board", "no" if power else "yes"], ["dnp", "no"],
                ["uuid", S.Q(su)]]
        for k, v, (px, py, just), hide in props:
            inst.append(["property", S.Q(k), S.esc(v), ["at", snap(px), snap(py), fa], self.fx(hide=hide, just=just)])
        hidden = [("Footprint", fp), ("Datasheet", "~"), ("Description", "")]
        for k, v in (fields or {}).items():
            hidden.append((k, v))
        for k, v in hidden:
            inst.append(["property", S.Q(k), S.esc(v), ["at", x, y, 0], self.fx(hide=True)])
        for num in sorted(known, key=lambda s: (len(s), s)):
            inst.append(["pin", S.Q(num), ["uuid", S.Q(uid("pin", ref, num))]])
        inst.append(["instances", ["project", S.Q(PROJ), ["path", S.Q("/" + ROOT_UUID), ["reference", S.Q(ref)], ["unit", 1]]]])
        self.items.append(inst)
        # pins: one stub + label per pin position (stacked pins share it)
        groups = {}
        for num, name, et, px, py, ang, ln, hid in pins:
            groups.setdefault((round(px, 3), round(py, 3), ang), []).append(num)
        for (px, py, ang), nums in groups.items():
            nets = {pinnets[n] for n in nums}
            assert len(nets) == 1, "%s: stacked pins %s on different nets %s" % (ref, nums, nets)
            net = nets.pop()
            rx, ry = rot(px, py, r)
            X, Y = x + rx, y - ry
            ox, oy = rot(-math.cos(math.radians(ang)), -math.sin(math.radians(ang)), r)
            dx, dy = round(ox), round(-oy)
            for n in nums:
                if net is not None:
                    self.netpins.setdefault(net, []).append((ref, n))
            if net is None:
                self.noconn(X, Y)
                continue
            L = 2.54
            self.wire(X, Y, X + dx * L, Y + dy * L)
            a = {(1, 0): 0, (0, -1): 90, (-1, 0): 180, (0, 1): 270}[(dx, dy)]
            self.label(net, X + dx * L, Y + dy * L, a)
        return su

    def write(self, path, title):
        sch = ["kicad_sch", ["version", "20260306"], ["generator", S.Q("eeschema")], ["generator_version", S.Q("10.0")],
               ["uuid", S.Q(ROOT_UUID)], ["paper", S.Q("A3")],
               ["title_block", ["title", S.esc(title)], ["date", S.Q(DATE)], ["rev", S.Q(REV)],
                ["company", S.esc("micro PTZ v6")],
                ["comment", 1, S.esc("生成: cad/hat/gen_kicad.py（hat_design.py が元データ。直接編集すると再生成で上書き）")],
                ["comment", 2, S.esc("基板 65x30mm 0.8t 4層 / Pi Zero 2 W の下面に付ける下付け HAT")]],
               ["lib_symbols"] + list(self.libs.values())]
        sch += self.items
        sch.append(["sheet_instances", ["path", S.Q("/"), ["page", S.Q("1")]]])
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            f.write(S.dump(sch) + "\n")


def build_schematic():
    sh = Sheet()
    sym_uuid = {}
    for ref, lib_id, value, fp, pinnets, fields in D.PARTS:
        x, y, r = D.SCH[ref]
        sym_uuid[ref] = sh.symbol(ref, lib_id, value, fp, pinnets, x, y, r, fields)
    for i, net in enumerate(D.PWR_FLAGS):
        x, y = D.SCH_FLAGS[net]
        sh.symbol("#FLG%02d" % (i + 1), "power:PWR_FLAG", "PWR_FLAG", "", {"1": net}, x, y, 0, power=True)
    for title, x0, y0, x1, y1 in D.SCH_BLOCKS:
        sh.rect(x0, y0, x1, y1)
        sh.text(title, x0 + 1.5, y0 + 4.5, 2.2, True)
    for x, y, lines in D.SCH_NOTES:
        for i, s in enumerate(lines):
            sh.text(s, x, y + i * 3.6, 2.0 if i == 0 else 1.6, i == 0)
    sh.write(os.path.join(HERE, PROJ + ".kicad_sch"), "micro PTZ v6 制御HAT 回路図")
    # custom symbol library file
    lib = ["kicad_symbol_lib", ["version", "20241209"], ["generator", S.Q("microptz_gen")]] + list(CUSTOM.values())
    with open(os.path.join(HERE, LIB + ".kicad_sym"), "w", encoding="utf-8", newline="\n") as f:
        f.write(S.dump(lib) + "\n")
    return sym_uuid, sh.netpins


# ============================================================================ custom footprints
def write_footprints():
    d = os.path.join(HERE, LIB + ".pretty")
    os.makedirs(d, exist_ok=True)

    def fpfile(name, body):
        with open(os.path.join(d, name + ".kicad_mod"), "w", encoding="utf-8", newline="\n") as f:
            f.write(S.dump(S.parse(body)) + "\n")

    st = lambda w, layer: '(stroke (width %s) (type solid)) (fill no) (layer "%s")' % (w, layer)
    fpfile("Pogo_SMD_D2.0", """(footprint "Pogo_SMD_D2.0" (version 20241229) (generator "microptz_gen") (layer "F.Cu")
      (descr "SMD pogo pin, flange dia 2.0, pad dia 1.6. Place on B side against a Pi test pad.") (tags "pogo spring")
      (property "Reference" "REF**" (at 0 -1.8 0) (layer "F.SilkS") (effects (font (size 0.7 0.7) (thickness 0.12))))
      (property "Value" "Pogo" (at 0 1.8 0) (layer "F.Fab") (effects (font (size 0.7 0.7) (thickness 0.1))))
      (attr smd)
      (fp_circle (center 0 0) (end 1.0 0) %s)
      (fp_circle (center 0 0) (end 1.05 0) %s)
      (pad "1" smd circle (at 0 0) (size 1.6 1.6) (layers "F.Cu" "F.Paste" "F.Mask")))""" % (st(0.1, "F.Fab"), st(0.05, "F.CrtYd")))

    fpfile("MountingHole_M2.5_Head", """(footprint "MountingHole_M2.5_Head" (version 20241229) (generator "microptz_gen") (layer "F.Cu")
      (descr "NPTH 2.75 for M2.5. F courtyard = screw head d%(h)s, B courtyard = spacer d%(s)s") (tags "mounting hole M2.5")
      (property "Reference" "REF**" (at 0 -3 0) (layer "F.Fab") (effects (font (size 0.5 0.5) (thickness 0.08))))
      (property "Value" "M2.5" (at 0 3 0) (layer "F.Fab") (effects (font (size 0.5 0.5) (thickness 0.08))))
      (attr exclude_from_pos_files exclude_from_bom)
      (fp_circle (center 0 0) (end %(hr)s 0) %(fab)s)
      (fp_circle (center 0 0) (end %(hr)s 0) %(fc)s)
      (fp_circle (center 0 0) (end %(sr)s 0) %(bc)s)
      (pad "" np_thru_hole circle (at 0 0) (size 2.75 2.75) (drill 2.75) (layers "*.Cu" "*.Mask")))""" % dict(
        h=D.SCREW_HEAD_D, s=D.SPACER_D, hr=D.SCREW_HEAD_D / 2, sr=D.SPACER_D / 2,
        fab=st(0.1, "F.Fab"), fc=st(0.05, "F.CrtYd"), bc=st(0.05, "B.CrtYd")))

    # J3: SHOU HAN FPC 0.5-10P CTXJ-H1.2 (LCSC C53282326): 0.5 mm FFC, 10 contacts, bottom contact, slider,
    # 1.2 mm high.  Land pattern from LCSC's footprint for the part (pads 0.3 x 1.2, mounting pads 2.0 x 1.7 at
    # +-4.25 / +2.55, body 11.0 wide from +0.60 to +4.84 in front of the pad row).  Origin as in KiCad's
    # Molex 54548-1071 footprint (the part it replaces), the pad row 0.05 further from the board edge.
    y0 = -0.975
    fpc = ["""(footprint "FFC_SHOUHAN_FPC-0.5-10P-CTXJ-H1.2" (version 20241229) (generator "microptz_gen") (layer "F.Cu")
      (descr "SHOU HAN FPC 0.5-10P CTXJ-H1.2 (LCSC C53282326): FFC/FPC 0.5 mm, 10 bottom contacts, slider, 1.2 mm high")
      (tags "FFC FPC connector 0.5mm")
      (property "Reference" "REF**" (at 0 %.3f 0) (layer "F.SilkS") (effects (font (size 0.7 0.7) (thickness 0.12))))
      (property "Value" "FPC 0.5-10P" (at 0 %.3f 0) (layer "F.Fab") (effects (font (size 0.7 0.7) (thickness 0.1))))
      (attr smd)""" % (y0 - 1.4, y0 + 2.2)]
    fpc.append('(fp_rect (start -5.5 %.3f) (end 5.5 %.3f) %s)' % (y0 + 0.60, y0 + 4.84, st(0.1, "F.Fab")))
    fpc.append('(fp_line (start -5.5 %.3f) (end 5.5 %.3f) %s)' % (y0 + 3.74, y0 + 3.74, st(0.1, "F.Fab")))   # slider
    fpc.append('(fp_rect (start -5.75 %.3f) (end 5.75 %.3f) %s)' % (y0 - 0.85, y0 + 5.09, st(0.05, "F.CrtYd")))
    for x in (-5.62, 5.62):
        fpc.append('(fp_line (start %.2f %.3f) (end %.2f %.3f) %s)' % (x, y0 + 0.72, x, y0 + 1.45, st(0.12, "F.SilkS")))
        fpc.append('(fp_line (start %.2f %.3f) (end %.2f %.3f) %s)' % (x, y0 + 3.65, x, y0 + 4.96, st(0.12, "F.SilkS")))
    fpc.append('(fp_line (start -5.62 %.3f) (end 5.62 %.3f) %s)' % (y0 + 4.96, y0 + 4.96, st(0.12, "F.SilkS")))
    fpc.append('(fp_line (start -2.6 %.3f) (end -2.6 %.3f) %s)' % (y0 - 0.75, y0 - 0.2, st(0.12, "F.SilkS")))   # pin 1
    for n in range(10):
        fpc.append('(pad "%d" smd rect (at %.2f %.3f) (size 0.3 1.2) (layers "F.Cu" "F.Paste" "F.Mask"))' % (n + 1, -2.25 + 0.5 * n, y0))
    for x in (-4.25, 4.25):
        fpc.append('(pad "MP" smd rect (at %.2f %.3f) (size 2.0 1.7) (layers "F.Cu" "F.Paste" "F.Mask"))' % (x, y0 + 2.55))
    fpcfile = "\n".join(fpc) + ")"
    fpfile("FFC_SHOUHAN_FPC-0.5-10P-CTXJ-H1.2", fpcfile)

    # RP2040-Zero: 18 x 23.5, origin = centre, USB-C at +y. Castellated pads 2.54 pitch, first 1.59 from the USB end.
    W, H = 18.0, 23.5
    pads = []
    for k in range(9):
        y = H / 2 - 1.59 - 2.54 * k
        pads.append((str(k + 1), -W / 2 + 0.2, y, 1.4, 1.5))                 # GP0..GP8, left side
    right = ["23", "22", "21", "20", "19", "18", "17", "16", "15"]           # 5V GND 3V3 GP29 28 27 26 15 14
    for k, n in enumerate(right):
        pads.append((n, W / 2 - 0.2, H / 2 - 1.59 - 2.54 * k, 1.4, 1.5))
    for j in range(5):
        pads.append((str(10 + j), -W / 2 + 3.92 + 2.54 * j, -H / 2 + 0.2, 1.5, 1.4))   # GP9..GP13, far edge
    body = ["""(footprint "RP2040-Zero_Castellated" (version 20241229) (generator "microptz_gen") (layer "F.Cu")
      (descr "Waveshare RP2040-Zero soldered flat by its castellated edge (P1 pins 1-23). Underside pads GP17-25 unused: no exposed copper under the module.")
      (tags "RP2040 module castellated")
      (property "Reference" "REF**" (at 0 -6 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))
      (property "Value" "RP2040-Zero" (at 0 0 0) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))
      (attr smd)"""]
    body.append('(fp_rect (start %.2f %.2f) (end %.2f %.2f) %s)' % (-W / 2, -H / 2, W / 2, H / 2, st(0.1, "F.Fab")))
    body.append('(fp_rect (start -4.47 4.99) (end 4.47 12.35) %s)' % st(0.1, "F.Fab"))       # USB-C (overhang 0.6)
    body.append('(fp_text user "USB-C" (at 0 9.5 0) (layer "F.Fab") (effects (font (size 0.8 0.8) (thickness 0.1))))')
    body.append('(fp_rect (start -9.68 -12.4) (end 9.68 12.6) (stroke (width 0.05) (type solid)) (fill no) (layer "F.CrtYd"))')
    for x0, x1 in ((-9.9, -6.2), (6.2, 9.9)):
        body.append('(fp_line (start %.2f -12.0) (end %.2f -12.0) %s)' % (x0, x1, st(0.12, "F.SilkS").replace(" (fill no)", "")))
    body.append('(fp_line (start -9.9 12.0) (end -4.6 12.0) %s)' % st(0.12, "F.SilkS").replace(" (fill no)", ""))
    body.append('(fp_line (start 4.6 12.0) (end 9.9 12.0) %s)' % st(0.12, "F.SilkS").replace(" (fill no)", ""))
    body.append('(fp_circle (center -10.5 10.16) (end -10.25 10.16) (stroke (width 0.12) (type solid)) (fill yes) (layer "F.SilkS"))')
    for n, x, y, sx, sy in pads:
        body.append('(pad "%s" smd roundrect (at %.3f %.3f) (size %.2f %.2f) (layers "F.Cu" "F.Paste" "F.Mask") (roundrect_rratio 0.15))'
                    % (n, x, y, sx, sy))
    body.append(")")
    fpfile("RP2040-Zero_Castellated", "\n".join(body))


def net_settings():
    """Net classes (widths in mm).  USB: 90 ohm differential on L1/L4 over the plane 0.1 mm below
    (JLC 4-layer 0.8 mm, 3313 prepreg ~0.1 mm, er ~4.1): w 0.15 / gap 0.18 -> about 90 ohm (IPC-2141)."""
    def cls(name, track, clear=0.15, via=0.5, drill=0.3, dpw=0.15, dpg=0.18, prio=0):
        return {"bus_width": 6, "clearance": clear, "diff_pair_gap": dpg, "diff_pair_via_gap": 0.25,
                "diff_pair_width": dpw, "line_style": 0, "microvia_diameter": 0.3, "microvia_drill": 0.1,
                "name": name, "pcb_color": "rgba(0, 0, 0, 0.000)", "priority": prio,
                "schematic_color": "rgba(0, 0, 0, 0.000)", "track_width": track, "tuning_profile": "",
                "via_diameter": via, "via_drill": drill, "wire_width": 6}
    # Default first, then by name: the order KiCad itself saves them in (so a save from KiCad changes nothing)
    classes = [cls("Default", 0.15, prio=2147483647),
               cls("3V3", 0.25, prio=4),
               cls("Motor", 0.3, prio=3),
               cls("Power", 0.5, via=0.6, drill=0.3, prio=2),
               cls("USB", 0.15, prio=1)]
    pats = [("USB", "/*_D+"), ("USB", "/*_D-"),
            ("Power", "/GND"), ("Power", "/+5V"), ("Power", "/VBUS_IN"), ("Power", "/VBUS_CAM"),
            ("Power", "/VBUS_LAN"), ("Power", "/VM"), ("Power", "/+5V_RP"),
            ("Motor", "/M_*"), ("3V3", "/+3V3")]          # ISEN: wide hand routes to R15/R16, thin ADC branch
    return {"classes": classes, "meta": {"version": 5}, "net_colors": None, "netclass_assignments": None,
            "netclass_patterns": [{"netclass": c, "pattern": p} for c, p in pats]}


def write_project_files():
    with open(os.path.join(HERE, "sym-lib-table"), "w", encoding="utf-8", newline="\n") as f:
        f.write('(sym_lib_table\n\t(version 7)\n\t(lib (name "%s") (type "KiCad") (uri "${KIPRJMOD}/%s.kicad_sym") (options "") (descr "micro PTZ HAT"))\n)\n' % (LIB, LIB))
    with open(os.path.join(HERE, "fp-lib-table"), "w", encoding="utf-8", newline="\n") as f:
        f.write('(fp_lib_table\n\t(version 7)\n\t(lib (name "%s") (type "KiCad") (uri "${KIPRJMOD}/%s.pretty") (options "") (descr "micro PTZ HAT"))\n)\n' % (LIB, LIB))
    pro = os.path.join(HERE, PROJ + ".kicad_pro")
    data = {}
    if os.path.exists(pro):
        try:
            data = json.load(open(pro, encoding="utf-8"))
        except ValueError:
            data = {}
    data.setdefault("meta", {"filename": PROJ + ".kicad_pro", "version": 3})
    data.setdefault("board", {})
    data.setdefault("schematic", {})
    data["text_variables"] = {"REV": REV}
    data["net_settings"] = net_settings()
    with open(pro, "w", encoding="utf-8", newline="\n") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    with open(os.path.join(HERE, PROJ + ".kicad_dru"), "w", encoding="utf-8", newline="\n") as f:
        f.write("""(version 1)
# Board minimum for hole clearance is 0.15 only because of J4 below; everything else keeps 0.25.
(rule "hole clearance"
  (constraint hole_clearance (min 0.25)))
# J4 (XKB U254-051T-4BH83-F1S): the library footprint's locating pegs sit 0.18-0.20 mm from its own pads
(rule "J4 pegs"
  (condition "A.memberOfFootprint('J4') && B.memberOfFootprint('J4')")
  (constraint hole_clearance (min 0.15)))
# USB pairs: 90 ohm differential on the 0.8 mm 4-layer stack (geometry to be set from the fab's stack-up)
(rule "USB DP/DM"
  (condition "A.inDiffPair('/*')")
  (constraint skew (max 0.5mm)))
""")


# ============================================================================ PCB
def build_pcb(sym_uuid):
    import pcbnew
    mm = pcbnew.FromMM
    X0, Y0 = 100.0, 70.0                       # board origin on the page

    def P(u, v):
        return pcbnew.VECTOR2I(mm(X0 + u), mm(Y0 + D.PCB_V - v))

    fn = os.path.join(HERE, PROJ + ".kicad_pcb")
    board = pcbnew.NewBoard(fn)
    board.SetCopperLayerCount(4)
    ds = board.GetDesignSettings()
    ds.SetBoardThickness(mm(D.PCB_T))
    ds.m_CopperEdgeClearance = mm(0.3)
    ds.m_HoleClearance = mm(0.15)
    ds.m_TrackMinWidth = mm(0.15)
    tb = board.GetTitleBlock()
    tb.SetTitle("micro PTZ v6 control HAT (placement study)")
    tb.SetDate(DATE)
    tb.SetRevision(REV)
    tb.SetComment(0, "65 x 30 mm, 0.8 mm, 4 layers. F = outward face (parts), B = Pi side (pogo pins, header body)")
    tb.SetComment(1, "Generated by cad/hat/gen_kicad.py from hat_design.py")

    # ---- outline: 65 x 30, R3 corners (same as the Pi Zero)
    r = D.CORNER_R
    U, V = D.PCB_U, D.PCB_V

    def seg(a, b, layer=pcbnew.Edge_Cuts, w=0.05):
        s = pcbnew.PCB_SHAPE(board)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(P(*a))
        s.SetEnd(P(*b))
        s.SetLayer(layer)
        s.SetWidth(mm(w))
        board.Add(s)

    def arc(c, a0, layer=pcbnew.Edge_Cuts, w=0.05):
        s = pcbnew.PCB_SHAPE(board)
        s.SetShape(pcbnew.SHAPE_T_ARC)
        pts = [(c[0] + r * math.cos(math.radians(a)), c[1] + r * math.sin(math.radians(a))) for a in (a0, a0 + 45, a0 + 90)]
        s.SetArcGeometry(P(*pts[0]), P(*pts[1]), P(*pts[2]))
        s.SetLayer(layer)
        s.SetWidth(mm(w))
        board.Add(s)

    seg((r, 0), (U - r, 0))
    seg((U, r), (U, V - r))
    seg((U - r, V), (r, V))
    seg((0, V - r), (0, r))
    arc((U - r, r), 270)
    arc((U - r, V - r), 0)
    arc((r, V - r), 90)
    arc((r, r), 180)

    # ---- nets
    nets = {}

    def net(name):
        if name not in nets:                 # local labels on the root sheet -> "/NAME" (matches the schematic)
            ni = pcbnew.NETINFO_ITEM(board, "/" + name)
            board.Add(ni)
            nets[name] = ni
        return nets[name]

    def load(fpid):
        lib, name = fpid.split(":")
        path = os.path.join(HERE, LIB + ".pretty") if lib == LIB else os.path.join(KI, "footprints", lib + ".pretty")
        fp = pcbnew.FootprintLoad(path, name)
        assert fp is not None, fpid
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        return fp

    def fab_bbox(fp):
        lay = pcbnew.F_Fab if not fp.IsFlipped() else pcbnew.B_Fab
        bb = None
        for g in fp.GraphicalItems():
            if g.GetLayer() == lay and g.GetClass() != "PCB_TEXT" and "TEXT" not in g.GetClass():
                b = g.GetBoundingBox()
                if bb is None:
                    bb = b
                else:
                    bb.Merge(b)
        return bb

    report = []
    placed = {}
    pin_names = {ref: {p[0]: p[1] for p in S.pins(lib_symbol(lib_id))} for ref, lib_id, *_ in D.PARTS}
    for ref, lib_id, value, fpid, pinnets, fields in D.PARTS:
        fp = load(fpid)
        fp.SetReference(ref)
        fp.SetValue(value)
        fp.SetPath(pcbnew.KIID_PATH("/" + sym_uuid[ref]))
        fp.SetSheetname("Root")
        fp.SetSheetfile(PROJ + ".kicad_sch")
        for k, v in fields.items():
            fp.SetField(k, v)
            f_ = fp.GetField(k)
            f_.SetVisible(False)
            f_.SetLayer(pcbnew.F_Fab)
        board.Add(fp)
        u, v, rdeg, side = D.PLACE[ref]
        anchor = v if isinstance(v, tuple) else None
        fp.SetPosition(P(u, 0 if anchor else v))
        if side == "B":
            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        if rdeg is None:                                     # header: solve orientation from pin positions
            want = {"1": D.HDR_PIN1, "2": (D.HDR_PIN1[0], D.HDR_PIN1[1] + 2.54), "3": (D.HDR_PIN1[0] - 2.54, D.HDR_PIN1[1])}
            for cand in (0, 90, 180, 270):
                fp.SetOrientationDegrees(cand)
                fp.SetPosition(P(u, v))
                fp.SetPosition(fp.GetPosition() + (P(*want["1"]) - fp.FindPadByNumber("1").GetPosition()))
                ok = all((fp.FindPadByNumber(n).GetPosition() - P(*w)).EuclideanNorm() < mm(0.01) for n, w in want.items())
                if ok:
                    report.append("J5: orientation %d on B side matches pins 1/2/3" % cand)
                    break
            else:
                raise SystemExit("header orientation not found")
        else:
            fp.SetOrientationDegrees(rdeg)
        if anchor:
            kind, val = anchor
            bb = fab_bbox(fp)
            if kind == "front":       # outline edge nearest v = 0  (largest KiCad y)
                dy = P(0, val).y - bb.GetBottom()
            else:
                dy = P(0, val).y - bb.GetTop()
            fp.SetPosition(fp.GetPosition() + pcbnew.VECTOR2I(0, dy))
        # nets
        for pad in fp.Pads():
            n = pad.GetNumber()
            if n == "":
                continue
            if n not in pinnets:
                report.append("%s pad %s: no pin in symbol -> left unconnected" % (ref, n))
                continue
            if pinnets[n] is not None:
                pad.SetNet(net(pinnets[n]))
            else:                                # same name eeschema gives an unconnected pin
                nm = "unconnected-(%s-%s-Pad%s)" % (ref, pin_names[ref][n].replace("/", "{slash}"), n)
                if nm not in nets:
                    ni = pcbnew.NETINFO_ITEM(board, nm)
                    board.Add(ni)
                    nets[nm] = ni
                pad.SetNet(nets[nm])
        fp.Value().SetVisible(False)
        # reference designators on the fab layer (assembly drawing); the board is too dense for silk refs
        r_ = fp.Reference()
        r_.SetLayer(pcbnew.B_Fab if fp.IsFlipped() else pcbnew.F_Fab)
        r_.SetTextSize(pcbnew.VECTOR2I(mm(0.5), mm(0.5)))
        r_.SetTextThickness(mm(0.08))
        r_.SetPosition(fp.GetPosition())
        r_.SetTextAngleDegrees(0)
        r_.SetKeepUpright(True)
        placed[ref] = fp

    # ---- mounting holes (board only)
    for i, (u, v) in enumerate(D.HOLES):
        fp = load(LIB + ":MountingHole_M2.5_Head")
        fp.SetReference("H%d" % (i + 1))
        fp.SetAttributes(fp.GetAttributes() | pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
        board.Add(fp)
        fp.SetPosition(P(u, v))
        fp.Reference().SetVisible(False)

    # ---- check pads that must land on fixed points
    def at(ref, pad):
        p = placed[ref].FindPadByNumber(pad).GetPosition()
        return round(pcbnew.ToMM(p.x) - X0, 3), round(D.PCB_V - (pcbnew.ToMM(p.y) - Y0), 3)
    for ref, (u, v) in D.POGO_UV.items():
        got = at(ref, "1")
        assert abs(got[0] - u) < 0.01 and abs(got[1] - v) < 0.01, (ref, got)
        assert placed[ref].IsFlipped(), ref
    report.append("pogo P1-P3 on B side at the Zero 2 W test pads: %s" % {k: at(k, "1") for k in D.POGO_UV})
    report.append("U1 pad1 (GP0) %s, pad23 (5V) %s, pad14 (GP13) %s" % (at("U1", "1"), at("U1", "23"), at("U1", "14")))
    report.append("J5 pad1 %s pad2 %s pad10 %s" % (at("J5", "1"), at("J5", "2"), at("J5", "10")))

    # ---- zones: GND on In1, +5V on In2 (whole board), rule areas
    def poly_zone(pts, layer, name, rule=False, netname=None, **kw):
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        ol = z.Outline()
        ol.NewOutline()
        for (u, v) in pts:
            p = P(u, v)
            ol.Append(p.x, p.y)
        z.SetZoneName(name)
        if rule:
            z.SetIsRuleArea(True)
            z.SetDoNotAllowFootprints(kw.get("fp", False))
            z.SetDoNotAllowTracks(kw.get("tracks", False))
            z.SetDoNotAllowVias(kw.get("vias", False))
            z.SetDoNotAllowPads(False)
            z.SetDoNotAllowZoneFills(kw.get("fill", False))
        else:
            z.SetNet(net(netname))
            z.SetLocalClearance(mm(0.25))
            z.SetMinThickness(mm(0.2))
        board.Add(z)
        return z

    inset = 0.4
    outline = [(inset, inset), (U - inset, inset), (U - inset, V - inset), (inset, V - inset)]
    poly_zone(outline, pcbnew.In1_Cu, "GND plane", netname="GND")
    poly_zone(outline, pcbnew.In2_Cu, "+5V plane", netname="+5V")
    # GND island in the +5V plane under the B-side PI USB pair (see hat_design.USB_GND_ISLAND)
    isl = poly_zone(D.USB_GND_ISLAND, pcbnew.In2_Cu, "USB GND island", netname="GND")
    isl.SetAssignedPriority(1)
    for name, pts in D.KEEPOUT_FP:
        poly_zone(pts, pcbnew.F_Cu, name, rule=True, fp=True)
        for k in range(len(pts)):                      # also drawn, so it shows on the placement drawing
            seg(pts[k], pts[(k + 1) % len(pts)], pcbnew.Cmts_User, 0.1)
    cu, cv = D.PLACE["U1"][0], D.PLACE["U1"][1]
    poly_zone([(cu - 7.6, cv - 10.5), (cu + 7.6, cv - 10.5), (cu + 7.6, cv + 10.4), (cu - 7.6, cv + 10.4)],
              pcbnew.F_Cu, "U1 下（モジュール裏パッドと接触）", rule=True, tracks=True, vias=True, fill=True)
    # screw heads (F) and spacers (B): no tracks or vias under them
    for i, (hu, hv) in enumerate(D.HOLES):
        for layer, r in ((pcbnew.F_Cu, D.SCREW_HEAD_D / 2 + 0.1), (pcbnew.B_Cu, D.SPACER_D / 2 + 0.1)):
            circ = [(hu + r * math.cos(k * math.pi / 12), hv + r * math.sin(k * math.pi / 12)) for k in range(24)]
            poly_zone(circ, layer, "H%d %s" % (i + 1, "ねじ頭" if layer == pcbnew.F_Cu else "スペーサ"),
                      rule=True, tracks=True, vias=True)

    # ---- notes on the board (User.Comments / silk)
    def text(s, u, v, layer, size=1.0, mirror=False):
        t = pcbnew.PCB_TEXT(board)
        t.SetText(s)
        t.SetPosition(P(u, v))
        t.SetLayer(layer)
        t.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size)))
        t.SetTextThickness(mm(size * 0.15))
        if mirror:
            t.SetMirrored(True)
        board.Add(t)
    text("microPTZ HAT r%s" % REV, 45.0, 6.0, pcbnew.B_SilkS, 0.8, mirror=True)   # B side under U1: the F side is full
    text("J2 plug", 15.0, 17.3, pcbnew.Cmts_User, 0.8)
    text("FFC bend", 25.5, 21.7, pcbnew.Cmts_User, 0.8)
    text("pogo on B: PP22/PP23/GND", 21.0, -2.0, pcbnew.Cmts_User, 0.6)

    # ---- body boxes for the case CAD (hat_layout.py reads them): F.Fab / B.Fab outline of every part, (u, v)
    boxes = []
    for ref, lib_id, value, fpid, pinnets, fields in D.PARTS:
        fp = placed[ref]
        lay = pcbnew.B_Fab if fp.IsFlipped() else pcbnew.F_Fab
        xs, ys = [], []
        for g in fp.GraphicalItems():
            if g.GetLayer() == lay and g.GetClass() == "PCB_SHAPE":
                bb, hw = g.GetBoundingBox(), g.GetWidth() / 2
                xs += [bb.GetLeft() + hw, bb.GetRight() - hw]
                ys += [bb.GetTop() + hw, bb.GetBottom() - hw]
        T = pcbnew.ToMM
        boxes.append({"ref": ref, "value": value, "footprint": fpid.split(":")[1], "side": "B" if fp.IsFlipped() else "F",
                      "u0": round(T(min(xs)) - X0, 2), "u1": round(T(max(xs)) - X0, 2),
                      "v0": round(D.PCB_V - (T(max(ys)) - Y0), 2), "v1": round(D.PCB_V - (T(min(ys)) - Y0), 2)})
    with open(os.path.join(HERE, "hat_boxes.json"), "w", encoding="utf-8", newline="\n") as f:
        json.dump({"note": "generated by gen_kicad.py - part outlines (F.Fab/B.Fab) in the HAT (u, v) frame [mm]",
                   "rev": REV, "parts": boxes}, f, indent=1, ensure_ascii=False)

    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(fn, board)
    data = open(fn, "rb").read()                  # KiCad saves CRLF on Windows; the repo keeps LF
    open(fn, "wb").write(data.replace(b"\r\n", b"\n"))
    return report


def main():
    # every KiCad item made from here on gets its UUID from a seeded generator: the same design gives the same
    # .kicad_pcb byte for byte (KiCad also sorts items by UUID when it saves), so git diffs show real changes only
    import pcbnew
    pcbnew.KIID.SeedGenerator(0x6D1C)
    write_footprints()
    write_project_files()
    sym_uuid, netpins = build_schematic()
    rep = build_pcb(sym_uuid)
    with open(os.path.join(HERE, "netlist_from_design.json"), "w", encoding="utf-8") as f:
        json.dump({k: sorted(v) for k, v in sorted(netpins.items())}, f, indent=1, ensure_ascii=False)
    print("\n".join(rep))
    print("nets: %d, parts: %d" % (len(netpins), len(D.PARTS)))


if __name__ == "__main__":
    main()
