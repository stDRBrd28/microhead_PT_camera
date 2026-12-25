# -*- coding: utf-8 -*-
"""
micro PTZ v6 - control HAT layout data (shared by the FreeCAD script and the SVG generator).

Local frame of the HAT  (u, v, w)  [mm]
  * (u, v) = Raspberry Pi Zero 2 W *bottom-view* frame, the frame of the official
    "Zero 2 W Test Pad locations" sheet: v = 0 is the long edge with mini-HDMI / micro-USB,
    u runs 0..65 (u = 65 - x_topview). So the USB test pads can be used as listed.
  * w = normal of the HAT. The HAT hangs UNDER the Pi (bottom HAT, like Zero4U):
      HAT outward face  w = 0  (all parts, up to w = 4.2)
      HAT PCB           w = -0.8 .. 0
      board gap         w = -3.3 .. -0.8  (2x5 header spacer 2.5 mm, pogo pins)
      Pi PCB            w = -4.3 .. -3.3  (its bottom side faces the HAT)
      Pi top parts      w = -7.5 .. -4.3
Run with normal python to write hat_layout_v6.svg.

The HAT parts are NOT typed in here any more: their outlines come from the KiCad placement
(hat/hat_boxes.json, written by hat/gen_kicad.py from hat/hat_design.py). Only the heights
(w1, by footprint) and the RP2040-Zero's own top-side parts are kept in this file.
"""
import json
import os

_HERE = os.path.dirname(os.path.abspath(__file__))

PCB_U, PCB_V, PCB_T = 65.0, 30.0, 0.8
HOLES = [(3.5, 3.5), (61.5, 3.5), (3.5, 26.5), (61.5, 26.5)]
HOLE_D = 2.75
W_HAT0, W_HAT1 = -0.8, 0.0
W_PI0, W_PI1 = -4.3, -3.3
GAP = 2.5

# 40-pin header (bottom view): odd pins on the inner row v=25.23, even pins on the edge row v=27.77,
# pin 1 at the microSD end (u = 56.63).  Only pins 1-10 are fitted (2x5: 5V, GND, UART).
HDR_ROWS = (25.23, 27.77)
HDR_PINS = 10
HDR_SPACER = (45.2, 57.9, 24.0, 29.0)          # u0, u1, v0, v1 of the 2x5 plastic body (2.5 mm, between the boards)
def header_pin_uv(n):
    k = (n - 1) // 2
    return 56.63 - 2.54 * k, HDR_ROWS[(n - 1) % 2]

# Zero 2 W test pads used by pogo pins (bottom-view coordinates from the official sheet)
POGO = [("P1", "USB D+ (USB_DP)", 22.55, 1.92), ("P2", "USB D- (USB_DM)", 24.68, 1.92),
        ("P3", "GND", 17.29, 2.41)]

# outward-face parts: (ref, label, style, u0, u1, v0, v1, w0, w1)
# body height [mm] by footprint name (prefix match); style for the 3D model / drawing
HEIGHT = [("USB_C_Receptacle_GCT_USB4125", 3.2, "conn"), ("USB_Micro-B", 2.6, "conn"), ("JST_SH_", 2.95, "conn"),
          ("Molex_54548", 1.2, "conn"), ("FFC_SHOUHAN", 1.2, "conn"), ("C_1206", 1.8, "cap"), ("C_0805", 1.25, "cap"), ("C_0603", 0.9, "cap"),
          ("C_0402", 0.55, "cap"), ("R_0603", 0.5, "chip"), ("R_0402", 0.35, "chip"), ("Fuse_1206", 0.9, "chip"),
          ("L_0603", 0.9, "chip"), ("L_CommonModeChoke", 1.2, "chip"), ("D_SMF", 1.0, "chip"), ("D_SOD-323", 1.0, "chip"),
          ("D_SOD-523", 0.7, "chip"), ("SOT-23", 1.45, "chip"), ("QFN-24", 0.75, "chip"), ("HTSSOP-16", 1.2, "chip"),
          ("Crystal_SMD_3225", 0.8, "chip")]
LABEL = {
    "J1": "USB-C 電源入力 5V (6P)", "J2": "カメラUSB JST-SH 5P", "J3": "ベース FFC 10P 0.5mm（上辺、差込口は −v 向き）",
    "J4": "micro-USB 有線LANアダプタ用 (ハブ下流)", "U2": "CH334F USB2.0ハブ", "U3": "DRV8833PWP",
    "U4": "USBLC6-2SC6 (LAN側 ESD)", "U5": "TPS2051C カメラ VBUS スイッチ", "U6": "TPS2051C LAN VBUS スイッチ",
    "L1": "USB CMC (Pi側)", "Y1": "12MHz 水晶", "F1": "PTC 2A", "D1": "TVS SMF5.0A", "D2": "B5819WS (RP2040 5V)",
    "D3": "RB521S (ハブリセット)", "FB1": "フェライト (VM)", "C1": "47µF (5V)", "C10": "22µF (VM)",
}


def _hat_from_kicad():
    with open(os.path.join(_HERE, "hat", "hat_boxes.json"), encoding="utf-8") as f:
        data = json.load(f)
    out = []
    for b in data["parts"]:
        if b["side"] != "F" or b["ref"] == "U1":
            continue
        h = [x for x in HEIGHT if b["footprint"].startswith(x[0])]
        assert h, "no height for footprint " + b["footprint"]
        out.append((b["ref"], LABEL.get(b["ref"], "%s %s" % (b["ref"], b["value"])), h[0][2],
                    b["u0"], b["u1"], b["v0"], b["v1"], 0.0, h[0][1]))
    return out


HAT = _hat_from_kicad() + [
    # RP2040-Zero (castellated, soldered flat; 0.6 mm over the v = 0 edge so its USB-C reaches the wall)
    ("U1", "RP2040-Zero", "module", 40.5, 58.5, -0.3, 23.2, 0.0, 1.0),
    ("U1a", "RP2040", "chip", 46.0, 53.0, 10.4, 17.4, 1.0, 1.9),
    ("U1b", "RP2040-Zero USB-C (書込み・デバッグ)", "conn", 45.03, 53.97, -0.9, 6.45, 1.0, 4.2),
    ("U1c", "BOOT", "chip", 41.5, 44.5, 13.4, 15.9, 1.0, 2.5),
    ("U1d", "RESET", "chip", 54.5, 57.5, 13.4, 15.9, 1.0, 2.5),
    ("U1e", "QSPI flash", "chip", 41.8, 45.8, 17.9, 20.9, 1.0, 1.8),
    ("U1f", "WS2812 LED", "chip", 50.0, 52.0, 19.4, 21.4, 1.0, 1.8),
]

# Raspberry Pi Zero 2 W (top-side parts face away from the HAT): (ref, label, style, u0,u1,v0,v1,w0,w1)
PI = [
    ("PI_HDMI", "mini-HDMI", "conn", 47.0, 58.2, -0.5, 7.0, -7.5, -4.3),
    ("PI_USB", "micro-USB OTG（使用不可：ポゴと同じUSB線）", "conn", 19.6, 27.6, -1.0, 4.6, -6.9, -4.3),
    ("PI_PWR", "micro-USB PWR (使わない)", "conn", 7.0, 15.0, -1.0, 4.6, -6.9, -4.3),
    ("PI_SIP", "RP3A0 SiP", "chip", 27.0, 41.0, 8.0, 22.0, -5.6, -4.3),
    ("PI_SD", "microSD", "conn", 53.0, 66.0, 9.0, 21.0, -5.7, -4.3),
    ("PI_CSI", "CSI (未使用)", "conn", 0.0, 4.0, 7.5, 22.5, -5.5, -4.3),
]

# ISP/USB board of the camera, from the module's drawing (26 x 14, PCB 1.0, 4.0 high in all). Local frame (a, b, c):
# b = 0 is the edge with the flex connector, c = 0 PCB back; a runs along the width so that, seen from the component side with
# the flex on top, a = 26 is on the LEFT (the USB connector side).
ISP_A, ISP_B = 26.0, 14.0
ISP = [
    ("ISP_pcb", "カメラISP/USB基板 26×14", "isp", 0.0, ISP_A, 0.0, ISP_B, 0.0, 1.0),
    ("ISP_chip", "ISP（部品の高さは仮定）", "chip", 7.0, 15.0, 8.2, 13.2, 1.0, 1.8),
    ("ISP_mipi", "カメラ FPC の受け口 24P 0.5mm フリップロック", "conn", 0.97, 17.47, 0.0, 6.7, 1.0, 3.2),
    ("ISP_sh5", "USB 5P 1.0mm（差込口は下辺）", "conn", 18.4, 25.5, 9.85, 14.0, 1.0, 4.0),
]

PINMAP = [
    # (RP2040-Zero pin, function, to)   -- cad/hat/hat_design.py is the reference
    ("GP0 / GP1", "out", "カメラ / LAN の VBUS スイッチ EN（既定 ON）"),
    ("GP2 / GP3", "PWM1A / 1B", "DRV8833 BIN1 / BIN2 (チルト)"),
    ("GP4 / GP5", "PWM2A / 2B", "DRV8833 AIN2 / AIN1 (パン)"),
    ("GP6", "out", "DRV8833 nSLEEP"),
    ("GP7", "in (pull-up)", "DRV8833 nFAULT"),
    ("GP8 / GP9", "I2C0 SDA / SCL", "角度センサ パン軸 (FFC)"),
    ("GP10 / GP11", "I2C1 SDA / SCL", "角度センサ 内軸 (FFC)"),
    ("GP12 / GP13", "UART0 TX / RX", "Pi GPIO15 RXD(10) / GPIO14 TXD(8)"),
    ("GP14", "out (OD)", "CH334F RESET#（ダイオード経由）"),
    ("GP26 / GP27", "ADC0 / ADC1", "BISEN / AISEN (電流)"),
    ("GP28", "ADC2", "5V 監視 (分圧)"),
    ("GP16", "WS2812", "基板上LED (状態表示)"),
]

FFC10 = ["M_TILT+", "M_TILT-", "M_PAN-", "M_PAN+", "GND", "3V3", "SDA0", "SCL0", "SDA1", "SCL1"]


def svg(path):
    S, MX, MY = 11.0, 40, 70
    W, H = int(PCB_U * S + 2 * MX + 390), int(PCB_V * S + MY + 230)
    col = {"conn": "#c9cdd3", "chip": "#2b2b2b", "cap": "#c7a35a", "module": "#1f3f8f", "isp": "#3a6b45"}

    def X(u):
        return MX + u * S

    def Y(v):  # v = 0 (USB edge) drawn at the bottom
        return MY + (PCB_V - v) * S

    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" font-family="Segoe UI, Yu Gothic UI, sans-serif">' % (W, H),
         '<rect width="100%" height="100%" fill="#fafaf8"/>',
         '<text x="%d" y="28" font-size="17" font-weight="600">制御HAT 65×30mm（Pi Zero 2 W の下に付ける / 部品面を外側から見た図）</text>' % MX,
         '<text x="%d" y="50" font-size="12" fill="#555">座標は Zero 2 W テストパッド表と同じ裏面視。点線 = Pi 側の部品（反対面）、橙の丸 = ポゴピン（内側面）</text>' % MX]
    o.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" rx="%.1f" fill="#2f7d4f" stroke="#1d5233"/>' %
             (X(0), Y(PCB_V), PCB_U * S, PCB_V * S, 3 * S))
    for u, v in HOLES:
        o.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="#fafaf8" stroke="#c9b26a" stroke-width="3"/>' % (X(u), Y(v), HOLE_D / 2 * S))
    for r, lab, st, u0, u1, v0, v1, w0, w1 in PI:
        o.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="none" stroke="#9fd0b0" stroke-dasharray="4 3"/>' %
                 (X(u0), Y(v1), (u1 - u0) * S, (v1 - v0) * S))
        o.append('<text x="%.1f" y="%.1f" font-size="9" fill="#bfe6cb">%s</text>' % (X(u0) + 2, Y(v0) - 3, lab))
    for n in range(1, HDR_PINS + 1):
        u, v = header_pin_uv(n)
        o.append('<rect x="%.1f" y="%.1f" width="7" height="7" fill="%s"/>' % (X(u) - 3.5, Y(v) - 3.5, "#ffd24a" if n in (2, 4, 6, 8, 10) else "#d8c37a"))
    for n, t in ((2, "5V"), (6, "GND"), (8, "TX"), (10, "RX")):
        u, v = header_pin_uv(n)
        o.append('<text x="%.1f" y="%.1f" font-size="9" fill="#fff" text-anchor="middle">%s</text>' % (X(u), Y(v) - 6, t))
    u, v = header_pin_uv(1)
    o.append('<text x="%.1f" y="%.1f" font-size="9" fill="#fff" text-anchor="middle">1</text>' % (X(u), Y(v) + 14))
    for r, lab, st, u0, u1, v0, v1, w0, w1 in HAT:
        if r in ("U1a", "U1c", "U1d", "U1e", "U1f"):
            fill, op = "#111", 0.9
        else:
            fill, op = col[st], 1.0
        o.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" rx="2" fill="%s" fill-opacity="%.2f" stroke="#000" stroke-opacity="0.35"/>' %
                 (X(u0), Y(v1), (u1 - u0) * S, (v1 - v0) * S, fill, op))
    for r, lab, *_ in POGO:
        pass
    for r, lab, u, v in POGO:
        o.append('<circle cx="%.1f" cy="%.1f" r="6" fill="#e08a2c" stroke="#7a4310"/>' % (X(u), Y(v)))
    tags = {"J1": "J1", "J2": "J2", "J3": "J3", "J4": "J4", "U1": "U1 RP2040-Zero", "U2": "U2", "U3": "U3", "U4": "U4", "U5": "U5", "U6": "U6", "L1": "L1", "Y1": "Y1"}
    for r, lab, st, u0, u1, v0, v1, w0, w1 in HAT:
        if r in tags:
            tx, ty = X((u0 + u1) / 2), Y((v0 + v1) / 2) + 4
            if r == "U1":
                ty = Y(v1) + 14
            o.append('<text x="%.1f" y="%.1f" font-size="11" font-weight="600" fill="%s" text-anchor="middle">%s</text>' %
                     (tx, ty, "#fff" if st in ("chip", "module") else "#111", tags[r]))
    # legend
    lx, ly = X(PCB_U) + 30, MY + 4
    o.append('<text x="%d" y="%d" font-size="13" font-weight="600">部品</text>' % (lx, ly))
    rows = [("J1", "USB-C 電源入力 5V/2A（側面, PTC・TVS付き）"), ("J4", "micro-USB 有線LANアダプタ用（ハブ下流, 側面）"),
            ("U2", "CH334F USBハブ（上流 = ポゴ → L1 → Pi）"), ("J2", "カメラISP基板からのUSB（SH 5P）"),
            ("U5/U6", "下流 VBUS スイッチ TPS2051C（カメラ / LAN）"), ("U4", "LAN 側 ESD USBLC6"),
            ("P1-P3", "ポゴピン → Pi裏 USB_DP/DM/GND"), ("U3", "DRV8833（2ch, 25kHz PWM）＋ISEN 0.5Ω"),
            ("J3", "ベース連絡 FFC 10P（モータ4＋センサ6、上辺に配置）"),
            ("U1", "RP2040-Zero（USB-C はデバッグ用, 最終的にキャップ）"), ("HDR", "2×5（Pi 1–10 ピン）を両基板に半田付け（間隔2.5）")]
    for i, (a, b) in enumerate(rows):
        o.append('<text x="%d" y="%d" font-size="12"><tspan font-weight="600">%s</tspan>  %s</text>' % (lx, ly + 22 + i * 19, a, b))
    # pin table
    ty0 = Y(0) + 40
    o.append('<text x="%d" y="%d" font-size="13" font-weight="600">RP2040-Zero ピン割当</text>' % (MX, ty0))
    for i, (p, f, t) in enumerate(PINMAP):
        c, rr = i % 2, i // 2
        o.append('<text x="%d" y="%d" font-size="11.5"><tspan font-weight="600">%s</tspan>  %s → %s</text>' %
                 (MX + c * 470, ty0 + 20 + rr * 18, p, f, t))
    o.append('<text x="%d" y="%d" font-size="11.5" fill="#555">FFC 10P: %s</text>' % (MX, ty0 + 20 + 6 * 18 + 6, " / ".join(FFC10)))
    o.append('<text x="%d" y="%d" font-size="11" fill="#555">部品の外形は KiCad 配置（hat/hat_boxes.json）から。回路図・配置の詳細は hat/README.md</text>' % (MX, ty0 + 20 + 7 * 18 + 6))
    o.append('</svg>')
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(o))


if __name__ == "__main__":
    import os
    svg(os.path.join(os.path.dirname(os.path.abspath(__file__)), "hat_layout_v6.svg"))
    print("svg written")
