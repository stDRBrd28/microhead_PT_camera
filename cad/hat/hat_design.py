# -*- coding: utf-8 -*-
"""
micro PTZ v6 control HAT - design data (single source of truth).

Everything the KiCad generator (gen_kicad.py) needs:
  * PARTS: reference, symbol, value, footprint, ordering info, and pin -> net
  * PLACE: position of every footprint on the 65 x 30 mm board
  * schematic layout (where each symbol sits on the A3 sheet)

Board frame (u, v) [mm] = the frame of hat_layout.py and of the official
"Zero 2 W test pad locations" sheet (Pi bottom view):
  v = 0 is the long edge with the connectors that face the +X side of the case,
  u = 0..65. The HAT hangs under the Pi; its *outward* face (all parts) is KiCad's
  F side and is seen in the same direction as the Pi's bottom view, so the
  test-pad coordinates can be used as they are. Pogo pins and the 2x5 header body
  are on the inner face (KiCad B side). KiCad x = u, y = 30 - v.
"""

# ----------------------------------------------------------------------------- nets
# None = no connection (no-connect marker in the schematic)
NC = None

# ----------------------------------------------------------------------------- parts
# (ref, lib_id, value, footprint, {pin: net}, extra fields)
# Pin numbers are the symbol's pin numbers (= footprint pad numbers).
FP_R0402 = "Resistor_SMD:R_0402_1005Metric"
FP_C0402 = "Capacitor_SMD:C_0402_1005Metric"
FP_C0603 = "Capacitor_SMD:C_0603_1608Metric"
FP_C0805 = "Capacitor_SMD:C_0805_2012Metric"
FP_C1206 = "Capacitor_SMD:C_1206_3216Metric"


# Ordering info: every part carries Manufacturer / MPN / LCSC (LCSC part number) and, where
# useful, a Note.  Chosen on LCSC 2026-12-20 (stock and prices of that day: bom_lcsc.md).
def part(mfr, mpn, lcsc, note=None):
    f = {"Manufacturer": mfr, "MPN": mpn, "LCSC": lcsc}
    if note:
        f["Note"] = note
    return f


# resistors and capacitors: one part per (value, footprint)
PASSIVES = {
    ("5.1k", FP_R0402): part("UNI-ROYAL", "0402WGF5101TCE", "C25905"),
    ("1k", FP_R0402): part("UNI-ROYAL", "0402WGF1001TCE", "C11702"),
    ("4.7k", FP_R0402): part("UNI-ROYAL", "0402WGF4701TCE", "C25900"),
    ("10k", FP_R0402): part("UNI-ROYAL", "0402WGF1002TCE", "C25744"),
    ("0.5R 1%", "Resistor_SMD:R_0603_1608Metric"): part("UNI-ROYAL", "0603WAF500LT5E", "C45312"),
    ("100n", FP_C0402): part("Samsung", "CL05B104KB54PNC", "C307331", "50V X7R"),
    ("10n", FP_C0402): part("Samsung", "CL05B103KO5NNNC", "C318577", "16V X7R"),
    ("1u", FP_C0402): part("Samsung", "CL05A105KA5NQNC", "C52923", "25V X5R"),
    ("2.2u 10V", FP_C0402): part("Samsung", "CL05A225KP5NSNC", "C107369", "10V X5R"),
    ("10u", FP_C0603): part("Samsung", "CL10A106MO8NQNC", "C92487", "16V X5R"),
    ("22u 10V", FP_C0603): part("Samsung", "CL10A226MP8NUNE", "C86295", "10V X5R"),
    ("47u 10V", FP_C1206): part("Samsung", "CL31A476MPHNNNE", "C96123", "10V X5R"),
}


def R(ref, val, a, b, fp=FP_R0402, **f):
    return (ref, "Device:R", val, fp, {"1": a, "2": b}, dict(PASSIVES[(val, fp)], **f))


def C(ref, val, a, b, fp=FP_C0402, **f):
    return (ref, "Device:C", val, fp, {"1": a, "2": b}, dict(PASSIVES[(val, fp)], **f))


# Only pins 1-10 of the Pi's 40-pin header are used: a 2x5 header (soldered to both boards,
# 2.5 mm body) carries 5V x2, GND x2 and the UART.  The rest of the HAT top strip stays free.
HDR = {str(n): NC for n in range(1, 11)}
HDR.update({"2": "+5V", "4": "+5V", "6": "GND", "9": "GND", "8": "PI_TXD", "10": "PI_RXD"})

RP = {  # RP2040-Zero castellated pins 1..23 (custom symbol / footprint)
    "1": "CAM_EN", "2": "LAN_EN", "3": "BIN1", "4": "BIN2", "5": "AIN2", "6": "AIN1",   # order follows the routing
    "7": "nSLEEP", "8": "nFAULT", "9": "SDA0", "10": "SCL0", "11": "SDA1", "12": "SCL1",
    "13": "RP_TX", "14": "RP_RX", "15": "RP_HUBRST", "16": NC, "17": "ISEN_B_ADC",
    "18": "ISEN_A_ADC", "19": "V5_MON", "20": NC, "21": "+3V3", "22": "GND", "23": "+5V_RP"}

HUB = {  # CH334F QFN-24 (WCH datasheet V2.91, table 1-3 column "4F"); pad 25 = exposed pad
    "1": "HUB_OC#", "2": NC, "3": "XO", "4": "XI", "5": NC, "6": NC,          # port 4 unused
    "7": "CAM_D-", "8": "CAM_D+",                                                 # port 3 = camera
    "9": NC, "10": NC,                                                            # port 2 unused
    "11": "LAN_D-", "12": "LAN_D+",                                               # port 1 = J4 (LAN adapter)
    "13": NC, "14": "HUB_D-", "15": "HUB_D+", "16": "HUB_RST#", "17": NC, "18": NC,
    "19": "+5V", "20": "VDD33_HUB", "21": NC, "22": NC, "23": NC, "24": NC, "25": "GND"}

DRV = {"1": "nSLEEP", "2": "M_PAN+", "3": "ISEN_A", "4": "M_PAN-", "5": "M_TILT-", "6": "ISEN_B",
       "7": "M_TILT+", "8": "nFAULT", "9": "BIN1", "10": "BIN2", "11": "VCP", "12": "VM",
       "13": "GND", "14": "VINT", "15": "AIN2", "16": "AIN1", "17": "GND"}

PARTS = [
    # ---- power input (J1 USB-C, power only)
    ("J1", "Connector:USB_C_Receptacle_PowerOnly_6P", "USB-C 6P",
     "Connector_USB:USB_C_Receptacle_GCT_USB4125-xx-x_6P_TopMnt_Horizontal",
     {"A9": "VBUS_IN", "B9": "VBUS_IN", "A12": "GND", "B12": "GND", "A5": "CC1", "B5": "CC2", "SH": "GND"},
     part("GCT", "USB4125-GF-A", "C3151650", "6P 電源専用。LCSC 本体は在庫切れ、LCSC 経由の他社在庫あり")),
    R("R1", "5.1k", "CC1", "GND"),
    R("R2", "5.1k", "CC2", "GND"),
    ("F1", "Device:Polyfuse", "PTC 2A", "Fuse:Fuse_1206_3216Metric", {"1": "VBUS_IN", "2": "+5V"},
     part("Littelfuse", "1206L200SLYR", "C2153854", "Ihold 2A / Itrip 4A / 6V")),
    ("D1", "Device:D_Zener", "SMF5.0A", "Diode_SMD:D_SMF", {"1": "+5V", "2": "GND"},
     part("Littelfuse", "SMF5.0A", "C151296", "TVS 5V 単方向")),
    C("C1", "47u 10V", "+5V", "GND", FP_C1206),
    ("D2", "Device:D_Schottky", "B5819WS", "Diode_SMD:D_SOD-323", {"1": "+5V_RP", "2": "+5V"},
     part("MDD", "B5819WS", "C64886", "1A 40V。RP2040-Zero の 5V は USB VBUS 直結なので、PC 接続時の逆流防止")),
    # ---- Pi: 2x5 header on pins 1-10 (soldered, body between the boards) and pogo pins to the USB test pads
    ("J5", "Connector_Generic:Conn_02x05_Odd_Even", "Pi pins 1-10", "Connector_PinHeader_2.54mm:PinHeader_2x05_P2.54mm_Vertical",
     HDR, part("JXTCONN", "PZ2.54-2X5P-H25", "C42431818", "樹脂高 2.5mm, 嵌合側 6mm / 端子側 3mm。Pi と HAT の両方に半田付け")),
    R("R3", "1k", "PI_TXD", "RP_RX"),
    R("R4", "1k", "RP_TX", "PI_RXD"),
    ("P1", "Connector_Generic:Conn_01x01", "Pogo USB_DP", "microptz_hat:Pogo_SMD_D2.0", {"1": "PI_D+"},
     part("KERUI", "KTR30003UT01-R", "C55342459", "SMD ポゴピン 自由長 3.0 / 作動 2.3 mm。外径はフットプリント φ2.0 と要照合")),
    ("P2", "Connector_Generic:Conn_01x01", "Pogo USB_DM", "microptz_hat:Pogo_SMD_D2.0", {"1": "PI_D-"},
     part("KERUI", "KTR30003UT01-R", "C55342459")),
    ("P3", "Connector_Generic:Conn_01x01", "Pogo GND", "microptz_hat:Pogo_SMD_D2.0", {"1": "GND"},
     part("KERUI", "KTR30003UT01-R", "C55342459")),
    ("L1", "Device:Filter_EMI_CommonMode", "90R@100MHz", "Inductor_SMD:L_CommonModeChoke_Coilcraft_0805USB",
     {"1": "PI_D+", "2": "HUB_D+", "4": "PI_D-", "3": "HUB_D-"},   # windings 1-2 / 4-3, dots on 1 and 4 (same end)
     part("Coilcraft", "0805USB-901MLC", "C5441587", "90R@100MHz。巻線 1-2 / 4-3、ドットは 1 と 4。代替品はピン対応を確認")),
    # ---- USB hub
    ("U2", "microptz_hat:CH334F", "CH334F", "Package_DFN_QFN:QFN-24-1EP_4x4mm_P0.5mm_EP2.6x2.6mm", HUB,
     part("WCH", "CH334F", "C5187527")),
    C("C2", "1u", "+5V", "GND"),
    C("C3", "10u", "VDD33_HUB", "GND", FP_C0603),
    C("C4", "100n", "VDD33_HUB", "GND"),
    ("Y1", "Device:Crystal_GND24", "12MHz", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm",
     {"1": "XI", "3": "XO", "2": "GND", "4": "GND"},
     part("Yajingxin", "TXM12M0004322CBCDO00T", "C362368", "CL 9pF ±10ppm。XI/XO 内蔵 16pF のため外付けコンデンサなし")),
    R("R5", "10k", "HUB_OC#", "VDD33_HUB"),
    ("D3", "Device:D_Schottky", "RB521S-30", "Diode_SMD:D_SOD-523", {"1": "RP_HUBRST", "2": "HUB_RST#"},
     part("JSCJ", "RB521S-30", "C8523", "RP2040 からハブをリセット（データシート 図3-2-2、CDP を起動させない）")),
    # ---- downstream: camera (J2) and LAN adapter (J4), each behind a current-limited switch
    ("U5", "Power_Management:TPS2051CDBV", "TPS2051C", "Package_TO_SOT_SMD:SOT-23-5",
     {"5": "+5V", "1": "VBUS_CAM", "2": "GND", "4": "CAM_EN", "3": "HUB_OC#"}, part("TI", "TPS2051CDBVR", "C129581")),
    C("C5", "1u", "+5V", "GND"),
    C("C6", "10u", "VBUS_CAM", "GND", FP_C0603),
    R("R6", "10k", "CAM_EN", "+3V3"),
    ("J2", "Connector_Generic_MountingPin:Conn_01x05_MountingPin", "CAM USB SH5P",
     "Connector_JST:JST_SH_SM05B-SRSS-TB_1x05-1MP_P1.00mm_Horizontal",
     {"1": "VBUS_CAM", "2": "CAM_D+", "3": "CAM_D-", "4": "GND", "5": "GND", "MP": "GND"},
     part("JST", "SM05B-SRSS-TB(LF)(SN)", "C136657", "HAT 側は 5V/D+/D-/GND/GND（配線を交差させないための順）。カメラ側の配置に合わせてハーネスで入れ替える")),
    ("U6", "Power_Management:TPS2051CDBV", "TPS2051C", "Package_TO_SOT_SMD:SOT-23-5",
     {"5": "+5V", "1": "VBUS_LAN", "2": "GND", "4": "LAN_EN", "3": "HUB_OC#"}, part("TI", "TPS2051CDBVR", "C129581")),
    C("C7", "1u", "+5V", "GND"),
    C("C8", "10u", "VBUS_LAN", "GND", FP_C0603),
    R("R7", "10k", "LAN_EN", "+3V3"),
    ("U4", "Power_Protection:USBLC6-2SC6", "USBLC6-2SC6", "Package_TO_SOT_SMD:SOT-23-6",
     {"1": "LAN_D-", "6": "LAN_D-", "3": "LAN_D+", "4": "LAN_D+", "2": "GND", "5": "+5V"},
     part("ST", "USBLC6-2SC6", "C7519")),
    ("J4", "microptz_hat:USB_Micro_B_Receptacle", "micro-USB (LAN)", "Connector_USB:USB_Micro-B_XKB_U254-051T-4BH83-F1S",
     {"1": "VBUS_LAN", "2": "LAN_D-", "3": "LAN_D+", "4": NC, "5": "GND", "SH": "GND"},
     part("XKB", "U254-051T-4BH83-F1S", "C397452")),
    # ---- RP2040-Zero and its small parts
    ("U1", "microptz_hat:RP2040-Zero", "RP2040-Zero", "microptz_hat:RP2040-Zero_Castellated", RP,
     part("Waveshare", "RP2040-Zero", "C5350143", "キャスタレーションで面実装（手はんだ）")),
    R("R8", "4.7k", "SDA0", "+3V3"),
    R("R9", "4.7k", "SCL0", "+3V3"),
    R("R10", "4.7k", "SDA1", "+3V3"),
    R("R11", "4.7k", "SCL1", "+3V3"),
    R("R12", "10k", "nFAULT", "+3V3"),
    R("R13", "10k", "+5V", "V5_MON"),
    R("R14", "10k", "V5_MON", "GND"),
    C("C9", "100n", "V5_MON", "GND"),
    # ---- motor driver
    ("FB1", "Device:FerriteBead", "120R 2A", "Inductor_SMD:L_0603_1608Metric", {"1": "+5V", "2": "VM"},
     part("Murata", "BLM18PG121SN1D", "C14709", "120R@100MHz, 2A")),
    C("C10", "22u 10V", "VM", "GND", FP_C0603),
    C("C11", "100n", "VM", "GND"),
    C("C12", "2.2u 10V", "VINT", "GND"),          # 0402: fits between the U3 pins
    C("C13", "10n", "VCP", "VM"),
    ("U3", "Driver_Motor:DRV8833PWP", "DRV8833PWP",
     "Package_SO:HTSSOP-16-1EP_4.4x5mm_P0.65mm_EP3.4x5mm_Mask2.46x2.31mm", DRV,
     part("TI", "DRV8833PWPR", "C50506")),
    R("R15", "0.5R 1%", "ISEN_A", "GND", "Resistor_SMD:R_0603_1608Metric"),
    R("R16", "0.5R 1%", "ISEN_B", "GND", "Resistor_SMD:R_0603_1608Metric"),
    R("R17", "1k", "ISEN_A", "ISEN_A_ADC"),
    R("R18", "1k", "ISEN_B", "ISEN_B_ADC"),
    C("C14", "100n", "ISEN_A_ADC", "GND"),
    C("C15", "100n", "ISEN_B_ADC", "GND"),
    ("J3", "Connector_Generic_MountingPin:Conn_01x10_MountingPin", "FFC 10P 0.5",
     "microptz_hat:FFC_SHOUHAN_FPC-0.5-10P-CTXJ-H1.2",
     {"1": "M_TILT+", "2": "M_TILT-", "3": "M_PAN-", "4": "M_PAN+", "5": "GND", "6": "+3V3",
      "7": "SDA0", "8": "SCL0", "9": "SDA1", "10": "SCL1", "MP": "GND"},
     part("SHOU HAN", "FPC 0.5-10P CTXJ-H1.2", "C53282326", "高さ 1.2mm, 下接点, スライドロック（Molex 54548-1071 の代わり）")),
]

# power flags (schematic only): nets that are driven by passive parts
PWR_FLAGS = ["GND", "+5V", "+5V_RP", "VM", "VINT"]

# ----------------------------------------------------------------------------- PCB placement
# ref: (u, v, rot_deg, side)  rot = KiCad orientation (CCW, as seen from the F side).
# Optional anchors instead of v:  ("front", v) = edge of the F.Fab outline nearest v = 0 sits at v,
#                                 ("back", v)  = edge farthest from v = 0 sits at v.
PCB_U, PCB_V, PCB_T, CORNER_R = 65.0, 30.0, 0.8, 3.0
HOLES = [(3.5, 3.5), (61.5, 3.5), (3.5, 26.5), (61.5, 26.5)]
POGO_UV = {"P1": (22.55, 1.92), "P2": (24.68, 1.92), "P3": (17.29, 2.41)}   # Zero 2 W test pads
HDR_PIN1 = (56.63, 25.23)

PLACE = {
    # ---- fixed by the case (side openings on the v = 0 edge) and by the Pi
    "J1": (11.30, ("front", -1.0), 0, "F"),     # +0.83 vs. hat_layout.py so the M2.5 head at H1 clears the shell
    "J4": (32.75, ("front", -0.95), 0, "F"),    # shell pads keep 0.3 mm to the board edge
    "U1": (49.5, 11.45, 0, "F"),                # module centre; its USB-C overhangs v = 0 by 0.9
    "J5": (HDR_PIN1[0], HDR_PIN1[1], None, "B"),  # orientation solved from the pin positions
    "P1": (22.55, 1.92, 0, "B"), "P2": (24.68, 1.92, 0, "B"), "P3": (17.29, 2.41, 0, "B"),
    # ---- power input (left column, J1 -> F1 -> D1/C1 -> +5V plane on In2)
    "R1": (10.55, 7.85, 90, "F"), "R2": (11.75, 7.85, 90, "F"),
    "F1": (7.6, 9.5, 90, "F"),
    "C1": (10.45, 12.0, 90, "F"),
    "D1": (7.6, 14.3, 90, "F"),
    # ---- camera port: switch U5 next to J2, J2 at the top edge (plug comes in from -v)
    "U5": (7.8, 19.1, 90, "F"),
    "C6": (10.45, 15.9, 270, "F"),
    "C5": (7.8, 22.3, 0, "F"),
    "R6": (7.8, 23.6, 0, "F"),
    "J2": (15.0, ("back", 24.0), 0, "F"),
    # ---- USB hub: pogo P1/P2 -> L1 -> U2 upstream (right side); ports at the bottom side
    "L1": (26.6, 8.9, 270, "F"),                # flows -u straight into U2 pins 15/14; fed from B by the pogo pair
    "U2": (22.5, 9.4, 0, "F"),
    "Y1": (17.4, 9.1, 0, "F"),
    "C2": (24.3, 13.1, 90, "F"), "C4": (23.2, 13.1, 90, "F"),
    "C3": (21.8, 13.65, 90, "F"),
    "R5": (20.3, 13.5, 90, "F"),
    "D3": (26.6, 10.6, 180, "F"),
    # ---- LAN port: ESD U4 + switch U6 just behind J4
    "U4": (30.6, 7.4, 180, "F"),               # flow-through: LAN pair enters -u side, leaves +u side
    "R7": (39.2, 3.3, 270, "F"),                # next to U1 pin 2 (LAN_EN)
    "U6": (35.0, 7.4, 90, "F"),
    "C7": (38.3, 6.0, 90, "F"),
    "C8": (38.5, 8.6, 90, "F"),
    # ---- motor driver: outputs / ISEN face J3 (+v), supply pins face the caps (-v)
    "U3": (35.5, 16.5, 270, "F"),
    "FB1": (29.8, 11.3, 0, "F"),
    # caps right under the supply pins: C13 VCP-VM, C12 VINT, C11/C10 on the VM line from FB1
    "C10": (32.3, 10.65, 270, "F"),
    "C11": (34.4, 10.45, 270, "F"),
    "C12": (36.47, 11.6, 270, "F"),
    "C13": (34.95, 12.0, 0, "F"),
    "R12": (30.6, 17.6, 270, "F"),
    "R15": (31.9, 17.4, 270, "F"), "R16": (29.3, 17.4, 270, "F"),   # ISEN pins are boxed in by the motor pairs: via to B, then here
    "J3": (25.5, 28.075, 0, "F"),               # at the +v edge, opening facing -v: the FFC comes down from the
                                                # cable layer (w 4.85) in front of it, like the J2 plug.  Origin where
                                                # the Molex 54548 footprint had it, so the pads stay where they were
    # ---- top strip between J3 and the header: I2C pull-ups, UART series resistors
    "R11": (37.0, 25.3, 90, "F"), "R10": (38.1, 25.3, 90, "F"),
    "R9": (39.2, 25.3, 90, "F"), "R8": (40.3, 25.3, 90, "F"),
    "R3": (43.2, 25.6, 90, "F"), "R4": (44.4, 25.6, 90, "F"),
    # ---- right strip (module edge .. board edge): D2, V5 monitor, ADC filters
    "D2": (61.0, 7.6, 90, "F"),
    # each ADC net is one straight line from its U1 pin, the parts hang below it
    "R13": (60.0, 10.94, 90, "F"), "R14": (61.0, 10.94, 270, "F"), "C9": (62.0, 10.97, 270, "F"),
    "C14": (60.5, 13.5, 270, "F"), "R17": (62.5, 14.0, 180, "F"),
    "C15": (60.5, 16.0, 270, "F"), "R18": (62.5, 16.5, 180, "F"),
}

# areas where no footprint may be (F side): (name, polygon in (u, v))
KEEPOUT_FP = [
    # mated SH plug sticks out ~2 mm in front of J2 and its wires bend up: keep 4 mm x 7.4 mm clear
    ("J2 プラグ", [(11.3, 15.65), (18.7, 15.65), (18.7, 18.9), (11.3, 18.9)]),
    # the base flex tail bends down from the cable layer into J3: 4 mm in front of its courtyard
    ("J3 FFC 曲げ", [(20.4, 19.7), (30.6, 19.7), (30.6, 23.7), (20.4, 23.7)]),
]
# In2 is the +5V plane, so B-side traces reference +5V. The PI USB pair runs on B from the pogos to L1:
# under it In2 is a GND island (stitched to In1), so the pair has a GND return the whole way.
# It reaches from the GND pogo P3 to the L1 vias; slow B traces (CAM_EN, HUB_OC#) only touch its edge.
USB_GND_ISLAND = [(16.4, 0.4), (29.2, 0.4), (29.2, 9.85), (21.0, 9.85), (21.0, 4.2), (16.4, 4.2)]
SCREW_HEAD_D = 4.6        # M2.5 pan head (ISO 7045: 4.5) + margin, on the outward face
SPACER_D = 5.0            # M2.5 spacer / standoff between Pi and HAT (inner face)

# ----------------------------------------------------------------------------- schematic layout (A3, mm)
# ref: (x, y, rot)   rot = schematic rotation (0/90/180/270, CCW)
SCH = {
    # power input
    "J1": (40.64, 63.5, 0), "R1": (76.2, 66.04, 90), "R2": (76.2, 73.66, 90), "F1": (76.2, 48.26, 90),
    "D1": (76.2, 55.88, 0), "C1": (114.3, 48.26, 90), "D2": (114.3, 58.42, 0),
    # Pi
    "J5": (50.8, 132.08, 0), "R3": (99.06, 119.38, 90), "R4": (99.06, 127.0, 90),
    "P1": (91.44, 152.4, 0), "P2": (91.44, 160.02, 0), "P3": (91.44, 167.64, 0),
    "L1": (106.68, 190.5, 0),
    # hub
    "U2": (182.88, 76.2, 0), "C2": (160.02, 116.84, 90), "C3": (160.02, 124.46, 90), "C4": (160.02, 132.08, 90),
    "Y1": (210.82, 116.84, 0), "R5": (210.82, 129.54, 90), "D3": (210.82, 137.16, 0),
    # downstream
    "U5": (172.72, 165.1, 0), "C5": (147.32, 182.88, 90), "C6": (147.32, 190.5, 90), "R6": (147.32, 198.12, 90),
    "J2": (220.98, 167.64, 0),
    "U6": (172.72, 220.98, 0), "C7": (147.32, 238.76, 90), "C8": (147.32, 246.38, 90), "R7": (147.32, 254.0, 90),
    "U4": (208.28, 241.3, 0), "J4": (233.68, 233.68, 0),
    # RP2040
    "U1": (299.72, 76.2, 0),
    "R8": (269.24, 119.38, 90), "R9": (269.24, 127.0, 90), "R10": (269.24, 134.62, 90), "R11": (269.24, 142.24, 90),
    "R12": (322.58, 119.38, 90), "R13": (322.58, 127.0, 90), "R14": (322.58, 134.62, 90), "C9": (322.58, 142.24, 90),
    # motor
    "U3": (304.8, 190.5, 0), "FB1": (264.16, 162.56, 90), "C10": (264.16, 170.18, 90), "C11": (264.16, 177.8, 90),
    "C12": (264.16, 220.98, 90), "C13": (264.16, 228.6, 90),
    "R15": (345.44, 162.56, 90), "R16": (345.44, 170.18, 90), "R17": (345.44, 210.82, 90), "R18": (345.44, 218.44, 90),
    "C14": (345.44, 226.06, 90), "C15": (345.44, 233.68, 90),
    "J3": (381.0, 185.42, 0),
}
SCH_FLAGS = {"GND": (40.64, 101.6), "+5V": (114.3, 76.2), "+5V_RP": (114.3, 86.36), "VM": (264.16, 187.96),
             "VINT": (264.16, 238.76)}
SCH_BLOCKS = [  # (title, x0, y0, x1, y1)
    ("電源入力  USB-C 5V/2A", 17.78, 27.94, 132.08, 106.68),
    ("Pi Zero 2 W  ヘッダ / ポゴピン / UART", 17.78, 109.22, 132.08, 205.74),
    ("USB ハブ  CH334F（上流 = ポゴ → Pi）", 137.16, 27.94, 248.92, 147.32),
    ("下流ポート  カメラ J2 / 有線LAN J4（電源スイッチ付き）", 137.16, 149.86, 248.92, 266.7),
    ("RP2040-Zero", 254.0, 27.94, 406.4, 147.32),
    ("モータドライバ DRV8833 / ベース FFC", 254.0, 149.86, 406.4, 245.11),
]
SCH_NOTES = [
    (17.78, 213.36, [
        "注記",
        "1. 部品は全て外側面（F）。ポゴピン P1-P3 とヘッダ本体のみ内側面（B）。J5 は Pi の 1-10 ピンだけ（2x5）。",
        "2. CH334F：XI/XO 内蔵 16pF → Y1 に外付け C なし。PSELF 開放 = 自己給電。",
        "   OVCUR# は U5/U6 の ~FLT をワイヤード OR（R5 プルアップ）。未使用ポート 2/4 は開放。",
        "3. U5/U6 の EN は 10k で 3V3 にプルアップ = 既定 ON。RP2040 が L で給電停止（再起動用）。",
        "4. D2：RP2040-Zero の 5V は USB VBUS 直結のため、PC 接続時に HAT 5V へ逆流させない。",
        "5. UART は GP12(TX)/GP13(RX)。ファームの PIN_UART_TX/RX を 12/13 に変更。",
        "6. J2（カメラ 5P）のピン配置は実物未確認。L1 の巻線↔パッド対応は採用品で確認。",
    ]),
]
