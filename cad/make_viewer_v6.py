# -*- coding: utf-8 -*-
"""Fill the v6 viewer template (labels from hat_layout.py, per-variant info) and build viewer_v6.html.
usage: python make_viewer_v6.py <node_modules/three>"""
import json
import os
import subprocess
import sys

import hat_layout as HL

here = os.path.dirname(os.path.abspath(__file__))
labels = {}
for r, lab, *_ in HL.HAT + HL.PI + HL.ISP:
    labels[r] = lab
labels.update({
    "hat_pcb": "制御HAT 65×30（Pi の下面に付ける）", "pi_pcb": "Raspberry Pi Zero 2 W", "hdr_spacer": "2×5 ヘッダ（Pi 1–10 ピン、両基板に半田付け, 間隔2.5）",
    "hdr_pins": "ヘッダピン", "pogo_P1": "ポゴピン → USB_DP", "pogo_P2": "ポゴピン → USB_DM", "pogo_P3": "ポゴピン → GND",
    "cap_rp2040_usb": "書込みUSBのキャップ（デバッグ時は外す）", "enclosure_B2": "B2 縦置きケース（下部に三脚穴）", "tripod_insert_1/4-20": "三脚用 1/4\"-20 インサート（パン軸の真下）",
    "fpc_cam": "カメラ MIPI FPC（→ISP基板）", "flex_tail": "センサ基板フレキテール（→HAT J3）", "cable_cam_usb": "カメラUSBケーブル（ISP→HAT J2）",
})
for k in list(labels):
    if k.startswith("PI_"):
        labels[k] = "Pi " + labels[k]

varinfo = {
    "V": {"zc": -34, "dist": 205, "zmin": -80.6, "board": [[95, -110, -25], [0, -16, -46]],
          "text": "<b>B2 縦置き</b>：柱の後ろに Pi＋HAT を縦に立てる。後部ブロックの上面は柱頂部より 11.2 mm 低い。下に余った部分に三脚穴<br>"
                  "ベース 35.2×40.6、高さ 80.6（後部ブロック 69.4）<br>全高 97.0 mm / 容積 約88 cm³<br>"
                  "三脚：1/4\"-20 インサート（パン軸の真下）<br>右側面：電源 USB-C / 有線LAN micro-USB / 書込み USB-C（キャップ付き）<br>画角：全方位で −5° まで台座が写らない（前〜横は −10°）"}
}
info_path = os.path.join(here, "viewer_v6_info.json")
if os.path.exists(info_path):          # numbers from the last CAD run (written by hand after checking interference_v6.txt)
    for k, v in json.load(open(info_path, encoding="utf-8")).items():
        varinfo[k].update(v)

t = open(os.path.join(here, "viewer_v6_template.html"), encoding="utf-8").read()
t = t.replace("/*LABELS*/", json.dumps(labels, ensure_ascii=False)).replace("/*VARINFO*/", json.dumps(varinfo, ensure_ascii=False))
tmp = os.path.join(here, "_v6tpl.html")
open(tmp, "w", encoding="utf-8").write(t)
subprocess.check_call([sys.executable, os.path.join(here, "build_viewer.py"), sys.argv[1], "micro_ptz_v6_parts.json", tmp, "viewer_v6.html"])
os.remove(tmp)
