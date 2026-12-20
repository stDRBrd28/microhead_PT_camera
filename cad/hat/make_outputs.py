# -*- coding: utf-8 -*-
"""
Regenerate the HAT project and every output in out/:
  ERC / DRC reports (json), schematic PDF, placement drawings (PDF), 3D renders (PNG),
  BOM (CSV, grouped; plus the JLCPCB upload layout), footprint positions (CSV).
Run:  "C:/Program Files/KiCad/10.0/bin/python.exe" make_outputs.py
Exit code 1 if ERC or DRC (excluding not-yet-routed connections) reports anything.
"""
import csv
import collections
import hashlib
import json
import os
import re
import subprocess
import zipfile
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import hat_design as D                                   # noqa: E402
from gen_kicad import DATE                               # noqa: E402

KCLI = os.environ.get("KICAD_CLI", "C:/Program Files/KiCad/10.0/bin/kicad-cli.exe")
OUT = os.path.join(HERE, "out")
SCH = os.path.join(HERE, "microptz_hat.kicad_sch")
PCB = os.path.join(HERE, "microptz_hat.kicad_pcb")


def run(*args):
    r = subprocess.run([KCLI] + list(args), capture_output=True, text=True, encoding="utf-8", errors="replace")
    if r.returncode not in (0, 5):          # 5 = violations found (ERC/DRC with --exit-code-violations)
        print(r.stdout, r.stderr)
        raise SystemExit("kicad-cli failed: %s" % " ".join(args[:3]))
    return r


# ---- reproducible outputs: the same design gives the same files, so git shows real changes only
STAMP = tuple(int(x) for x in DATE.split("-"))           # the design date (gen_kicad.DATE) replaces "now"
_TS = re.compile(rb"(\d{4})([-:])(\d{2})\2(\d{2})([T :])(\d{2}):(\d{2}):(\d{2})")


def stamp_dates(folder):
    """KiCad writes the time of the run into Gerber/drill/job/PDF/json files: put the design date (00:00:00)
    in its place, same length, so PDF offsets stay valid"""
    y, m, d = STAMP
    rep = lambda g: b"%04d%s%02d%s%02d%s00:00:00" % (y, g.group(2), m, g.group(2), d, g.group(5))
    for f in os.listdir(folder):
        p = os.path.join(folder, f)
        if not os.path.isfile(p) or f.endswith((".png", ".zip")):
            continue
        b = open(p, "rb").read()
        nb = _TS.sub(rep, b)
        if nb != b:
            open(p, "wb").write(nb)


def board_hash():
    return hashlib.sha256(open(PCB, "rb").read()).hexdigest()


def main():
    os.makedirs(OUT, exist_ok=True)
    subprocess.run([sys.executable, os.path.join(HERE, "gen_kicad.py")], check=True)
    # hand routes + via fan-out + Freerouting for the rest (see route_hat.py)
    subprocess.run([sys.executable, os.path.join(HERE, "route_hat.py")], check=True)

    run("sch", "erc", "--format", "json", "--severity-all", "-o", os.path.join(OUT, "erc.json"), SCH)
    run("pcb", "drc", "--format", "json", "--severity-all", "--schematic-parity", "--refill-zones",
        "-o", os.path.join(OUT, "drc.json"), PCB)
    erc = json.load(open(os.path.join(OUT, "erc.json"), encoding="utf-8"))
    drc = json.load(open(os.path.join(OUT, "drc.json"), encoding="utf-8"))
    erc_v = [v for s in erc.get("sheets", []) for v in s.get("violations", [])]
    drc_v = drc.get("violations", []) + drc.get("schematic_parity", [])
    unrouted = len(drc.get("unconnected_items", []))
    print("ERC: %d   DRC: %d   parity: %d   unrouted: %d"
          % (len(erc_v), len(drc.get("violations", [])), len(drc.get("schematic_parity", [])), unrouted))
    for v in erc_v + drc_v:
        print("  ", v["severity"], v["type"], v["description"])

    run("sch", "export", "pdf", "-o", os.path.join(OUT, "microptz_hat_schematic.pdf"), SCH)
    run("pcb", "export", "pdf", "--mode-single", "--layers", "Edge.Cuts,F.Fab,F.CrtYd,User.Comments,F.Cu",
        "--sketch-pads-on-fab-layers", "--include-border-title", "--scale", "0", "--exclude-value",
        "-o", os.path.join(OUT, "microptz_hat_placement_top.pdf"), PCB)
    run("pcb", "export", "pdf", "--mode-single", "--layers", "Edge.Cuts,B.Fab,B.CrtYd,B.Cu",
        "--sketch-pads-on-fab-layers", "--include-border-title", "--scale", "0", "--mirror",
        "-o", os.path.join(OUT, "microptz_hat_placement_bottom.pdf"), PCB)
    # the ray tracer is noisy (a few levels on some pixels each run): render only when the board changed
    stamp = os.path.join(OUT, "render.sha256")
    pngs = [os.path.join(OUT, "render_%s.png" % side) for side in ("top", "bottom")]
    if all(os.path.exists(p) for p in pngs) and os.path.exists(stamp) and open(stamp).read().strip() == board_hash():
        print("renders: board unchanged, kept")
    else:
        for side, png in zip(("top", "bottom"), pngs):
            run("pcb", "render", "--side", side, "--width", "1600", "--height", "800", "--zoom", "1.55",
                "--quality", "high", "--background", "opaque", "-o", png, PCB)
        with open(stamp, "w", newline="\n") as f:
            f.write(board_hash() + "\n")
    # routed copper, one page per layer (inner layers are the GND / +5V planes)
    run("pcb", "export", "pdf", "--mode-multipage", "--layers", "F.Cu,In1.Cu,In2.Cu,B.Cu", "--common-layers", "Edge.Cuts",
        "--include-border-title", "--scale", "0", "-o", os.path.join(OUT, "microptz_hat_copper.pdf"), PCB)
    # fabrication data (JLC-style: Protel extensions, Excellon drill in mm, one zip)
    fab = os.path.join(OUT, "fab")
    if os.path.isdir(fab):
        for f in os.listdir(fab):
            os.remove(os.path.join(fab, f))
    os.makedirs(fab, exist_ok=True)
    run("pcb", "export", "gerbers", "--layers",
        "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts",
        "--use-drill-file-origin", "--no-x2", "--subtract-soldermask", "-o", fab + os.sep, PCB)
    run("pcb", "export", "drill", "--format", "excellon", "--excellon-units", "mm", "--excellon-separate-th",
        "--generate-map", "--map-format", "gerberx2", "-o", fab + os.sep, PCB)
    stamp_dates(fab)
    with zipfile.ZipFile(os.path.join(OUT, "microptz_hat_fab.zip"), "w", zipfile.ZIP_DEFLATED) as z:
        for f in sorted(os.listdir(fab)):
            zi = zipfile.ZipInfo(f, date_time=STAMP + (0, 0, 0))        # fixed time stamp in the archive
            zi.compress_type = zipfile.ZIP_DEFLATED
            zi.external_attr = 0o644 << 16
            z.writestr(zi, open(os.path.join(fab, f), "rb").read())
    print("fab: %d files -> microptz_hat_fab.zip" % len(os.listdir(fab)))
    run("pcb", "export", "pos", "--format", "csv", "--units", "mm", "--side", "both",
        "-o", os.path.join(OUT, "microptz_hat_pos.csv"), PCB)

    # BOM: one line per orderable part (same LCSC number = one line, e.g. the three pogo pins), with a
    # Quantity column on every line (LCSC's BOM upload needs it).  Values that differ within a line are joined.
    groups = collections.OrderedDict()
    for ref, lib_id, value, fp, pins, fields in D.PARTS:
        key = (fp.split(":")[1], fields.get("Manufacturer", ""), fields.get("MPN", ""), fields.get("LCSC", ""))
        g = groups.setdefault(key, {"refs": [], "values": [], "note": ""})
        g["refs"].append(ref)
        if value not in g["values"]:
            g["values"].append(value)
        g["note"] = g["note"] or fields.get("Note", "")
    with open(os.path.join(OUT, "microptz_hat_bom.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["Quantity", "Designator", "Value", "Footprint", "Manufacturer", "MPN", "LCSC", "Note"])
        for (fp, mfr, mpn, lcsc), g in groups.items():
            w.writerow([len(g["refs"]), " ".join(g["refs"]), " / ".join(g["values"]), fp, mfr, mpn, lcsc, g["note"]])
    # the same BOM in the column layout of JLCPCB's assembly upload (plus Quantity)
    with open(os.path.join(OUT, "microptz_hat_bom_jlc.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #", "Quantity"])
        for (fp, mfr, mpn, lcsc), g in groups.items():
            w.writerow([" / ".join(g["values"]), ",".join(g["refs"]), fp, lcsc, len(g["refs"])])
    print("BOM: %d lines, %d parts" % (len(groups), len(D.PARTS)))
    stamp_dates(OUT)
    return 1 if (erc_v or drc_v or unrouted) else 0


if __name__ == "__main__":
    sys.exit(main())
