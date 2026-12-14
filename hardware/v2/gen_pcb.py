#!/usr/bin/env python3
"""Lays out clipon-v2.kicad_pcb from the circuit in gen_schematic.py.

Needs KiCad 7 (its pcbnew Python module) and, for routing, Java and
freerouting.jar (https://github.com/freerouting/freerouting, v1.9.0):
    python3 gen_pcb.py --freerouting /path/to/freerouting-1.9.0.jar
Then it fills the ground pours, runs DRC and writes the fabrication files.
"""
import argparse
import csv
import os
import re
import subprocess
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gen_schematic as sch  # noqa: E402

FP_DIR = "/usr/share/kicad/footprints"
PCB = os.path.join(HERE, "clipon-v2.kicad_pcb")
W, H = 66.0, 50.0           # board size, mm
OX, OY = 100.0, 100.0       # board origin on the KiCad page
POWER_NETS = ("VBUS", "+5V", "+3V3", "GND")

# ref: (x, y, rotation) in mm from the board's top-left corner
PLACE = {
    # ESP32 antenna sticks out over the top edge, as Espressif recommends
    "U1": (34, 6.75, 0),
    "C7": (22.2, 3.6, 90), "C6": (20.2, 3.6, 90),
    "R8": (18.0, 3.6, 90), "C8": (16.0, 3.6, 90), "SW1": (11.5, 9.0, 0),
    # CT input on the left edge
    "J3": (8.6, 30.0, 0),
    "R3": (17.5, 24.0, 90), "R4": (20.2, 17.5, 0), "C2": (22.6, 13.0, 90),
    "D1": (19.0, 13.0, 0), "R1": (13.5, 17.5, 90), "R2": (11.3, 17.5, 90),
    "C1": (15.0, 22.0, 0), "C10": (11.0, 22.0, 0), "FB1": (16.6, 16.0, 0),
    "C11": (13.6, 13.6, 90),
    # USB power along the bottom edge
    "J1": (33.0, 45.6, 0), "R9": (28.0, 38.2, 90), "R10": (38.0, 38.2, 90),
    "U4": (33.0, 37.2, 0), "F1": (25.0, 33.0, 90), "D4": (24.0, 44.0, 90),
    "C9": (15.0, 41.5, 0), "U3": (27.0, 27.0, 0), "C4": (23.2, 27.0, 90),
    "C5": (30.8, 27.0, 90),
    # status LED and BOOT
    "R15": (44.5, 24.0, 0), "D3": (48.5, 24.0, 180), "SW2": (50.0, 17.0, 0),
    # accelerometer cable on the right edge
    "J2": (61.0, 26.5, 90), "R6": (52.0, 30.5, 90), "R7": (54.2, 30.5, 90),
    "R11": (53.0, 35.6, 0), "R12": (53.0, 38.0, 0), "C3": (57.0, 35.0, 90),
    # mounting holes
    "H1": (4.0, 4.0, 0), "H2": (62.0, 4.0, 0), "H3": (4.0, 46.0, 0), "H4": (62.0, 46.0, 0),
}


def mm(v):
    return pcbnew.FromMM(v)


def pt(x, y):
    return pcbnew.VECTOR2I(mm(OX + x), mm(OY + y))


def build():
    board = pcbnew.BOARD()
    ds = board.GetDesignSettings()
    ds.SetCopperLayerCount(2)
    nc = ds.m_NetSettings.m_DefaultNetClass
    nc.SetTrackWidth(mm(0.25))
    nc.SetClearance(mm(0.2))
    nc.SetViaDiameter(mm(0.6))
    nc.SetViaDrill(mm(0.3))
    ds.m_MinThroughDrill = mm(0.2)  # ESP32 thermal vias; JLCPCB minimum
    ds.m_CopperEdgeClearance = mm(0.3)

    nets = {}

    def net(name):
        if name not in nets:
            n = pcbnew.NETINFO_ITEM(board, name)
            board.Add(n)
            nets[name] = n
        return nets[name]

    for p in sch.PARTS:
        sch.resolve_nets(p)
        lib, name = p["fp"].split(":")
        fp = pcbnew.FootprintLoad(f"{FP_DIR}/{lib}.pretty", name)
        fp.SetReference(p["ref"])
        fp.SetValue(p["value"])
        x, y, rot = PLACE[p["ref"]]
        fp.SetPosition(pt(x, y))
        fp.SetOrientationDegrees(rot)
        if p["lcsc"]:
            fp.SetProperty("LCSC", p["lcsc"])
        ref = fp.Reference()
        ref.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8)))
        ref.SetTextThickness(mm(0.12))
        board.Add(fp)
        for pad in fp.Pads():
            n = p["nets"].get(pad.GetNumber())
            if n:
                pad.SetNet(net(n))

    corners = [(0, 0), (W, 0), (W, H), (0, H)]
    for (x1, y1), (x2, y2) in zip(corners, corners[1:] + corners[:1]):
        seg = pcbnew.PCB_SHAPE(board)
        seg.SetShape(pcbnew.SHAPE_T_SEGMENT)
        seg.SetLayer(pcbnew.Edge_Cuts)
        seg.SetWidth(mm(0.1))
        seg.SetStart(pt(x1, y1))
        seg.SetEnd(pt(x2, y2))
        board.Add(seg)

    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        z.SetNet(net("GND"))
        z.SetLocalClearance(mm(0.3))
        z.SetMinThickness(mm(0.25))
        z.SetThermalReliefGap(mm(0.3))
        z.SetThermalReliefSpokeWidth(mm(0.4))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THT_THERMAL)  # solid for SMD
        ol = z.Outline()
        ol.NewOutline()
        for x, y in corners:
            ol.Append(mm(OX + x), mm(OY + y))
        board.Add(z)

    text = pcbnew.PCB_TEXT(board)
    text.SetText("clipon-machine v2.1")
    text.SetPosition(pt(49.5, 47.5))
    text.SetLayer(pcbnew.F_SilkS)
    board.Add(text)
    return board


def route(board, jar):
    dsn, ses = PCB.replace(".kicad_pcb", ".dsn"), PCB.replace(".kicad_pcb", ".ses")
    pcbnew.ExportSpecctraDSN(board, dsn)
    # Give power nets 0.5 mm tracks: add a second class to the DSN network.
    text = open(dsn).read()
    power = [n for n in POWER_NETS if n != "GND"]
    quoted = " ".join(f'"{n}"' if re.search(r"[^\w]", n) else n for n in power)
    for n in power:
        text = re.sub(rf'(\(class kicad_default[^\n]*?)\s"?{re.escape(n)}"?(?=[\s)])', r"\1", text, count=1)
    cls = (f'    (class power {quoted}\n      (circuit (use_via "Via[0-1]_600:300_um"))\n'
           f'      (rule (width 500) (clearance 200))\n    )\n')
    text = text.replace("    (class kicad_default", cls + "    (class kicad_default", 1)
    open(dsn, "w").write(text)
    subprocess.run(["java", "-Djava.awt.headless=true", "-jar", jar, "-de", dsn, "-do", ses,
                    "-mp", "40"], check=True, timeout=1200,
                   stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    if not pcbnew.ImportSpecctraSES(board, ses):
        raise SystemExit("could not import the routed session")
    os.remove(dsn)
    os.remove(ses)


def finish(board):
    board.Save(PCB)
    board = pcbnew.LoadBoard(PCB)  # filling a board built in memory crashes KiCad 7
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(PCB)
    report = os.path.join(HERE, "drc.txt")
    pcbnew.WriteDRCReport(board, report, pcbnew.EDA_UNITS_MILLIMETRES, True)
    return report


def fab():
    out = os.path.join(HERE, "fab")
    os.makedirs(out, exist_ok=True)
    for f in os.listdir(out):
        os.remove(os.path.join(out, f))
    run = lambda *a: subprocess.run(["kicad-cli", "pcb", "export", *a], check=True,
                                    stdout=subprocess.DEVNULL)
    run("gerbers", "--layers", "F.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts",
        "--subtract-soldermask", "-o", out + "/", PCB)
    run("drill", "--format", "excellon", "--excellon-separate-th", "-o", out + "/", PCB)
    pos = os.path.join(out, "pos.csv")
    run("pos", "--format", "csv", "--units", "mm", "--side", "both", "-o", pos, PCB)
    # JLCPCB placement file (CPL); rotations still need checking in their preview
    with open(pos) as f, open(os.path.join(out, "cpl-jlcpcb.csv"), "w", newline="") as g:
        w = csv.writer(g, lineterminator="\n")
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for r in csv.DictReader(f):
            if r["Ref"].startswith("H"):
                continue
            w.writerow([r["Ref"], r["PosX"] + "mm", r["PosY"] + "mm",
                        "Top" if r["Side"] == "top" else "Bottom", r["Rot"]])
    os.remove(pos)
    # JLCPCB BOM
    with open(os.path.join(HERE, "bom.csv")) as f, \
            open(os.path.join(out, "bom-jlcpcb.csv"), "w", newline="") as g:
        w = csv.writer(g, lineterminator="\n")
        w.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for r in csv.DictReader(f):
            w.writerow([r["Comment"], r["Designator"], r["Footprint"], r["LCSC Part Number"]])


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--freerouting", help="path to freerouting-1.9.0.jar")
    a = ap.parse_args()
    b = build()
    if a.freerouting:
        route(b, a.freerouting)
    print("DRC report:", finish(b))
    if a.freerouting:
        fab()
    else:
        print("Not routed: no fabrication files written.")
