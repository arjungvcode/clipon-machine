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
import shutil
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
        if p["ref"] in ("J1", "J2", "J3"):  # solid ground on connector pins
            fp.SetZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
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
    cmd = ["java", "-jar", jar, "-de", dsn, "-do", ses, "-mp", "40"]
    if not os.environ.get("DISPLAY") and shutil.which("xvfb-run"):
        cmd = ["xvfb-run", "-a"] + cmd  # Freerouting 1.9 needs a display even in batch mode
    subprocess.run(cmd, check=True, timeout=1800, cwd=os.path.dirname(dsn),
                   stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    shutil.rmtree(os.path.join(HERE, "logs"), ignore_errors=True)
    import_ses(board, ses)
    stitch(board)
    os.remove(dsn)
    os.remove(ses)


def import_ses(board, path):
    """Adds the tracks and vias of a Specctra session. (KiCad 7's own importer
    works only inside the editor.) Session units: resolution um 10, y upwards."""
    tree = sch.parse(open(path).read())

    def find(node, key):
        return [n for n in node if isinstance(n, list) and n and n[0] == key]

    scale = 100  # 0.1 um -> nm
    routes = find(tree, "routes")[0]
    res = find(routes, "resolution")[0]
    assert res[1] == "um" and res[2] == "10", res
    layers = {"F.Cu": pcbnew.F_Cu, "B.Cu": pcbnew.B_Cu}
    nets = board.GetNetsByName()
    count = [0, 0]
    for net in find(find(routes, "network_out")[0], "net"):
        ni = nets[net[1].strip('"')]
        for wire in find(net, "wire"):
            path = find(wire, "path")[0]
            layer, width = layers[path[1].strip('"')], int(float(path[2]) * scale)
            xy = [float(v) * scale for v in path[3:]]
            pts = [pcbnew.VECTOR2I(int(xy[i]), int(-xy[i + 1])) for i in range(0, len(xy), 2)]
            for p1, p2 in zip(pts, pts[1:]):
                t = pcbnew.PCB_TRACK(board)
                t.SetStart(p1)
                t.SetEnd(p2)
                t.SetWidth(width)
                t.SetLayer(layer)
                t.SetNet(ni)
                board.Add(t)
                count[0] += 1
        for via in find(net, "via"):
            v = pcbnew.PCB_VIA(board)
            v.SetPosition(pcbnew.VECTOR2I(int(float(via[2]) * scale), int(-float(via[3]) * scale)))
            v.SetWidth(mm(0.6))
            v.SetDrill(mm(0.3))
            v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
            v.SetNet(ni)
            board.Add(v)
            count[1] += 1
    print(f"imported {count[0]} track segments and {count[1]} vias")


def _checker(board, clearance):
    """Returns ok(point, avoid_parts): True if a GND via fits there."""
    gnd = board.GetNetsByName()["GND"].GetNetCode()
    reach = mm(0.3) + mm(clearance)  # via radius + clearance
    parts = [fp.GetBoundingBox(False, False) for fp in board.GetFootprints()
             if fp.GetReference() != "U1"]  # the module's underside is plain
    boxes, points, segs = [], [], []
    for pad in board.GetPads():
        if pad.GetNetCode() != gnd:
            boxes.append(pad.GetBoundingBox())
    for t in board.GetTracks():
        if isinstance(t, pcbnew.PCB_VIA):
            points.append((t.GetPosition(), t.GetWidth() // 2 + (0 if t.GetNetCode() != gnd else mm(0.3))))
        elif t.GetNetCode() != gnd:
            segs.append((t.GetStart(), t.GetEnd(), t.GetWidth() // 2))

    def in_box(b, p, m):
        return b.GetX() - m <= p.x <= b.GetRight() + m and b.GetY() - m <= p.y <= b.GetBottom() + m

    def seg_dist(p, a, b):
        dx, dy = b.x - a.x, b.y - a.y
        L = dx * dx + dy * dy
        u = 0 if L == 0 else max(0, min(1, ((p.x - a.x) * dx + (p.y - a.y) * dy) / L))
        return ((a.x + u * dx - p.x) ** 2 + (a.y + u * dy - p.y) ** 2) ** 0.5

    def ok(p, avoid_parts=True):
        if avoid_parts and any(in_box(b, p, reach) for b in parts):
            return False
        if any(in_box(b, p, reach) for b in boxes):
            return False
        if any(((q.x - p.x) ** 2 + (q.y - p.y) ** 2) ** 0.5 < w + reach for q, w in points):
            return False
        return all(seg_dist(p, a, b) >= w + reach for a, b, w in segs)

    return ok


def _via(board, p):
    v = pcbnew.PCB_VIA(board)
    v.SetPosition(p)
    v.SetWidth(mm(0.6))
    v.SetDrill(mm(0.3))
    v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
    v.SetNet(board.GetNetsByName()["GND"])
    board.Add(v)


def stitch(board, pitch=3.0, clearance=0.3):
    """Ground vias on a grid wherever they clear every other net, so the top and
    bottom pours (cut up by tracks) form one solid ground."""
    ok = _checker(board, clearance)
    added = 0
    y = 1.5
    while y < H - 1.4:
        x = 1.5
        while x < W - 1.4:
            if ok(pt(x, y)):
                _via(board, pt(x, y))
                added += 1
            x += pitch
        y += pitch
    print(f"added {added} ground stitching vias")


def fix_islands(board, clearance=0.3):
    """After filling: a top-layer ground island with no via and no through-hole
    ground pin is cut off. Put a via at a clear spot inside it. Returns count."""
    gnd = board.GetNetsByName()["GND"].GetNetCode()
    anchors = [t.GetPosition() for t in board.GetTracks()
               if isinstance(t, pcbnew.PCB_VIA) and t.GetNetCode() == gnd]
    anchors += [p.GetPosition() for p in board.GetPads()
                if p.GetNetCode() == gnd and p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH]
    ok = _checker(board, clearance)
    added = 0
    for z in board.Zones():
        if z.GetLayer() != pcbnew.F_Cu:
            continue
        polys = z.GetFilledPolysList(pcbnew.F_Cu)
        for i in range(polys.OutlineCount()):
            o = polys.Outline(i)
            if any(o.PointInside(a) for a in anchors):
                continue
            bb = o.BBox()
            step = mm(0.25)
            done = False
            y = bb.GetY()
            while y <= bb.GetBottom() and not done:
                x = bb.GetX()
                while x <= bb.GetRight() and not done:
                    p = pcbnew.VECTOR2I(int(x), int(y))
                    # the whole via pad must sit inside the island
                    ring = [pcbnew.VECTOR2I(int(x + dx), int(y + dy))
                            for dx, dy in ((mm(0.45), 0), (-mm(0.45), 0), (0, mm(0.45)), (0, -mm(0.45)))]
                    if o.PointInside(p) and all(o.PointInside(q) for q in ring) and ok(p, False):
                        _via(board, p)
                        added += 1
                        done = True
                    x += step
                y += step
            if not done:
                print("warning: could not reach a ground island at",
                      round(pcbnew.ToMM(bb.GetX()) - OX, 1), round(pcbnew.ToMM(bb.GetY()) - OY, 1))
    return added


def finish(board):
    board.Save(PCB)
    board = pcbnew.LoadBoard(PCB)  # filling a board built in memory crashes KiCad 7
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    if fix_islands(board):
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
    import zipfile  # JLCPCB takes one zip of Gerbers and drill files
    with zipfile.ZipFile(os.path.join(out, "gerbers-jlcpcb.zip"), "w", zipfile.ZIP_DEFLATED) as z:
        for f in sorted(os.listdir(out)):
            if f.startswith("clipon-v2-"):
                z.write(os.path.join(out, f), f)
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
