#!/usr/bin/env python3
"""Writes clipon-v2.kicad_sch and bom.csv for the USB-powered board.

Needs KiCad 7 with its symbol and footprint libraries (Linux paths below).
Every connection is made by net label, so the table in PARTS is the circuit.
"""
import csv
import os
import re
import uuid

SYM_DIR = "/usr/share/kicad/symbols"
FP_DIR = "/usr/share/kicad/footprints"
HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = "clipon-v2"


def uid(key):
    return str(uuid.uuid5(uuid.NAMESPACE_URL, "clipon-v2/" + key))


# ---------- minimal s-expression reader/writer ----------
TOKEN = re.compile(r'\(|\)|"(?:\\.|[^"\\])*"|[^\s()]+')


def parse(text):
    stack = [[]]
    for tok in TOKEN.findall(text):
        if tok == "(":
            stack.append([])
        elif tok == ")":
            node = stack.pop()
            stack[-1].append(node)
        else:
            stack[-1].append(tok)
    return stack[0][0]


def dump(node):
    if isinstance(node, list):
        return "(" + " ".join(dump(n) for n in node) + ")"
    return node


_libs = {}


def symbols_of(lib):
    if lib not in _libs:
        with open(os.path.join(SYM_DIR, lib + ".kicad_sym")) as f:
            tree = parse(f.read())
        _libs[lib] = {n[1].strip('"'): n for n in tree
                      if isinstance(n, list) and n[0] == "symbol"}
    return _libs[lib]


def load_symbol(lib_id):
    """Returns the symbol with any 'extends' parent folded in."""
    lib, name = lib_id.split(":")
    node = symbols_of(lib)[name]
    ext = [n for n in node if isinstance(n, list) and n[0] == "extends"]
    if ext:
        parent_name = ext[0][1].strip('"')
        parent = symbols_of(lib)[parent_name]
        props = {n[1]: n for n in node if isinstance(n, list) and n[0] == "property"}
        out = ["symbol", f'"{lib_id}"']
        for n in parent[2:]:
            if isinstance(n, list) and n[0] == "property":
                out.append(props.pop(n[1], n))
            elif isinstance(n, list) and n[0] == "symbol":
                unit = n[1].strip('"')[len(parent_name):]
                out.append(["symbol", f'"{name}{unit}"'] + n[2:])
            else:
                out.append(n)
        out += props.values()
        return out
    return ["symbol", f'"{lib_id}"'] + node[2:]


def pins_of(sym, with_names=False):
    pins = []
    for unit in sym:
        if isinstance(unit, list) and unit[0] == "symbol":
            for p in unit:
                if isinstance(p, list) and p[0] == "pin":
                    at = next(n for n in p if isinstance(n, list) and n[0] == "at")
                    num = next(n for n in p if isinstance(n, list) and n[0] == "number")
                    name = next(n for n in p if isinstance(n, list) and n[0] == "name")
                    pin = (num[1].strip('"'), float(at[1]), float(at[2]), int(at[3]))
                    pins.append(pin + (name[1].strip('"'),) if with_names else pin)
    return pins


def resolve_nets(p):
    """Turns pin names (e.g. IO4) into pin numbers, keeping every pin of a name."""
    if p.get("_resolved"):
        return p["nets"]
    pins = pins_of(load_symbol(p["lib"]), with_names=True)
    numbers = {n for n, *_ in pins}
    out = {}
    for key, net in p["nets"].items():
        if key in numbers:
            out[key] = net
        else:
            hits = [n for n, _, _, _, name in pins if name == key]
            assert hits, f"{p['ref']}: no pin named {key}"
            for n in hits:
                out[n] = net
    p["nets"], p["_resolved"] = out, True
    return out


# ---------- the circuit ----------
R = "Device:R"
C = "Device:C"
R0603 = "Resistor_SMD:R_0603_1608Metric"
C0603 = "Capacitor_SMD:C_0603_1608Metric"
C0805 = "Capacitor_SMD:C_0805_2012Metric"

PARTS = []


def part(ref, lib_id, value, footprint, mpn, lcsc, at, nets):
    PARTS.append(dict(ref=ref, lib=lib_id, value=value, fp=footprint,
                      mpn=mpn, lcsc=lcsc, at=at, nets=nets))


def res(ref, value, mpn, lcsc, at, a, b):
    part(ref, R, value, R0603, mpn, lcsc, at, {"1": a, "2": b})


def cap(ref, value, fp, mpn, lcsc, at, a, b="GND"):
    part(ref, C, value, fp, mpn, lcsc, at, {"1": a, "2": b})


# USB power, protection and programming
part("J1", "Connector:USB_C_Receptacle_USB2.0_16P", "USB-C",
     "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
     "TYPE-C-31-M-12", "C165948", (55, 70),
     {"A4": "VBUS", "A9": "VBUS", "B4": "VBUS", "B9": "VBUS",
      "A1": "GND", "A12": "GND", "B1": "GND", "B12": "GND", "S1": "GND",
      "A5": "CC1", "B5": "CC2",
      "A6": "USB_CONN_DP", "B6": "USB_CONN_DP",
      "A7": "USB_CONN_DM", "B7": "USB_CONN_DM"})
res("R9", "5.1k", "RC0603FR-075K1L", "C105580", (100, 45), "CC1", "GND")
res("R10", "5.1k", "RC0603FR-075K1L", "C105580", (100, 70), "CC2", "GND")
part("U4", "Power_Protection:USBLC6-2SC6", "USBLC6-2SC6",
     "Package_TO_SOT_SMD:SOT-23-6", "USBLC6-2SC6", "C7519", (130, 60),
     {"1": "USB_CONN_DP", "6": "USB_DP", "3": "USB_CONN_DM", "4": "USB_DM",
      "2": "GND", "5": "+5V"})
part("F1", "Device:Polyfuse", "500mA", "Fuse:Fuse_1206_3216Metric",
     "1206L050/15YR-A", "C315893", (160, 40), {"1": "VBUS", "2": "+5V"})
part("D4", "Device:D_Zener", "SMBJ5.0A", "Diode_SMD:D_SMB",
     "SMBJ5.0A", "C83333", (165, 100), {"1": "+5V", "2": "GND"})
part("C9", "Device:C_Polarized", "470uF 10V", "Capacitor_SMD:CP_Elec_8x10",
     "EEEFK1A471AP", "C178529", (195, 100), {"1": "+5V", "2": "GND"})

# 3.3 V regulator (low dropout, so the fuse's voltage drop is tolerated)
part("U3", "Regulator_Linear:AP2112K-3.3", "AP2112K-3.3",
     "Package_TO_SOT_SMD:SOT-23-5", "AP2112K-3.3TRG1", "C51118", (205, 50),
     {"1": "+5V", "2": "GND", "3": "+5V", "5": "+3V3"})
cap("C4", "10uF", C0805, "0805B106K160NT", "C92341", (235, 50), "+5V")
cap("C5", "22uF", C0805, "0805X226M160NT", "C129302", (255, 50), "+3V3")
part("FB1", "Device:FerriteBead_Small", "600R@100MHz", "Inductor_SMD:L_0603_1608Metric",
     "GZ1608D601TF", "C1002", (228, 88), {"1": "+3V3", "2": "3V3_ANA"})
cap("C11", "100nF", C0603, "CC0603KRX7R9BB104", "C14663", (268, 88), "3V3_ANA")

# Microcontroller (pins by name; see the symbol for numbers)
part("U1", "RF_Module:ESP32-S3-WROOM-1", "ESP32-S3-WROOM-1-N8R8",
     "RF_Module:ESP32-S3-WROOM-1", "ESP32-S3-WROOM-1-N8R8", "C2913201",
     (190, 150), {"3V3": "+3V3", "GND": "GND", "EN": "EN", "IO0": "BOOT",
                  "IO19": "USB_DM", "IO20": "USB_DP", "IO4": "CT_ADC",
                  "IO8": "SDA", "IO9": "SCL", "IO21": "LED"})
cap("C6", "10uF", C0805, "0805B106K160NT", "C92341", (130, 120), "+3V3")
cap("C7", "100nF", C0603, "CC0603KRX7R9BB104", "C14663", (130, 145), "+3V3")
res("R8", "10k", "RC0603FR-0710KL", "C98220", (100, 120), "+3V3", "EN")
cap("C8", "1uF", C0603, "CL10A105KB8NNNC", "C15849", (100, 145), "EN")
for ref, net, label, y in (("SW1", "EN", "RESET", 175), ("SW2", "BOOT", "BOOT", 195)):
    part(ref, "Switch:SW_Push", label, "Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A",
         "TS-1187A-B-A-B", "C318884", (110, y), {"1": net, "2": "GND"})
res("R15", "330R", "RC0603FR-07330RL", "C105881", (100, 225), "LED", "LED_A")
part("D3", "Device:LED", "Red", "LED_SMD:LED_0603_1608Metric",
     "KT-0603R", "C2286", (130, 225), {"2": "LED_A", "1": "GND"})

# CT input: burden across the jack, mid-rail bias, RC filter and clamp to ADC1
part("J3", "Connector_Audio:AudioJack4", "CT jack",
     "Connector_Audio:Jack_3.5mm_PJ320D_Horizontal", "PJ-320D-B-SMT", "C2884940",
     (285, 60), {"T": "CT_SIG", "S": "CT_BIAS", "R2": "CT_BIAS"})
res("R3", "47R", "0603WAF470JT5E", "C23182", (310, 60), "CT_SIG", "CT_BIAS")
res("R1", "10k", "RC0603FR-0710KL", "C98220", (335, 45), "3V3_ANA", "CT_BIAS")
res("R2", "10k", "RC0603FR-0710KL", "C98220", (335, 80), "CT_BIAS", "GND")
cap("C1", "10uF", C0805, "0805B106K160NT", "C92341", (360, 80), "CT_BIAS")
cap("C10", "100nF", C0603, "CC0603KRX7R9BB104", "C14663", (380, 80), "CT_BIAS")
res("R4", "1k", "RC0603FR-071KL", "C22548", (290, 110), "CT_SIG", "CT_ADC")
cap("C2", "100nF", C0603, "CC0603KRX7R9BB104", "C14663", (320, 125), "CT_ADC")
part("D1", "Diode:BAT54S", "BAT54S", "Package_TO_SOT_SMD:SOT-23",
     "BAT54S,215", "C47546", (350, 115), {"1": "GND", "2": "+3V3", "3": "CT_ADC"})

# I2C accelerometer on a shielded cable (ADXL345 or LIS3DH breakout)
res("R6", "2.2k", "0603WAF2201T5E", "C4190", (290, 175), "+3V3", "SDA")
res("R7", "2.2k", "0603WAF2201T5E", "C4190", (310, 175), "+3V3", "SCL")
res("R11", "100R", "RC0603FR-07100RL", "C105588", (290, 210), "SDA", "ACC_SDA")
res("R12", "100R", "RC0603FR-07100RL", "C105588", (315, 210), "SCL", "ACC_SCL")
cap("C3", "100nF", C0603, "CC0603KRX7R9BB104", "C14663", (340, 210), "+3V3")
part("J2", "Connector_Generic:Conn_01x04", "Accelerometer",
     "Connector_JST:JST_XH_B4B-XH-A_1x04_P2.50mm_Vertical",
     "B4B-XH-A(LF)(SN)", "C144395", (365, 240),
     {"1": "+3V3", "2": "GND", "3": "ACC_SDA", "4": "ACC_SCL"})

for i, (x, y) in enumerate(((40, 250), (55, 250), (70, 250), (85, 250))):
    part(f"H{i + 1}", "Mechanical:MountingHole", "M3", "MountingHole:MountingHole_3.2mm_M3",
         "", "", (x, y), {})

NOTES = [
    (40, 25, "USB 5 V: polyfuse, TVS, 470 uF bulk"),
    (195, 25, "3.3 V LDO, ferrite-filtered 3V3_ANA"),
    (95, 100, "ESP32-S3 and buttons"),
    (280, 25, "CT: SCT-013-000 (2000:1), 47R burden = 42.6 A/V, about 30 A rms range"),
    (280, 160, "I2C accelerometer on GPIO8/9, 2.2k pull-ups, 100R series"),
    (35, 240, "Mounting holes"),
]


# ---------- write the schematic ----------
def snap(v):
    return round(round(v / 1.27) * 1.27, 4)


def effects(justify=None, hide=False):
    e = "(effects (font (size 1.27 1.27))"
    if justify:
        e += f" (justify {justify})"
    if hide:
        e += " hide"
    return e + ")"


def build():
    root = uid("root")
    libs, body = {}, []
    for p in PARTS:
        sym = libs.setdefault(p["lib"], load_symbol(p["lib"]))
        resolve_nets(p)
        x, y = snap(p["at"][0]), snap(p["at"][1])
        pins = pins_of(sym)
        numbers = [n for n, *_ in pins]
        unknown = set(p["nets"]) - set(numbers)
        assert not unknown, f"{p['ref']}: no such pins {unknown}; has {numbers}"
        fplib, fpname = p["fp"].split(":")
        assert os.path.exists(f"{FP_DIR}/{fplib}.pretty/{fpname}.kicad_mod"), p["fp"]
        top = min([y - py for _, _, py, _ in pins] or [y - 2.54])
        bottom = max([y - py for _, _, py, _ in pins] or [y + 2.54])
        in_bom = "yes" if p["lcsc"] else "no"

        s = [f'(symbol (lib_id "{p["lib"]}") (at {x} {y} 0) (unit 1)'
             f' (in_bom {in_bom}) (on_board yes) (dnp no) (uuid {uid(p["ref"])})']
        small = p["lib"] in (R, C)
        ref_at = (x + 2.54, y - 1.27) if small else (x - 10.16, top - 3.81)
        val_at = (x + 2.54, y + 1.27) if small else (x + 13.97, bottom + 3.81)
        just = "left" if small else None
        s.append(f'(property "Reference" "{p["ref"]}" (at {ref_at[0]} {ref_at[1]} 0) {effects(just)})')
        s.append(f'(property "Value" "{p["value"]}" (at {val_at[0]} {val_at[1]} 0) {effects(just)})')
        for k, v in (("Footprint", p["fp"]), ("MPN", p["mpn"]), ("LCSC", p["lcsc"])):
            s.append(f'(property "{k}" "{v}" (at {x} {y} 0) {effects(hide=True)})')
        for n in numbers:
            s.append(f'(pin "{n}" (uuid {uid(p["ref"] + "/pin" + n)}))')
        s.append(f'(instances (project "{PROJECT}" (path "/{root}"'
                 f' (reference "{p["ref"]}") (unit 1)))))')
        body.append(" ".join(s))

        done = {}
        for num, px, py, ang in pins:
            cx, cy = round(x + px, 4), round(y - py, 4)
            net = p["nets"].get(num)
            if (cx, cy) in done:  # stacked pins share one connection point
                assert net in (None, done[(cx, cy)]), f"{p['ref']} pin {num} conflicts"
                continue
            if net is None:
                if not any(round(x + qx, 4) == cx and round(y - qy, 4) == cy and m in p["nets"]
                           for m, qx, qy, _ in pins):
                    body.append(f'(no_connect (at {cx} {cy}) (uuid {uid(p["ref"] + "/nc" + num)}))')
                continue
            done[(cx, cy)] = net
            dx, dy, la, lj = {0: (-1, 0, 180, "right"), 180: (1, 0, 0, "left"),
                              90: (0, 1, 270, "right"), 270: (0, -1, 90, "left")}[ang]
            ex, ey = round(cx + 2.54 * dx, 4), round(cy + 2.54 * dy, 4)
            body.append(f'(wire (pts (xy {cx} {cy}) (xy {ex} {ey}))'
                        f' (stroke (width 0) (type default)) (uuid {uid(p["ref"] + "/w" + num)}))')
            body.append(f'(global_label "{net}" (shape passive) (at {ex} {ey} {la})'
                        f' {effects(lj)} (uuid {uid(p["ref"] + "/l" + num)}))')

    for x, y, text in NOTES:
        body.append(f'(text "{text}" (at {x} {y} 0) (effects (font (size 2 2) bold)'
                    f' (justify left bottom)) (uuid {uid(text)}))')

    head = (f'(kicad_sch (version 20230121) (generator eeschema) (uuid {root}) (paper "A3")'
            ' (title_block (title "Clip-on machine monitor, USB-powered board")'
            ' (rev "2.1") (comment 1 "Laid out in clipon-v2.kicad_pcb. Never built or tested."))')
    lib_block = "(lib_symbols " + " ".join(dump(s) for s in libs.values()) + ")"
    with open(os.path.join(HERE, PROJECT + ".kicad_sch"), "w") as f:
        f.write("\n".join([head, lib_block] + body +
                          ['(sheet_instances (path "/" (page "1"))))']) + "\n")


def write_bom():
    groups = {}
    for p in PARTS:
        if not p["lcsc"]:
            continue
        groups.setdefault((p["value"] if p["lcsc"] != "C318884" else "Push button",
                           p["fp"].split(":")[1], p["mpn"], p["lcsc"]), []).append(p["ref"])

    def order(ref):
        m = re.match(r"([A-Z]+)(\d+)", ref)
        return m.group(1), int(m.group(2))

    with open(os.path.join(HERE, "bom.csv"), "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["Designator", "Quantity", "Comment", "Footprint",
                    "Manufacturer Part Number", "LCSC Part Number"])
        for (value, fp, mpn, lcsc), refs in sorted(groups.items(),
                                                   key=lambda g: order(min(g[1], key=order))):
            w.writerow([", ".join(sorted(refs, key=order)), len(refs), value, fp, mpn, lcsc])


if __name__ == "__main__":
    build()
    write_bom()
    print(f"{len(PARTS)} parts written")
