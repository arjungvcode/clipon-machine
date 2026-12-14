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


def pins_of(sym):
    pins = []
    for unit in sym:
        if isinstance(unit, list) and unit[0] == "symbol":
            for p in unit:
                if isinstance(p, list) and p[0] == "pin":
                    at = next(n for n in p if isinstance(n, list) and n[0] == "at")
                    num = next(n for n in p if isinstance(n, list) and n[0] == "number")
                    pins.append((num[1].strip('"'), float(at[1]), float(at[2]), int(at[3])))
    return pins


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


# USB power and programming
part("J1", "Connector:USB_C_Receptacle_USB2.0_16P", "USB-C",
     "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
     "TYPE-C-31-M-12", "C165948", (55, 70),
     {"A4": "+5V", "A9": "+5V", "B4": "+5V", "B9": "+5V",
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

# 3.3 V regulator
part("U3", "Regulator_Linear:AMS1117-3.3", "AMS1117-3.3",
     "Package_TO_SOT_SMD:SOT-223-3_TabPin2", "AMS1117-3.3", "C6186", (185, 50),
     {"1": "GND", "2": "+3V3", "3": "+5V"})
cap("C4", "10uF", C0805, "0805B106K160NT", "C92341", (215, 50), "+5V")
cap("C5", "22uF", C0805, "0805X226M160NT", "C129302", (240, 50), "+3V3")

# Microcontroller
esp_nets = {"2": "+3V3", "1": "GND", "40": "GND", "41": "GND", "3": "EN",
            "27": "BOOT", "13": "USB_DM", "14": "USB_DP", "4": "LED",
            "12": "SDA", "17": "SCL", "18": "ESP_CS", "19": "ESP_MOSI",
            "20": "ESP_SCK", "21": "ESP_MISO"}
part("U1", "RF_Module:ESP32-S3-WROOM-1", "ESP32-S3-WROOM-1-N8R8",
     "RF_Module:ESP32-S3-WROOM-1", "ESP32-S3-WROOM-1-N8R8", "C2913201",
     (190, 150), esp_nets)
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

# CT input
part("J3", "Connector_Audio:AudioJack4", "CT jack",
     "Connector_Audio:Jack_3.5mm_PJ320D_Horizontal", "PJ-320D-B-SMT", "C2884940",
     (285, 60), {"T": "CT_SIG", "S": "CT_BIAS", "R2": "CT_BIAS"})
res("R3", "33R", "RC0603FR-0733RL", "C108661", (310, 60), "CT_SIG", "CT_BIAS")
res("R1", "10k", "RC0603FR-0710KL", "C98220", (335, 45), "+3V3", "CT_BIAS")
res("R2", "10k", "RC0603FR-0710KL", "C98220", (335, 80), "CT_BIAS", "GND")
cap("C1", "10uF", C0805, "0805B106K160NT", "C92341", (360, 80), "CT_BIAS")
res("R4", "1k", "RC0603FR-071KL", "C22548", (285, 100), "CT_SIG", "AIN0")
res("R5", "1k", "RC0603FR-071KL", "C22548", (310, 100), "CT_BIAS", "AIN1")
for ref, net, x in (("D1", "AIN0", 340), ("D2", "AIN1", 375)):
    part(ref, "Diode:BAT54S", "BAT54S", "Package_TO_SOT_SMD:SOT-23",
         "BAT54S,215", "C47546", (x, 105), {"1": "GND", "2": "+3V3", "3": net})
cap("C2", "100nF", C0603, "CC0603KRX7R9BB104", "C14663", (285, 140), "AIN0", "AIN1")
part("U2", "Analog_ADC:ADS1115IDGS", "ADS1115", "Package_SO:TSSOP-10_3x3mm_P0.5mm",
     "ADS1115IDGSR", "C37593", (330, 160),
     {"1": "GND", "3": "GND", "4": "AIN0", "5": "AIN1", "8": "+3V3",
      "9": "SDA", "10": "SCL"})
cap("C3", "100nF", C0603, "CC0603KRX7R9BB104", "C14663", (370, 150), "+3V3")
res("R6", "4.7k", "FRC0603F4701TS", "C2907034", (285, 175), "+3V3", "SDA")
res("R7", "4.7k", "FRC0603F4701TS", "C2907034", (370, 180), "+3V3", "SCL")

# Cable to the ADXL345 on the motor
for i, (ref, a, b) in enumerate((("R11", "ESP_CS", "ACC_CS"), ("R12", "ESP_MOSI", "ACC_SDA"),
                                 ("R13", "ESP_MISO", "ACC_SDO"), ("R14", "ESP_SCK", "ACC_SCL"))):
    res(ref, "100R", "RC0603FR-07100RL", "C105588", (285 + 22 * i, 215), a, b)
part("J2", "Connector_Generic:Conn_01x06", "ADXL345 cable",
     "Connector_JST:JST_XH_B6B-XH-A_1x06_P2.50mm_Vertical",
     "B6B-XH-A(LF)(SN)", "C144397", (355, 240),
     {"1": "+3V3", "2": "GND", "3": "ACC_CS", "4": "ACC_SDA", "5": "ACC_SDO", "6": "ACC_SCL"})

NOTES = [
    (40, 25, "USB 5 V power and programming"),
    (180, 25, "3.3 V regulator"),
    (95, 100, "ESP32-S3 and buttons"),
    (280, 25, "CT input: SCT-013-000 (100 A : 50 mA). Linear to about 70 A rms."),
    (280, 198, "Cable to ADXL345 on the motor: 3V3, GND, CS, SDA, SDO, SCL"),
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
        x, y = snap(p["at"][0]), snap(p["at"][1])
        pins = pins_of(sym)
        numbers = [n for n, *_ in pins]
        unknown = set(p["nets"]) - set(numbers)
        assert not unknown, f"{p['ref']}: no such pins {unknown}; has {numbers}"
        fplib, fpname = p["fp"].split(":")
        assert os.path.exists(f"{FP_DIR}/{fplib}.pretty/{fpname}.kicad_mod"), p["fp"]
        top = min(y - py for _, _, py, _ in pins)
        bottom = max(y - py for _, _, py, _ in pins)

        s = [f'(symbol (lib_id "{p["lib"]}") (at {x} {y} 0) (unit 1)'
             f' (in_bom yes) (on_board yes) (dnp no) (uuid {uid(p["ref"])})']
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
            ' (rev "2.0") (comment 1 "Schematic only: PCB not laid out, never built or tested"))')
    lib_block = "(lib_symbols " + " ".join(dump(s) for s in libs.values()) + ")"
    with open(os.path.join(HERE, PROJECT + ".kicad_sch"), "w") as f:
        f.write("\n".join([head, lib_block] + body +
                          ['(sheet_instances (path "/" (page "1"))))']) + "\n")


def write_bom():
    groups = {}
    for p in PARTS:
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
