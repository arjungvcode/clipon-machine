#!/usr/bin/env python3
"""Regenerates wiring.svg:  python3 draw_wiring.py"""
import os

out = []


def add(s):
    out.append(s)


def line(*pts, cls="w"):
    add(f'<polyline class="{cls}" points="{" ".join(f"{x},{y}" for x, y in pts)}"/>')


def text(x, y, s, cls="t", anchor="start"):
    add(f'<text class="{cls}" x="{x}" y="{y}" text-anchor="{anchor}">{s}</text>')


def box(x, y, w, h, cls="b"):
    add(f'<rect class="{cls}" x="{x}" y="{y}" width="{w}" height="{h}" rx="6"/>')


def dot(x, y):
    add(f'<circle cx="{x}" cy="{y}" r="4" fill="#1c2430"/>')


def gnd(x, y):
    line((x, y), (x, y + 10))
    for i, half in enumerate((13, 8, 3)):
        line((x - half, y + 10 + 5 * i), (x + half, y + 10 + 5 * i))


def rail(x, y, label="3V3"):
    line((x, y), (x, y - 14))
    line((x - 12, y - 14), (x + 12, y - 14))
    text(x, y - 20, label, "s", "middle")


def res_h(x, y, label):
    box(x, y - 9, 50, 18, "r")
    text(x + 25, y - 15, label, "s", "middle")


def res_v(x, y, label, side=14):
    box(x - 9, y, 18, 44, "r")
    text(x + side, y + 26, label, "s", "start" if side > 0 else "end")


def cap_v(x, y, label):
    line((x, y), (x, y + 14))
    line((x - 13, y + 14), (x + 13, y + 14))
    line((x - 13, y + 22), (x + 13, y + 22))
    line((x, y + 22), (x, y + 36))
    text(x + 18, y + 22, label, "s")


add('<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="760" '
    'viewBox="0 0 1200 760" font-family="Helvetica,Arial,sans-serif">')
add("<style>.w{fill:none;stroke:#1c2430;stroke-width:2}"
    ".b{fill:#eef3fa;stroke:#2b4c7e;stroke-width:2}"
    ".r{fill:#fff;stroke:#1c2430;stroke-width:2}"
    ".t{font-size:15px;fill:#1c2430}.s{font-size:12px;fill:#1c2430}"
    ".h{font-size:22px;font-weight:bold;fill:#1c2430}"
    ".warn{font-size:13px;fill:#a3261b;font-weight:bold}</style>")
add('<rect width="1200" height="760" fill="#fff"/>')
text(30, 38, "Clip-on machine monitor: wiring (low-voltage side only)", "h")

# CT clamp: SCT-013-000 current output, burden across the jack
box(30, 170, 175, 120)
text(117, 198, "SCT-013-000", "t", "middle")
text(117, 218, "split-core CT, 2000 turns", "s", "middle")
text(117, 234, "100 A : 50 mA", "s", "middle")
text(117, 270, "3.5 mm jack: tip / sleeve", "s", "middle")
text(30, 312, "Clamp ONE insulated phase core,", "warn")
text(30, 330, "never the whole cable.", "warn")

# tip and sleeve, with the 47 ohm burden between them
line((205, 200), (300, 200))
text(210, 193, "tip", "s")
line((205, 262), (240, 262), (240, 430))
text(210, 255, "sleeve", "s")
dot(270, 200)
line((270, 200), (270, 212))
res_v(270, 212, "47 Ω burden", side=-14)
line((270, 256), (270, 300), (240, 300))
dot(240, 300)

# signal: tip -> 1k -> CT_ADC -> GPIO4
res_h(300, 200, "1 kΩ")
line((350, 200), (640, 200))
text(540, 192, "CT_ADC", "s")
dot(410, 200)
cap_v(410, 200, "100 nF  (fc ≈ 1.6 kHz)")
gnd(410, 236)
dot(500, 200)
line((500, 200), (500, 150))
box(465, 115, 70, 35, "r")
text(500, 137, "BAT54S", "s", "middle")
text(500, 106, "clamp to 3V3 / GND", "s", "middle")

# bias from a ferrite-filtered analogue rail
dot(240, 430)
line((240, 430), (330, 430))
rail(280, 340, "3V3")
line((280, 340), (280, 350))
box(268, 350, 24, 24, "r")
text(298, 366, "ferrite 600 Ω → 3V3_ANA", "s")
line((280, 374), (280, 384))
res_v(280, 384, "10 kΩ", side=-14)
line((280, 428), (280, 450))
dot(280, 430)
res_v(280, 450, "10 kΩ", side=-14)
gnd(280, 494)
cap_v(330, 430, "10 µF ‖ 100 nF")
gnd(330, 466)
text(160, 540, "Bias point 1.65 V: check it with a meter before plugging in the CT", "s")

# ESP32
box(640, 100, 220, 440)
text(750, 300, "ESP32-S3", "t", "middle")
text(750, 320, "DevKitC-1", "t", "middle")
text(652, 205, "GPIO4 (ADC1)", "s")
# I2C accelerometer
box(1010, 150, 160, 230)
text(1090, 404, "ADXL345 or LIS3DH", "t", "middle")
text(1090, 422, "on the motor, on a magnet", "s", "middle")
text(1090, 440, "ADXL345: CS→3V3, SDO→GND", "s", "middle")
pins = [("3V3", "VCC", 180), ("GND", "GND", 230), ("GPIO8", "SDA", 290), ("GPIO9", "SCL", 340)]
for esp, sensor, y in pins:
    text(848, y + 4, esp, "s", "end")
    line((860, y), (1010, y))
    text(1020, y + 4, sensor, "s")
for y, label in ((290, "100 Ω"), (340, "100 Ω")):
    box(905, y - 8, 40, 16, "r")
    text(925, y - 12, label, "s", "middle")
    dot(880, y)
    line((880, y), (880, y - 30))
text(890, 268, "2.2 kΩ pull-ups to 3V3", "s")
text(935, 140, "shielded cable under 1 m, shield to GND here only", "s", "middle")

# LED
text(652, 494, "GPIO21", "s")
line((640, 490), (610, 490), (610, 560), (640, 560))
res_h(640, 560, "330 Ω")
line((690, 560), (730, 560))
add('<circle class="r" cx="745" cy="560" r="15"/>')
text(745, 565, "LED", "s", "middle")
line((760, 560), (800, 560))
gnd(800, 560)

# power
box(640, 620, 220, 56)
text(750, 644, "Certified 5 V 1 A USB charger", "s", "middle")
text(750, 662, "into the USB port", "s", "middle")
line((840, 620), (840, 540))
text(890, 650, "(the PCB adds polyfuse, TVS and 470 µF)", "s")

text(30, 710, "All GND symbols are the same net. Never connect any of this to mains wiring.", "t")
text(30, 734, "A licensed electrician fits the CT with the machine isolated and locked out.", "warn")
add("</svg>")

path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "wiring.svg")
with open(path, "w", encoding="utf-8") as f:
    f.write("\n".join(out))
print("wrote", path)
