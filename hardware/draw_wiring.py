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


add('<svg xmlns="http://www.w3.org/2000/svg" width="1200" height="720" '
    'viewBox="0 0 1200 720" font-family="Helvetica,Arial,sans-serif">')
add("<style>.w{fill:none;stroke:#1c2430;stroke-width:2}"
    ".b{fill:#eef3fa;stroke:#2b4c7e;stroke-width:2}"
    ".r{fill:#fff;stroke:#1c2430;stroke-width:2}"
    ".t{font-size:15px;fill:#1c2430}.s{font-size:12px;fill:#1c2430}"
    ".h{font-size:22px;font-weight:bold;fill:#1c2430}"
    ".warn{font-size:13px;fill:#a3261b;font-weight:bold}</style>")
add('<rect width="1200" height="720" fill="#fff"/>')
text(30, 38, "Clip-on machine monitor: wiring (low-voltage side only)", "h")

# CT clamp
box(30, 190, 170, 110)
text(115, 220, "SCT-013-030", "t", "middle")
text(115, 240, "split-core CT", "s", "middle")
text(115, 256, "30 A : 1 V", "s", "middle")
text(115, 280, "3.5 mm jack socket", "s", "middle")
text(30, 322, "Clamp ONE insulated phase core,", "warn")
text(30, 340, "never the whole cable.", "warn")

# signal: tip -> 1k -> ADC node -> ESP32
line((200, 215), (300, 215))
text(206, 208, "tip", "s")
res_h(300, 215, "1 kΩ")
line((350, 215), (640, 215))
text(560, 207, "CT signal", "s")

# parts on the ADC node
dot(400, 215)
cap_v(400, 215, "100 nF")
gnd(400, 251)
dot(480, 215)
line((480, 215), (480, 225))
res_v(480, 225, "1 MΩ")
gnd(480, 269)
dot(540, 215)
line((540, 215), (540, 160))
box(505, 125, 70, 35, "r")
text(540, 147, "BAT54S", "s", "middle")
text(540, 116, "clamp: 3V3 / GND", "s", "middle")

# bias network
line((200, 270), (240, 270), (240, 440), (330, 440))
text(206, 263, "sleeve", "s")
dot(280, 440)
rail(280, 366)
line((280, 366), (280, 376))
res_v(280, 376, "10 kΩ")
line((280, 420), (280, 460))
res_v(280, 460, "10 kΩ")
gnd(280, 504)
cap_v(330, 440, "10 µF")
gnd(330, 476)
text(195, 560, "Bias point: about 1.65 V", "s")

# ESP32
box(640, 110, 220, 420)
text(750, 290, "ESP32-S3", "t", "middle")
text(750, 310, "DevKitC-1", "t", "middle")
text(652, 220, "GPIO1 (ADC)", "s")
pins = [("3V3", "VCC", 180), ("GND", "GND", 220), ("GPIO10", "CS", 260),
        ("GPIO11", "SDA (MOSI)", 300), ("GPIO12", "SCL (SCK)", 340),
        ("GPIO13", "SDO (MISO)", 380)]
box(1010, 150, 160, 270)
text(1090, 450, "ADXL345 breakout", "t", "middle")
text(1090, 468, "on the motor, on a magnet", "s", "middle")
for esp, sensor, y in pins:
    text(848, y + 4, esp, "s", "end")
    line((860, y), (1010, y))
    text(1020, y + 4, sensor, "s")
text(935, 140, "shielded cable, 50 cm max", "s", "middle")

# LED
text(652, 494, "GPIO4", "s")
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
text(750, 662, "plug into the USB (UART) port", "s", "middle")
line((840, 620), (840, 530))

text(30, 650, "All GND symbols are the same net. Never connect any of this to mains wiring.", "t")
text(30, 676, "A licensed electrician fits the CT with the machine isolated and locked out.", "warn")
add("</svg>")

path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "wiring.svg")
with open(path, "w", encoding="utf-8") as f:
    f.write("\n".join(out))
print("wrote", path)
