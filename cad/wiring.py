"""Wiring diagram generator (our own SVG) + pin-map single source.

Run: python3 cad/wiring.py   -> docs/wiring.svg ; checks that the docs/firmware-spec.md pin table == PINS and the
build-guide pin table == PINS (when those files exist). Exit code 1 on a mismatch.
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ESP32-S3-DevKitC-1 GPIO -> (signal, module, module pin)
PINS = {
    "GPIO4": ("SERVO_SH", "Shoulder servo", "signal (orange)"),
    "GPIO5": ("SERVO_EL", "Elbow servo", "signal (orange)"),
    "GPIO6": ("SERVO_PEN", "Pen-lift servo", "signal (orange)"),
    "GPIO7": ("KP_R1", "Keypad", "pin 1 (row 1)"),
    "GPIO15": ("KP_R2", "Keypad", "pin 2 (row 2)"),
    "GPIO16": ("KP_R3", "Keypad", "pin 3 (row 3)"),
    "GPIO17": ("KP_R4", "Keypad", "pin 4 (row 4)"),
    "GPIO18": ("KP_C1", "Keypad", "pin 5 (column 1)"),
    "GPIO8": ("KP_C2", "Keypad", "pin 6 (column 2)"),
    "GPIO9": ("KP_C3", "Keypad", "pin 7 (column 3)"),
    "GPIO10": ("VSERVO", "Servo-rail divider", "mid-point of 10k / 10k"),
    "GPIO38": ("RGB", "on-board RGB LED", "-"),
}
ORDER = ["GPIO4", "GPIO5", "GPIO6", "GPIO7", "GPIO15", "GPIO16", "GPIO17", "GPIO18", "GPIO8", "GPIO9", "GPIO10"]
POWER = [
    ("5 V 3 A adapter plug", "Panel DC jack 5.5 x 2.1", "centre +"),
    ("DC jack +", "Rocker switch", "in"),
    ("Rocker switch out (5V_SW)", "5V lever connector", "in"),
    ("5V lever connector", "3 servos", "red leads, soldered into one pigtail"),
    ("5V lever connector", "470 uF capacitor", "+ lead"),
    ("5V lever connector", "Servo-rail divider", "top of 10k (to GPIO10)"),
    ("5V lever connector", "Schottky diode 1N5819", "anode; cathode (band) to ESP32 5V pin"),
    ("DC jack -", "GND lever connector", "in"),
    ("GND lever connector", "3 servos (brown pigtail), capacitor -, divider bottom, ESP32 GND", "brown leads / GND"),
]
# Each 5-port lever connector takes exactly these 5 conductors (cad/params.py LEVER_*; guide step 2).
RAIL_WIRES = {
    "5V": ["rocker switch out", "servo red pigtail", "capacitor +", "divider top", "diode anode"],
    "GND": ["DC jack -", "servo brown pigtail", "capacitor -", "divider bottom", "ESP32 GND"],
}
LEVER_PORTS = 5
assert all(len(v) <= LEVER_PORTS for v in RAIL_WIRES.values()), RAIL_WIRES


def check_spec():
    spec = open(os.path.join(ROOT, "docs", "firmware-spec.md"), encoding="utf-8").read()
    rows = re.findall(r"^\|\s*(GPIO\d+)\s*\|\s*`?(\w+)`?\s*\|", spec, re.M)
    got = {p: s for p, s in rows}
    want = {p: v[0] for p, v in PINS.items()}
    if got != want:
        print("PIN MAP MISMATCH spec vs wiring.py", sorted(set(got.items()) ^ set(want.items())))
        return False
    print("pin map: firmware-spec.md == wiring.py (", len(want), "pins )")
    return True


def check_guide():
    guide = open(os.path.join(ROOT, "docs", "build-guide.md"), encoding="utf-8").read()
    rows = dict((p, t.strip()) for p, t in re.findall(r"^\|\s*(GPIO\d+)\s*\|\s*([^|]+)\|", guide, re.M))
    bad = []
    for pin, (sig, mod, mp) in PINS.items():
        if mod == "on-board RGB LED":
            continue
        want = f"{mod.lower()} {mp}"
        if want not in rows.get(pin, "").lower():
            bad.append((pin, want, rows.get(pin)))
    extra = sorted(set(rows) - set(PINS))
    print("guide pin table:", "OK" if not bad and not extra else (bad, extra))
    return not bad and not extra


def svg():
    W, H = 1400, 980
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
         'font-family="Helvetica, Arial, sans-serif" font-size="13">',
         f'<rect width="{W}" height="{H}" fill="#ffffff"/>']

    def box(x, y, w, h, title, fill):
        o.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="{fill}" stroke="#333" stroke-width="1.5"/>')
        o.append(f'<text x="{x + w / 2}" y="{y + 20}" text-anchor="middle" font-weight="bold">{title}</text>')

    def wire(x1, y1, x2, y2, col, mx, w=2.2):
        o.append(f'<path d="M{x1},{y1} H{mx} V{y2} H{x2}" fill="none" stroke="{col}" stroke-width="{w}"/>')
        o.append(f'<circle cx="{x1}" cy="{y1}" r="3.5" fill="{col}"/><circle cx="{x2}" cy="{y2}" r="3.5" fill="{col}"/>')

    ex, ey, ew, eh = 520, 100, 260, 600
    box(ex, ey, ew, eh, "ESP32-S3-DevKitC-1", "#e3f1f6")
    pin_y = {}
    servo_pins = ["GPIO4", "GPIO5", "GPIO6"]
    kp_pins = [p for p in ORDER if PINS[p][1] == "Keypad"]
    for i, p in enumerate(servo_pins):
        y = ey + 70 + i * 60
        pin_y[p] = y
        o.append(f'<text x="{ex + ew - 8}" y="{y + 4}" text-anchor="end">{PINS[p][0]} {p}</text>')
    for i, p in enumerate(kp_pins):
        y = ey + 70 + i * 40
        pin_y[p] = y
        o.append(f'<text x="{ex + 8}" y="{y + 4}">{p} {PINS[p][0]}</text>')
    pin_y["GPIO10"] = ey + 400
    o.append(f'<text x="{ex + ew - 8}" y="{ey + 404}" text-anchor="end">VSERVO GPIO10</text>')
    o.append(f'<text x="{ex + 8}" y="{ey + 470}" font-size="12">GPIO38: RGB LED on the board (status)</text>')
    for lbl, y in (("5V (from the diode)", ey + eh - 70), ("GND", ey + eh - 30)):
        o.append(f'<text x="{ex + ew / 2}" y="{y + 4}" text-anchor="middle">{lbl}</text>')

    # servos
    for i, (p, title) in enumerate(zip(servo_pins, ("Shoulder servo (MG90S)", "Elbow servo (MG90S)",
                                                   "Pen-lift servo (MG90S)"))):
        sy = 80 + i * 130
        box(1000, sy, 300, 100, title, "#f3e3f0")
        o.append(f'<text x="1010" y="{sy + 50}">orange: signal</text>')
        o.append(f'<text x="1010" y="{sy + 70}" fill="#c00000">red: 5V rail</text>')
        o.append(f'<text x="1010" y="{sy + 90}">brown: GND</text>')
        wire(ex + ew, pin_y[p], 1000, sy + 46, "#d07000", mx=860 + 20 * i)
    # divider
    box(1000, 480, 300, 110, "Servo-rail divider", "#eeeeee")
    o.append('<text x="1010" y="520">5V rail - 10k - GPIO10 - 10k - GND</text>')
    o.append('<text x="1010" y="542">100 nF from GPIO10 to GND</text>')
    o.append('<text x="1010" y="564">5.0 V on the rail gives 2.5 V</text>')
    wire(ex + ew, pin_y["GPIO10"], 1000, 516, "#555555", mx=900)
    # keypad
    box(60, 90, 300, 420, "3x4 membrane keypad", "#fff4cc")
    for i, p in enumerate(kp_pins):
        y = 150 + i * 40
        o.append(f'<text x="70" y="{y + 4}">{PINS[p][2]}</text>')
        wire(360, y, ex, pin_y[p], "#2a6a2a", mx=400 + 12 * i)
    o.append('<text x="70" y="450" font-size="11">pins counted left to right, keys facing you,</text>')
    o.append('<text x="70" y="466" font-size="11">tail at the bottom. Other keypads may differ:</text>')
    o.append('<text x="70" y="482" font-size="11">the console command "keys" shows row and column.</text>')
    # power chain
    py = 850
    box(20, py - 50, 180, 100, "5 V 3 A adapter", "#dddddd")
    o.append(f'<text x="30" y="{py + 12}" font-size="11">plug-in, 5.5 x 2.1 mm,</text>')
    o.append(f'<text x="30" y="{py + 28}" font-size="11">centre positive</text>')
    box(230, py - 50, 160, 100, "Panel DC jack", "#dddddd")
    box(420, py - 50, 150, 100, "Rocker switch", "#f6d0d0")
    box(600, py - 50, 200, 100, "5V lever connector", "#f6e1e1")
    o.append(f'<text x="610" y="{py + 6}" font-size="11">5-port: switch out, servo red</text>')
    o.append(f'<text x="610" y="{py + 21}" font-size="11">pigtail, capacitor +,</text>')
    o.append(f'<text x="610" y="{py + 36}" font-size="11">divider top, diode anode</text>')
    box(830, py - 50, 170, 100, "470 uF 16 V", "#eeeeee")
    o.append(f'<text x="840" y="{py + 12}" font-size="11">across 5V rail and GND</text>')
    box(1030, py - 50, 160, 100, "Diode 1N5819", "#eeeeee")
    o.append(f'<text x="1040" y="{py + 12}" font-size="11">band towards the ESP32</text>')
    box(1220, py - 50, 160, 100, "GND lever connector", "#e0e0f6")
    o.append(f'<text x="1230" y="{py + 6}" font-size="11">5-port: jack -, servo</text>')
    o.append(f'<text x="1230" y="{py + 21}" font-size="11">brown pigtail, cap -,</text>')
    o.append(f'<text x="1230" y="{py + 36}" font-size="11">divider, ESP32 GND</text>')
    for a, b in ((200, 230), (390, 420), (570, 600), (800, 830), (1000, 1030)):
        o.append(f'<path d="M{a},{py} H{b}" stroke="#c00000" stroke-width="3" fill="none"/>')
    o.append(f'<path d="M1110,{py - 50} V{ey + eh - 70} H{ex + ew}" stroke="#c00000" stroke-width="3" fill="none"/>')
    o.append(f'<path d="M700,{py - 50} V{py - 80} H950 V{80 + 66} H1000" stroke="#c00000" stroke-width="2" fill="none"/>')
    o.append(f'<path d="M950,{210 + 66} H1000 M950,{340 + 66} H1000 M950,{480 + 30} H1000" stroke="#c00000" '
             'stroke-width="2" fill="none"/>')
    o.append(f'<path d="M1300,{py - 50} V{ey + eh - 30} H{ex + ew}" stroke="#333" stroke-width="3" fill="none"/>')
    o.append(f'<text x="20" y="{py + 80}" font-size="12">22 AWG from the jack through the switch to the lever '
             'connectors. The ESP32 gets 5 V only through the diode, so a USB cable never feeds the servos.</text>')
    o.append(f'<text x="20" y="{py + 98}" font-size="12">Servo pigtails: solder the three red servo leads to one '
             '22 AWG red lead and the three browns to one black lead, heat shrink over each joint.</text>')
    o.append('<text x="945" y="100" font-size="11" fill="#c00000" text-anchor="end">3 reds = 1 pigtail</text>')
    o.append('<text x="30" y="40" font-size="20" font-weight="bold">Tic-tac-toe robot - wiring</text>')
    o.append('<text x="30" y="64" font-size="12">Pin map is the single source for firmware-spec.md and the build guide. '
             'All grounds meet at the GND lever connector. No mains anywhere: plug-in 5 V adapter only.</text>')
    o.append("</svg>")
    path = os.path.join(ROOT, "docs", "wiring.svg")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    open(path, "w").write("\n".join(o))
    print("wrote", path)


if __name__ == "__main__":
    svg()
    ok = True
    if os.path.exists(os.path.join(ROOT, "docs", "build-guide.md")):
        ok &= check_guide()
    if os.path.exists(os.path.join(ROOT, "docs", "firmware-spec.md")):
        ok &= check_spec()
    sys.exit(0 if ok else 1)
