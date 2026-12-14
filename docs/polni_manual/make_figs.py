#!/usr/bin/env python3
"""Generates the manual's figures (figs/*.svg). build.mjs inlines them where a
part says <!--FIG:name-->.  python3 docs/polni_manual/make_figs.py

One visual language for every figure: 1 SVG unit = 1 mm at full text width
(182 mm), body text >= 3 units (8.5 pt), labels on white pills so they never sit
on a line, subsystem colours shared with the chapter colours."""
import math, os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "figs")

INK, INK2, MUT, LINE, SOFT = "#0f1b2d", "#334155", "#64748b", "#cbd5e1", "#f4f6fa"
ARI, ARI_S = "#2563eb", "#edf3ff"
GS, GS_S = "#0d9488", "#e4f5f2"
NAD, NAD_S = "#ea580c", "#fff0e6"
UWB, UWB_S = "#7c3aed", "#f2ecff"
OK, OK_S, WARN, BAD, BAD_S = "#0e9f6e", "#e3f6ee", "#d97706", "#dc2626", "#fde8e8"


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def tw(s, size, bold=False):
    """Approximate rendered width of Inter text (units)."""
    w = 0.0
    for c in s:
        if c in " ":
            w += 0.27
        elif c in ".,:;'|!il·":
            w += 0.28
        elif c in "-–()[]/":
            w += 0.36
        elif c.isupper() or c.isdigit() or c in "MW%→←↑↓≥≤±":
            w += 0.64
        else:
            w += 0.54
    return w * size * (1.07 if bold else 1.0)


class Fig:
    def __init__(self, name, w, h, cls=None):
        self.name, self.w, self.h, self.cls = name, w, h, cls
        self.body, self.colors = [], set()

    def add(self, s):
        self.body.append(s)

    def text(self, x, y, s, size=3.0, w=500, fill=INK, anchor="start", mono=False, ls=0):
        fam = ' font-family="JetBrains Mono"' if mono else ""
        lsp = f' letter-spacing="{ls}"' if ls else ""
        self.add(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" font-weight="{w}" fill="{fill}" '
                 f'text-anchor="{anchor}"{fam}{lsp}>{esc(s)}</text>')

    def lines(self, x, y, rows, size=3.0, w=500, fill=INK, gap=1.38, anchor="start"):
        for i, r in enumerate(rows):
            if isinstance(r, tuple):
                self.text(x, y + i * size * gap, r[0], size, r[1], r[2] if len(r) > 2 else fill, anchor)
            else:
                self.text(x, y + i * size * gap, r, size, w, fill, anchor)

    def rect(self, x, y, w, h, fill="#fff", stroke=LINE, r=2.2, sw=0.4, dash=None, opacity=None):
        d = f' stroke-dasharray="{dash}"' if dash else ""
        o = f' opacity="{opacity}"' if opacity is not None else ""
        self.add(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" rx="{r}" fill="{fill}" '
                 f'stroke="{stroke}" stroke-width="{sw}"{d}{o}/>')

    def card(self, x, y, w, h, color, fill, title, sub=None, tsize=3.6):
        """Rounded box with a coloured title strip."""
        self.rect(x, y, w, h, fill, color, 2.4, 0.5)
        self.add(f'<path d="M{x+2.4:.2f} {y:.2f} H{x+w-2.4:.2f} A2.4 2.4 0 0 1 {x+w:.2f} {y+2.4:.2f} '
                 f'V{y+7:.2f} H{x:.2f} V{y+2.4:.2f} A2.4 2.4 0 0 1 {x+2.4:.2f} {y:.2f} Z" fill="{color}"/>')
        self.text(x + 3, y + 5.0, title, tsize, 800, "#fff")
        if sub:
            self.text(x + w - 3, y + 5.0, sub, 2.7, 600, "#ffffffcc", "end")

    def marker(self, color):
        self.colors.add(color)
        return f"url(#{self.name}-a{color[1:]})"

    def arrow(self, d, color=INK2, sw=0.5, dash=None, head=True, tail=False):
        m = self.marker(color)
        a = f' marker-end="{m}"' if head else ""
        b = f' marker-start="{m}"' if tail else ""
        ds = f' stroke-dasharray="{dash}"' if dash else ""
        self.add(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{sw}" '
                 f'stroke-linecap="round" stroke-linejoin="round"{ds}{a}{b}/>')

    def pill(self, x, y, s, color, size=2.8, w=700, bg="#fff", anchor="middle", solid=False):
        tl = tw(s, size, w >= 700)
        pw, ph = tl + 2.6, size + 1.9
        x0 = x - pw / 2 if anchor == "middle" else (x if anchor == "start" else x - pw)
        fill, tcol = (color, "#fff") if solid else (bg, color)
        self.rect(x0, y - ph / 2, pw, ph, fill, color, ph / 2, 0.35)
        self.text(x0 + pw / 2, y + size * 0.36, s, size, w, tcol, "middle")
        return pw

    def badge(self, x, y, n, color, r=2.5):
        self.add(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r}" fill="{color}" stroke="#fff" stroke-width="0.6"/>')
        self.text(x, y + r * 0.42, str(n), r * 1.15, 800, "#fff", "middle")

    def svg(self):
        defs = "".join(
            f'<marker id="{self.name}-a{c[1:]}" viewBox="0 0 10 10" refX="8.6" refY="5" markerWidth="5.2" '
            f'markerHeight="5.2" markerUnits="userSpaceOnUse" orient="auto-start-reverse">'
            f'<path d="M0.6 0.8 L9.4 5 L0.6 9.2 Z" fill="{c}"/></marker>' for c in sorted(self.colors))
        cls = f' class="{self.cls}"' if self.cls else ""
        return (f'<svg{cls} viewBox="0 0 {self.w} {self.h}" xmlns="http://www.w3.org/2000/svg" '
                f'font-family="Inter, sans-serif"><defs>{defs}</defs>' + "".join(self.body) + "</svg>")

    def save(self):
        os.makedirs(OUT, exist_ok=True)
        with open(os.path.join(OUT, self.name + ".svg"), "w") as f:
            f.write(self.svg())


# ---------------------------------------------------------------- rocket art
def rocket(f, x, y, s=1.0, nose_down=True, flame=0.0, legs=False, body="#e5e9f0", accent=ARI):
    """Daidalos: slim body, 4 fins at the tail, landing motor + legs at the NOSE.
    (x, y) = nose tip; nose_down=True draws it as it lands."""
    k = 1 if nose_down else -1
    g = []
    def P(px, py):
        return f"{x + px * s:.2f} {y - k * py * s:.2f}"
    L, R = 9.0, 4.2     # length scale, radius
    # flame out of the nose (landing motor)
    if flame > 0:
        fl = flame
        g.append(f'<path d="M{P(-2.6,0)} C{P(-3.6,-fl*0.35)} {P(-1.2,-fl*0.8)} {P(0,-fl)} '
                 f'C{P(1.2,-fl*0.8)} {P(3.6,-fl*0.35)} {P(2.6,0)} Z" fill="url(#flameG)"/>')
        g.append(f'<path d="M{P(-1.3,0)} C{P(-1.6,-fl*0.3)} {P(-0.4,-fl*0.55)} {P(0,-fl*0.62)} '
                 f'C{P(0.4,-fl*0.55)} {P(1.6,-fl*0.3)} {P(1.3,0)} Z" fill="#fff7d6"/>')
    # nozzle
    g.append(f'<path d="M{P(-1.8,0)} L{P(1.8,0)} L{P(1.3,2.2)} L{P(-1.3,2.2)} Z" fill="#475569"/>')
    # nose cone (ogive) from y=2 to y=12
    g.append(f'<path d="M{P(-1.3,2.2)} C{P(-3.2,4.5)} {P(-R,8)} {P(-R,12)} L{P(R,12)} '
             f'C{P(R,8)} {P(3.2,4.5)} {P(1.3,2.2)} Z" fill="{body}" stroke="#94a3b8" stroke-width="{0.25*s:.2f}"/>')
    # body tube
    top = 12 + 6.2 * L
    g.append(f'<path d="M{P(-R,12)} L{P(-R,top)} L{P(R,top)} L{P(R,12)} Z" fill="{body}" '
             f'stroke="#94a3b8" stroke-width="{0.25*s:.2f}"/>')
    g.append(f'<path d="M{P(-R+1.2,12.5)} L{P(-R+1.2,top-0.5)} L{P(-R+2.3,top-0.5)} L{P(-R+2.3,12.5)} Z" '
             f'fill="#ffffff" opacity="0.55"/>')
    # accent bands
    for b in (16, top - 8):
        g.append(f'<path d="M{P(-R,b)} L{P(-R,b+1.6)} L{P(R,b+1.6)} L{P(R,b)} Z" fill="{accent}"/>')
    g.append(f'<path d="M{P(-R,30)} L{P(-R,31)} L{P(R,31)} L{P(R,30)} Z" fill="#0f1b2d" opacity="0.35"/>')
    # fins at the tail (top when nose down)
    g.append(f'<path d="M{P(-R,top-14)} L{P(-R-6.5,top-6)} L{P(-R-6.5,top+1.5)} L{P(-R,top)} Z" '
             f'fill="{accent}"/>')
    g.append(f'<path d="M{P(R,top-14)} L{P(R+6.5,top-6)} L{P(R+6.5,top+1.5)} L{P(R,top)} Z" '
             f'fill="{accent}"/>')
    g.append(f'<path d="M{P(-0.8,top-13)} L{P(0.8,top-13)} L{P(0.8,top+1.5)} L{P(-0.8,top+1.5)} Z" '
             f'fill="#1d4ed8"/>')
    # legs at the nose end
    if legs:
        for sx in (-1, 1):
            g.append(f'<path d="M{P(sx*R,16)} L{P(sx*(R+7.5),-1.5)}" stroke="#334155" '
                     f'stroke-width="{0.9*s:.2f}" stroke-linecap="round" fill="none"/>')
            g.append(f'<path d="M{P(sx*(R+5.5),-1.5)} L{P(sx*(R+9.5),-1.5)}" stroke="#334155" '
                     f'stroke-width="{0.9*s:.2f}" stroke-linecap="round" fill="none"/>')
    f.add("<g>" + "".join(g) + "</g>")


def flame_defs(f):
    f.add('<defs><linearGradient id="flameG" x1="0" y1="0" x2="0" y2="1">'
          '<stop offset="0" stop-color="#fde68a"/><stop offset="0.45" stop-color="#fb923c"/>'
          '<stop offset="1" stop-color="#ea580c" stop-opacity="0"/></linearGradient></defs>')


# ================================================================ COVER
def cover():
    f = Fig("cover", 210, 297, "bg")
    f.add('<defs><linearGradient id="sky" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="#07101f"/>'
          '<stop offset="0.62" stop-color="#0e2140"/><stop offset="1" stop-color="#16325a"/></linearGradient>'
          '<radialGradient id="glow" cx="0.5" cy="0.5" r="0.5"><stop offset="0" stop-color="#fb923c" stop-opacity="0.55"/>'
          '<stop offset="1" stop-color="#fb923c" stop-opacity="0"/></radialGradient>'
          '<linearGradient id="traj" x1="0" y1="0" x2="1" y2="0"><stop offset="0" stop-color="#60a5fa" stop-opacity="0.15"/>'
          '<stop offset="0.5" stop-color="#93c5fd" stop-opacity="0.9"/><stop offset="1" stop-color="#60a5fa" stop-opacity="0.35"/>'
          '</linearGradient></defs>')
    flame_defs(f)
    f.rect(0, 0, 210, 297, "url(#sky)", "none", 0, 0)
    import random
    rnd = random.Random(7)
    for _ in range(80):
        x, y, r = rnd.uniform(0, 210), rnd.uniform(0, 190), rnd.uniform(0.15, 0.55)
        f.add(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r:.2f}" fill="#cbd5e1" opacity="{rnd.uniform(0.25,0.8):.2f}"/>')
    # hills / ground
    f.add('<path d="M0 206 C 40 198, 70 204, 105 200 C 140 196, 170 203, 210 198 L210 297 L0 297 Z" fill="#0b1a30"/>')
    f.add('<path d="M0 214 C 50 209, 90 216, 130 212 C 165 208, 190 213, 210 211 L210 297 L0 297 Z" fill="#081426"/>')
    # trajectory: pad -> apogee -> the rocket's tail
    f.add('<path d="M44 205 C 46 150, 74 104, 106 98 C 136 93, 150 118, 151 150" '
          'fill="none" stroke="url(#traj)" stroke-width="0.9" stroke-dasharray="2.4 1.8"/>')
    f.add('<circle cx="106" cy="98" r="1.6" fill="#93c5fd"/>')
    f.text(106, 93.6, "APOGEUM", 3.2, 700, "#93c5fd", "middle", ls=0.5)
    f.add('<circle cx="150.2" cy="136" r="1.6" fill="#fdba74"/>')
    f.text(145.5, 137.1, "ZÁŽEH", 3.2, 700, "#fdba74", "end", ls=0.5)
    # pad (NADIR) + launch rail
    f.add('<rect x="36" y="204.5" width="16" height="2.6" rx="0.6" fill="#ea580c"/>'
          '<rect x="43.4" y="176" width="1.2" height="28.5" fill="#64748b"/>')
    f.text(44, 213, "NADIR", 3.2, 800, "#fdba74", "middle", ls=0.6)
    # the rocket, landing on its legs with the landing motor burning
    f.add('<ellipse cx="151" cy="206" rx="22" ry="4.2" fill="url(#glow)"/>')
    rocket(f, 151, 196, 0.72, True, flame=9, legs=True)
    f.text(165, 208, "DOSEDNUTÍ", 3.2, 700, "#6ee7b7", "start", ls=0.5)
    f.save()


# ================================================================ 1 ARCHITECTURE
def arch():
    f = Fig("arch", 182, 112)
    # column labels
    for x, s in ((27, "ZEMĚ"), (97, "RAKETA · ARIADNA V2"), (161, "STARTOVIŠTĚ")):
        f.text(x, 4, s, 3.0, 800, MUT, "middle", ls=0.5)
    # ground station + laptop
    f.card(2, 8, 50, 38, GS, GS_S, "POZEMNÍ STANICE")
    f.lines(5, 20, [("Pico 2 W · LoRa Ra-02", 650), "OLED displej, 3 tlačítka", "BC 1,5 s = ABORT",
                    "BL 3 s = Zenith ↔ Ariadna"], 3.0)
    f.card(2, 62, 50, 32, INK2, "#f1f5f9", "NOTEBOOK")
    f.lines(5, 74, [("ground_station.py", 650), "LET · START · DIAGNOSTIKA", "GO/NO-GO, odpočet, ABORT"], 3.0)
    f.arrow("M27 46.4 V61.4", GS, 0.6, head=True, tail=True)
    f.pill(27, 54, "USB", GS)
    # rocket container
    f.rect(62, 8, 70, 102, "#f8faff", ARI, 3, 0.6, dash="2 1.2")
    boxes = [(12, "POSITION", "XIAO RP2350", ["„kde jsem?“ · 240 Hz", "IMU · barometr · magnetometr", "GPS · UWB tag · lidar"]),
             (46, "MASTER", "Pico 2 W", ["„co dělá mise?“", "ARM, serva (PCA9685)", "flash log · LoRa · USB"]),
             (80, "NAVIGATION", "XIAO RP2350", ["„kdy a kam?“ · 200 Hz", "navedení · TVC · klapka", "3× pyro · I²C k rampě"])]
    for y, t, chip, rows in boxes:
        f.card(66, y, 62, 26, ARI, "#fff", t, chip)
        f.lines(69, y + 12.5, [(rows[0], 700, ARI)] + rows[1:], 3.0)
    f.arrow("M97 38.4 V45.6", ARI, 0.6)
    f.arrow("M97 72.4 V79.6", ARI, 0.6, head=True, tail=True)
    f.text(99.5, 43.2, "UART 921 600 Bd", 2.5, 600, MUT)
    f.text(99.5, 77.2, "240 Hz ↓  ↑ 200 Hz", 2.5, 600, MUT)
    # LoRa link
    f.arrow("M52.4 26 C 58 26, 58 58, 65.6 58", GS, 0.7, head=True, tail=True)
    f.pill(57, 52, "LoRa", GS, 2.7, solid=True)
    # UWB anchors
    f.card(142, 8, 38, 40, UWB, UWB_S, "UWB KOTVY ×4")
    for (ax, ay) in ((150, 22), (172, 22), (150, 40), (172, 40)):
        f.add(f'<circle cx="{ax}" cy="{ay}" r="2" fill="{UWB}"/>')
    f.add('<rect x="158" y="28" width="6" height="6" rx="1" fill="#ea580c"/>')
    f.text(161, 46, "čtverec 40 × 40 m", 2.6, 600, UWB, "middle")
    f.arrow("M141.6 25 H128.4", UWB, 0.6, dash="1.6 1")
    f.text(137, 30, "UWB", 2.6, 800, UWB, "middle")
    # NADIR
    f.card(142, 62, 38, 46, NAD, NAD_S, "NADIR · RAMPA")
    f.lines(145, 75, [("Pico 2 · Rampa PCB1", 650), "klíč J4 · tlačítko SW1", "baterie · kontinuita",
                      ("zapálí hlavní", 700, NAD), ("motor v T-0", 700, NAD)], 3.0)
    f.arrow("M128.4 92 H141.6", NAD, 0.7, head=True, tail=True)
    f.text(137, 88.5, "I²C", 2.6, 800, NAD, "middle")
    f.text(137, 97.5, "0x2B", 2.6, 800, NAD, "middle")
    f.save()


# ================================================================ 2 FLIGHT PROFILE
FLIGHT_EVENTS = [(16.5, 68.5, "1"), (60, 18.6, "2"), (118.5, 48.3, "3"), (124, 51.8, "4"), (147.2, 63.6, "5"),
                 (158.5, 68.5, "6")]


def flight():
    f = Fig("flight", 182, 80)
    flame_defs(f)
    x0, x1, y0, yg = 12, 178, 7, 69
    bands = [(x0, 40, "VZLET", NAD_S, NAD), (40, 78, "APOGEUM", "#eef2f7", INK2), (78, 124, "VOLNÝ PÁD · BRZDA", UWB_S, UWB),
             (124, 162, "PŘISTÁVACÍ ZÁŽEH", OK_S, OK)]
    for a, b, lab, fill, col in bands:
        f.rect(a, y0, b - a, yg - y0, fill, "none", 0, 0)
        f.text((a + b) / 2, y0 + 4.6, lab, 2.9, 800, col, "middle", ls=0.3)
    f.add(f'<path d="M{x0} {yg} H{x1}" stroke="{INK2}" stroke-width="0.6"/>')
    f.arrow(f"M{x0} {yg} V{y0 - 1}", INK2, 0.5)
    f.arrow(f"M{x0} {yg} H{x1 + 2}", INK2, 0.5)
    f.text(x0 + 2, y0 + 1.6 - 3.6, "výška", 2.8, 600, MUT)
    f.text(x1, yg + 5.2, "čas", 2.8, 600, MUT, "end")
    curve = "M16.5 68.5 C 24 44, 38 20, 60 18.6 C 78 17.6, 90 27, 104 38 C 114 45.5, 120 49.6, 124 51.8 C 134 57.2, 142 61, 148 64 C 152 66, 155 67.6, 158.5 68.5"
    f.add(f'<path d="{curve}" fill="none" stroke="{ARI}" stroke-width="1.1" stroke-linecap="round"/>')
    # rockets along the path
    rocket(f, 36, 50, 0.19, nose_down=False)
    rocket(f, 108, 30, 0.19, nose_down=True)
    rocket(f, 141, 50, 0.19, nose_down=True, flame=10)
    for (x, y, n) in FLIGHT_EVENTS:
        f.badge(x, y, n, {"1": NAD, "2": UWB, "3": WARN, "4": BAD, "5": OK, "6": OK}[n], 2.7)
    # band of ignition altitudes annotation
    f.add(f'<path d="M124 54.5 V75.5" stroke="{BAD}" stroke-width="0.35" stroke-dasharray="1 0.8"/>')
    f.text(124, 77.6, "výška zážehu ~50 m", 2.6, 700, BAD, "middle")
    f.text(60, 77.6, "apogeum 80–190 m", 2.6, 700, UWB, "middle")
    f.add(f'<path d="M60 21.5 V75.5" stroke="{UWB}" stroke-width="0.35" stroke-dasharray="1 0.8"/>')
    f.save()


# ================================================================ 3 SITE
def site():
    f = Fig("site", 100, 100)
    f.rect(0, 0, 100, 100, "#f3f8ee", "none", 2.5, 0)
    grid = "".join(f"M0 {v}H100M{v} 0V100" for v in range(10, 100, 10))
    f.add(f'<path d="{grid}" stroke="#d9e6cf" stroke-width="0.25"/>')
    f.add(f'<circle cx="50" cy="50" r="13" fill="{OK_S}" stroke="{OK}" stroke-width="0.45" stroke-dasharray="1.6 1.1"/>')
    f.text(50, 67.6, "přistání ~10 m", 3.2, 700, OK, "middle")
    f.rect(25, 25, 50, 50, "none", UWB, 0, 0.45, dash="2 1.3")
    for (x, y, n) in ((25, 75, 1), (75, 75, 2), (75, 25, 3), (25, 25, 4)):
        f.badge(x, y, n, UWB, 3.2)
    f.text(25, 84, "(−20, −20)", 3.0, 600, UWB, "middle")
    f.text(75, 84, "(+20, −20)", 3.0, 600, UWB, "middle")
    f.text(75, 18.6, "(+20, +20)", 3.0, 600, UWB, "middle")
    f.text(25, 18.6, "(−20, +20)", 3.0, 600, UWB, "middle")
    f.rect(46.5, 46.5, 7, 7, NAD, "#fff", 1.2, 0.5)
    f.pill(50, 58.5, "NADIR (0, 0)", NAD, 3.0, solid=True)
    f.arrow("M56.5 50 H66", INK2, 0.5)
    f.text(67, 51.1, "E", 3.2, 800, INK2)
    f.arrow("M50 46 V36", INK2, 0.5)
    f.text(51.5, 36.5, "N", 3.2, 800, INK2)
    # compass
    f.add('<g transform="translate(90 10)"><circle r="5.6" fill="#fff" stroke="#334155" stroke-width="0.35"/>'
          '<path d="M0 -4.4 L1.6 0 L-1.6 0Z" fill="#dc2626"/><path d="M0 4.4 L1.6 0 L-1.6 0Z" fill="#94a3b8"/></g>')
    f.text(90, 2.8, "S", 3.0, 800, INK, "middle")
    # station
    f.add(f'<path d="M50 50 L12 92" stroke="{GS}" stroke-width="0.4" stroke-dasharray="1.2 1"/>')
    f.rect(3, 90, 13, 7, GS, "#fff", 1.4, 0.4)
    f.text(18, 95.1, "stanice za bezpečnou čarou", 3.0, 700, GS)
    f.save()


# ================================================================ 4 COUNTDOWN
def countdown():
    f = Fig("countdown", 182, 96)
    lanes = [(20, "STANICE", GS), (46, "RAKETA", ARI), (72, "NADIR", NAD)]
    cols = [(30, 58, "1", "PŘÍPRAVA"), (60, 100, "2", "ODPOČET T-N s"), (102, 128, "3", "T-1 s"), (130, 152, "4", "T-0,1 s"),
            (154, 180, "5", "T-0")]
    for a, b, n, lab in cols:
        f.rect(a, 6, b - a, 80, SOFT, "none", 1.6, 0)
        f.badge(a + 4.2, 10.5, n, INK2, 2.6)
        f.text(a + 8, 11.6, lab, 2.9, 800, INK2)
    for y, lab, col in lanes:
        f.add(f'<path d="M28 {y} H180" stroke="{col}" stroke-width="0.9" stroke-linecap="round"/>')
        f.rect(2, y - 4, 24, 8, col, col, 1.6, 0)
        f.text(14, y + 1.1, lab, 3.0, 800, "#fff", "middle")
    # 1 prepare
    f.arrow("M44 21 V44.6", GS, 0.6)
    f.pill(44, 32, "PREPARE + kanál", GS, 2.6)
    f.arrow("M44 47 V70.6", ARI, 0.6)
    f.pill(44, 59, "PREPARE 20 Hz", ARI, 2.6)
    f.pill(44, 79.5, "READY", OK, 2.7, solid=True)
    # 2 countdown
    f.arrow("M71 21 V44.6", GS, 0.7)
    f.pill(71, 29, "COUNTDOWN N s", GS, 2.6)
    f.pill(71, 36.5, "jen ARMED", BAD, 2.4)
    f.arrow("M93 44.6 V21.4", ARI, 0.5, dash="1.4 0.9")
    f.pill(93, 33, "ACK", ARI, 2.4)
    for x in (66, 74, 82, 90):
        f.arrow(f"M{x} 47 V70.6", ARI, 0.45)
    f.pill(78, 59, "t_rem / 50 ms", ARI, 2.6)
    f.pill(80, 79.5, "T-0 zamčen", NAD, 2.6)
    # 3 final window
    f.arrow("M108 21 V44.6", BAD, 0.7, dash="1.6 1")
    f.pill(115, 31, "ABORT?", BAD, 2.8, solid=True)
    f.pill(115, 38, "poslední okno", BAD, 2.4)
    # 4 commit
    f.arrow("M136 47 V70.6", NAD, 0.8)
    f.pill(141, 59, "COMMIT", NAD, 2.8, solid=True)
    f.pill(141, 79.5, "odpojí I²C", NAD, 2.4)
    # 5 fire
    f.add('<circle cx="160" cy="72" r="3" fill="#ea580c"/><circle cx="160" cy="72" r="5.2" fill="#ea580c" opacity="0.18"/>')
    f.text(167, 80.6, "ZÁŽEH", 3.2, 800, NAD, "middle")
    f.arrow("M160 68.6 V49.4", ARI, 0.5, dash="1.2 0.9")
    f.pill(160, 58, "start", ARI, 2.6)
    f.text(104, 92.5, "Od T-0,1 s už rampu ze země nic nezastaví – jen SW1 nebo klíč J4.", 2.7, 600, BAD, "middle")
    f.save()


# ================================================================ 5 FUSION
def fusion():
    f = Fig("fusion", 182, 76)
    sens = [("IMU 2 kHz", "gyro + akcelerometr", ARI), ("Barometr 50 Hz", "výška (σ 25 m v hoření)", ARI),
            ("GPS 10 Hz", "E, N (zpoždění 50 ms)", ARI), ("UWB 25 Hz", "0–4 kotvy, E, N (+U)", UWB),
            ("Lidar 50 Hz", "U po vyklopení nohou", OK), ("ZUPT", "jen na rampě", MUT)]
    for i, (a, b, col) in enumerate(sens):
        y = 4 + i * 12
        f.rect(2, y, 44, 10, "#fff", col, 1.8, 0.45)
        f.add(f'<rect x="2" y="{y}" width="2.2" height="10" rx="1" fill="{col}"/>')
        f.text(6.5, y + 4.4, a, 3.0, 750)
        f.text(6.5, y + 8.2, b, 2.6, 500, MUT)
    # bus
    f.add(f'<path d="M52 21 V68" stroke="{INK2}" stroke-width="0.6"/>')
    for i in range(1, 6):
        y = 4 + i * 12 + 5
        f.add(f'<path d="M46 {y} H52" stroke="{INK2}" stroke-width="0.5"/>')
    # attitude block
    f.card(60, 2, 50, 24, ARI, ARI_S, "ORIENTACE · INSLIB")
    f.lines(63, 14, ["15stavový ES-Kalman", "→ matice R (tělo → rampa)"], 2.9)
    f.arrow("M46.4 9 H59.6", ARI, 0.6)
    # kalman block
    f.card(60, 34, 50, 38, ARI, "#fff", "3 × KALMAN · E N U")
    f.lines(63, 46, [("stav: poloha · rychlost · bias", 600), "predikce 240 Hz ze zrychlení", "a = R·a_tělo − g",
                     "korekce ze senzorů vlevo", "lidar má „autoritu“"], 2.85)
    f.arrow("M85 26.4 V33.6", ARI, 0.6)
    f.arrow("M52 52 H59.6", INK2, 0.6)
    # output
    f.rect(122, 24, 58, 32, INK, INK, 2.4, 0)
    f.text(126, 32, "nav_state", 3.8, 800, "#fff")
    f.text(176, 32, "240 Hz · 88 B", 2.6, 600, "#93c5fd", "end")
    f.lines(126, 38.5, ["poloha, rychlost, zrychlení (E/N/U)", "kvaternion + osa tahu u", "ω přímo z gyra", "→ Master → Navigation"],
            2.75, 500, "#dbe4f0")
    f.arrow("M110.4 52 C 116 52, 116 44, 121.6 44", INK2, 0.6)
    f.arrow("M110.4 14 C 118 14, 118 30, 121.6 30", ARI, 0.6)
    f.save()


# ================================================================ 6 IGNITION BAND
def band():
    f = Fig("band", 100, 78)
    f.arrow("M12 66 H96", INK2, 0.5)
    f.arrow("M12 66 V4", INK2, 0.5)
    f.text(95, 72, "pádová rychlost |vz|", 3.2, 600, MUT, "end")
    f.text(14, 6.5, "výška h", 3.2, 600, MUT)
    f.add(f'<path d="M14 62 C 34 56, 56 42, 90 18 L 90 7 C 62 24, 40 37, 14 46 Z" fill="{OK_S}" stroke="{OK}" stroke-width="0.5"/>')
    f.text(75, 20.5, "PÁSMO", 4.2, 800, OK, "middle")
    f.text(75, 25, "kdy jde přistát", 2.8, 600, OK, "middle")
    f.text(82, 33.5, "h_min", 3.0, 700, OK)
    f.text(20, 39.5, "h_max", 3.0, 700, OK)
    f.add(f'<path d="M16 8 C 30 13, 46 27, 62 40 C 68 45, 72 49, 76 53" fill="none" stroke="{ARI}" stroke-width="0.9" stroke-dasharray="2 1.2"/>')
    f.pill(42, 14.5, "pád s měřeným odporem", ARI, 2.7)
    f.add(f'<circle cx="62.5" cy="40.4" r="2.3" fill="{BAD}" stroke="#fff" stroke-width="0.6"/>')
    f.add(f'<path d="M50 47.6 L61 41.6" stroke="{BAD}" stroke-width="0.4"/>')
    f.pill(42, 50.5, "zážeh h_min + rezerva", BAD, 2.7, solid=True)
    f.text(14, 75.5, "rezerva = |vz|·0,4 s + g·0,4²/2", 2.8, 600, MUT)
    f.save()


# ================================================================ 7 TVC CHAIN
def tvc():
    f = Fig("tvc", 182, 36)
    steps = [("Chyba náklonu", "rotační vektor", "roll oddělen"), ("Úhel→rychlost", "k = ωn / 2ζ", "+ integrátor"),
             ("Moment", "I·2ζωn·(…)", "+ aero dopředně"), ("Dyn. inverze", "s = b×τ/(T·L)", "zisk 12–120 N"),
             ("Předfiltr", "ωf = 2·√(TL/K)", "max 150 rad/s"), ("Serva TVC", "±10°, 2:1", "krok 0,15°")]
    w, gap = 27.3, 3.2
    for i, (a, b, c) in enumerate(steps):
        x = 2 + i * (w + gap)
        f.card(x, 8, w, 24, ARI, "#fff", a, tsize=2.75)
        f.text(x + w / 2, 21, b, 2.9, 700, INK, "middle")
        f.text(x + w / 2, 27, c, 2.7, 500, MUT, "middle")
        if i:
            f.arrow(f"M{x - gap + 0.3} 20 H{x - 0.3}", ARI, 0.6)
    f.text(2, 4.5, "Smyčka náklonu 200 Hz · ωn = 8,2 rad/s · ζ = 1,04 · škálováno tahem · rychlosti vždy z gyra", 2.8, 700, ARI)
    f.save()


# ================================================================ 8 PYRO CHAINS
def gate(f, x, y, h, col):
    f.add(f'<path d="M{x} {y} H{x+7} A {h/2} {h/2} 0 0 1 {x+7} {y+h} H{x} Z" fill="{col}"/>')
    f.text(x + 7.5, y + h / 2 + 1.3, "AND", 3.6, 800, "#fff", "middle")


def pyro():
    f = Fig("pyro", 182, 112)
    def chain(y0, title, col, fill, conds, out_title, out_rows):
        f.text(2, y0, title, 3.6, 800, col)
        n = len(conds)
        for i, c in enumerate(conds):
            y = y0 + 4 + i * 7.4
            f.rect(2, y, 70, 6, fill, col, 1.5, 0.35)
            f.add(f'<circle cx="5.4" cy="{y+3}" r="1.25" fill="{col}"/>')
            f.text(8.6, y + 4.2, c, 2.95, 600)
            f.add(f'<path d="M72 {y+3} H84" stroke="{col}" stroke-width="0.45"/>')
        top, bot = y0 + 7, y0 + 4 + (n - 1) * 7.4 + 3
        f.add(f'<path d="M84 {top} V{bot}" stroke="{col}" stroke-width="0.45"/>')
        mid = (top + bot) / 2
        f.add(f'<path d="M84 {mid} H88" stroke="{col}" stroke-width="0.45"/>')
        gate(f, 88, mid - 8, 16, col)
        f.arrow(f"M103.4 {mid} H113.6", col, 0.7)
        f.rect(114, mid - 10, 66, 20, INK, INK, 2.2, 0)
        f.text(118, mid - 3.5, out_title, 3.3, 800, "#fff")
        f.lines(118, mid + 1.8, out_rows, 2.7, 500, "#dbe4f0")
    chain(4, "Raketa – PYRO 1 / 2 (Navigation MCU)", ARI, ARI_S,
          ["Master je slyšet (< 0,5 s)", "Master hlásí ARMED (RBF venku)", "není TEST ani ABORT", "není HIL (PYRO_INHIBIT)",
           "sekvencer žádá (pád / hoření)"],
          "pyro_write()", ["D3 / D8 → MOSFET (D9 rezerva)", "kontrola znovu každý takt"])
    chain(54, "NADIR – zážeh hlavního motoru v T-0", NAD, NAD_S,
          ["stav COMMITTED (od T-0,1 s)", "raketa GO + ARMED při COMMIT", "klíč J4 sepnutý", "SW1 nestisknuto",
           "baterie ≥ 6,6 V", "kontinuita zvoleného kanálu", "čas ≥ T-0"],
          "PYRO_ARM + FIRE", ["GP19 high-side + GP16/17/18", "fyzicky: klíč J4 a pojistka F2"])
    f.save()


# ================================================================ 9 TDMA
def tdma():
    f = Fig("tdma", 182, 62)
    f.text(2, 5, "Jeden 10s cyklus rakety na zemi", 3.4, 800, INK)
    x0, x1, y = 6, 176, 16
    f.rect(x0, y - 3.5, x1 - x0, 7, ARI_S, ARI, 1.5, 0.35)
    f.text((x0 + 150) / 2, y + 1.1, "telemetrie 10 Hz · 50 B · každý paket 48,8 ms", 2.9, 700, ARI, "middle")
    for i in range(10):
        x = x0 + 4 + i * 15.6
        f.add(f'<rect x="{x-0.7}" y="{y-6.5}" width="1.4" height="2.6" rx="0.4" fill="{GS}"/>')
    f.text(x0 + 6, y - 4.4, "sync 1 Hz", 2.5, 700, GS)
    f.rect(158, y - 5, 18, 10, BAD_S, BAD, 1.5, 0.5)
    f.text(167, y + 1.2, "RX", 3.2, 800, BAD, "middle")
    # zoom
    zx0, zx1, zy = 20, 170, 42
    scale = (zx1 - zx0) / 370.0   # -70 ms .. +300 ms
    X = lambda ms: zx0 + (ms + 70) * scale
    f.add(f'<path d="M158 {y+5} L{X(-70):.1f} {zy-6} M176 {y+5} L{X(300):.1f} {zy-6}" stroke="{BAD}" stroke-width="0.3" stroke-dasharray="1 0.8"/>')
    f.rect(X(-70), zy - 6, X(0) - X(-70), 12, "#fef3c7", WARN, 1.2, 0.35)
    f.text((X(-70) + X(0)) / 2, zy + 1, "ochrana", 2.7, 700, WARN, "middle")
    f.rect(X(0), zy - 6, X(300) - X(0), 12, BAD_S, BAD, 1.2, 0.45)
    f.text(X(150), zy - 8.2, "RX okno rakety 300 ms", 3.0, 800, BAD, "middle")
    for ms, lab, col in ((55, "1. kopie +55 ms", GS), (165, "2. kopie +165 ms", GS)):
        f.rect(X(ms), zy - 3, 26 * scale * 0 + X(ms + 25) - X(ms), 6, col, col, 0.8, 0)
        f.text(X(ms) + 0.5, zy + 9.4, lab, 2.7, 700, col)
    f.text(X(300) + 2, zy + 1, "→ ACK v sync", 2.8, 700, GS)
    f.text(2, 59, "ABORT a COUNTDOWN jdou ze stanice dvakrát. V odpočtu má raketa navíc povinné okno T-1,15 … T-0,85 s.", 2.7, 600, MUT)
    f.save()


# ================================================================ 10 TROUBLESHOOT FLOW
def flow():
    f = Fig("flow", 182, 60)
    qs = ["Chodí telemetrie?", "Chyba = 0?", "ARM = ANO?", "Rampa READY?", "PŘÍPRAVA OK?"]
    fixes = [["rádio: režim", "ARIADNA, anténa"], ["kód → tab.", "19.1"], ["RBF, navigace,", "kap. 7"], ["chyby rampy", "→ 19.4"],
             ["kód rc", "→ 19.3"]]
    w, gap = 29, 6.2
    for i, q in enumerate(qs):
        x = 2 + i * (w + gap)
        f.rect(x, 6, w, 12, "#fff", "#7c3aed", 6, 0.55)
        f.text(x + w / 2, 13.2, q, 3.0, 750, INK, "middle")
        if i:
            f.arrow(f"M{x - gap + 0.3} 12 H{x - 0.3}", OK, 0.6)
            f.text(x - gap / 2, 10.2, "ano", 2.4, 700, OK, "middle")
        f.arrow(f"M{x + w/2} 18.4 V29.6", BAD, 0.6)
        f.text(x + w / 2 + 1.5, 25, "ne", 2.4, 700, BAD)
        f.rect(x, 30, w, 12, BAD_S, BAD, 2, 0.4)
        f.lines(x + w / 2, 35, fixes[i], 2.7, 600, INK, 1.32, "middle")
    f.rect(140, 47, 40, 10, OK, OK, 5, 0)
    f.text(160, 53.3, "GO ✓  start", 3.4, 800, "#fff", "middle")
    f.arrow("M172.2 12 H178 V46.6", OK, 0.6)
    f.text(176.2, 10.2, "ano", 2.4, 700, OK, "middle")
    f.text(2, 55, "Začni vlevo; první „ne“ je tvoje závada.", 2.9, 700, "#7c3aed")
    f.save()


if __name__ == "__main__":
    for fn in (cover, arch, flight, site, countdown, fusion, band, tvc, pyro, tdma, flow):
        fn()
    print("figures written to", OUT)
