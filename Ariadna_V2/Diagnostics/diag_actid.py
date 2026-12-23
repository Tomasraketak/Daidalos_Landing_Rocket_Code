"""
"Kinematika TVC" tab of the diagnostic console: actuator identification on
camera (the Master's ACTID mode, Master_MCU.ino section 3c).

The owner sticks quadrant targets on the TVC gimbal / the clamp, starts the
camera at 100 fps with the Master's RGB LED in the frame, and presses Start
here. The Master drives ONE axis through a fixed program (steps up to the
full range, ramps, sine dwells, a random telegraph) and shows what it is
doing on the LED:

    off      sync gaps, header gaps            white    sync flashes (start + end)
    blue     command at the centre             magenta  group header (n flashes = group n)
    green    command on the + side             red      command on the - side
    yellow   ramping toward +                  cyan     ramping toward -

Every command change is an LED colour change in the same 5 ms tick, and the
Master prints it with its micros() time. This tab writes those lines to a
.actid log (one per run). The video analyser (a separate program) fits the
camera clock to the Master clock from the LED edges and measures how the
mechanism really moved against the exact command.

The program itself lives in common/ariadna_actid.h. build_plan() below is
its Python mirror (test/check_actid.py keeps the two identical), so the
analyser can rebuild the nominal command even where a USB line was lost.

Log format (text, one line per Master line):
    # daidalos ACTID log 1
    # host_start <ISO time>
    # gui_params {"srv.tvc_x_trim_us": ..., ...}      (what the GUI knows)
    <host_monotonic_s> <Master line>
Master lines (Master_MCU.ino section 3c):
    KH {json}                                        axis, pulse mapping, program
    KS seq t_nom_us t_us idx group type u0 u1 f_hz dur_ms
    KE seq t_led_us t_cmd_us led u us phys
    KD seq t_us reason
    OK ACTID ... / ERR ACTID ...
"""
from __future__ import annotations

import datetime as _dt
import json
import math
import os
import time

# ============================================================================
#  the program - a mirror of common/ariadna_actid.h
# ============================================================================
LED_NAMES = ["off", "white", "blue", "green", "red", "yellow", "cyan", "magenta"]
LED_RGB = {"off": "#202020", "white": "#ffffff", "blue": "#0000ff", "green": "#00ff00",
           "red": "#ff0000", "yellow": "#ffff00", "cyan": "#00ffff", "magenta": "#ff00ff"}
LED_MEANING = {
    "off": "pauza / synchronizace",
    "white": "synchronizační záblesky",
    "blue": "příkaz ve středu",
    "green": "příkaz na straně +",
    "red": "příkaz na straně −",
    "yellow": "rampa směrem +",
    "cyan": "rampa směrem −",
    "magenta": "hlavička skupiny (n záblesků = skupina n)",
}
GROUP_NAMES = {0: "synchronizace / pauza", 1: "skoky", 2: "rampy", 3: "sinus malý",
               4: "sinus velký", 5: "náhodný telegraf (PRBS)"}
MASK_ALL = 0x1F

STEP_A = [0.05, 0.1, 0.2, 0.4, 0.6, 0.8, 1.0]
REV_A = [0.2, 0.4, 0.6, 0.8, 1.0]
RATES = [1.0, 2.0, 4.0, 10.0, 20.0, 40.0, 100.0]
SINE_F = [0.5, 1.0, 2.0, 3.0, 5.0, 7.0, 10.0, 14.0, 20.0]
SINE_A_S, SINE_A_L = 0.2, 0.8
PRBS_A, PRBS_MS = 0.5, 20000
PRBS_HOLD = [20, 40, 80, 160, 320]
PRBS_SEED = 0x2545F491


def _seg(typ: str, led: str, group: int, u0: float, u1: float, f: float, ms: int) -> dict:
    return {"type": typ, "led": led, "group": group, "u0": u0, "u1": u1, "f_hz": f, "dur_ms": int(ms)}


def build_plan(mask: int = MASK_ALL, hold_ms: int = 1000) -> list[dict]:
    """The segment list of ariadna_actid.h aid_plan_build(); [] on a bad argument."""
    mask &= MASK_ALL
    if not mask or hold_ms < 200 or hold_ms > 5000:
        return []
    p: list[dict] = []

    def hold(g, u, led, ms):
        p.append(_seg("hold", led, g, u, u, 0.0, ms))

    def sync():
        hold(0, 0.0, "off", 1000)
        for _ in range(5):
            hold(0, 0.0, "white", 100)
            hold(0, 0.0, "off", 100)
        hold(0, 0.0, "off", 900)

    def header(g):
        hold(0, 0.0, "off", 300)
        for _ in range(g):
            hold(0, 0.0, "magenta", 150)
            hold(0, 0.0, "off", 150)
        hold(0, 0.0, "blue", 700)

    sync()
    if mask & 1:
        header(1)
        for a in STEP_A:
            hold(1, a, "green", hold_ms)
            hold(1, 0.0, "blue", hold_ms)
            hold(1, -a, "red", hold_ms)
            hold(1, 0.0, "blue", hold_ms)
        for a in REV_A:
            hold(1, -a, "red", hold_ms)
            hold(1, a, "green", hold_ms)
            hold(1, -a, "red", hold_ms)
            hold(1, 0.0, "blue", hold_ms)
    if mask & 2:
        header(2)
        for r in RATES:
            t1 = int(1000.0 / r + 0.5)
            p.append(_seg("ramp", "cyan", 2, 0.0, -1.0, 0.0, t1))
            hold(2, -1.0, "red", 500)
            p.append(_seg("ramp", "yellow", 2, -1.0, 1.0, 0.0, 2 * t1))
            hold(2, 1.0, "green", 500)
            p.append(_seg("ramp", "cyan", 2, 1.0, 0.0, 0.0, t1))
            hold(2, 0.0, "blue", 500)
    for g in (3, 4):
        if not mask & (1 << (g - 1)):
            continue
        header(g)
        a = SINE_A_S if g == 3 else SINE_A_L
        for f in SINE_F:
            cyc = max(3, math.ceil(3.0 * f - 1e-3))
            p.append(_seg("sine", "green", g, 0.0, a, f, int(cyc * 1000.0 / f + 0.5)))
            hold(g, 0.0, "blue", 700)
    if mask & 16:
        header(5)
        s, t, sign = PRBS_SEED, 0, 1.0
        while t < PRBS_MS:
            s ^= (s << 13) & 0xFFFFFFFF
            s ^= s >> 17
            s ^= (s << 5) & 0xFFFFFFFF
            ms = PRBS_HOLD[s % 5]
            hold(5, sign * PRBS_A, "green" if sign > 0 else "red", ms)
            sign = -sign
            t += ms
        hold(5, 0.0, "blue", 1000)
    sync()
    return p


def seg_u(s: dict, t: float) -> float:
    """Command of segment s, t seconds after its nominal start."""
    d = s["dur_ms"] * 1e-3
    t = min(max(t, 0.0), d)
    if s["type"] == "ramp":
        return s["u0"] + (s["u1"] - s["u0"]) * (t / d if d > 0 else 1.0)
    if s["type"] == "sine":
        return s["u0"] + s["u1"] * math.sin(2.0 * math.pi * s["f_hz"] * t)
    return s["u1"]


def seg_led(s: dict, t: float) -> str:
    if s["type"] != "sine":
        return s["led"]
    return "red" if int(2.0 * s["f_hz"] * max(t, 0.0)) & 1 else "green"


def plan_duration_ms(plan: list[dict]) -> int:
    return sum(s["dur_ms"] for s in plan)


# ============================================================================
#  a simulated run, for --demo (emits what Master_MCU.ino section 3c emits)
# ============================================================================
class ActidSim:
    def __init__(self, axis: str, mask: int, hold_ms: int, amax: float):
        self.plan = build_plan(mask, hold_ms)
        self.axis = axis
        self.t0 = time.monotonic()
        self.t0_us = int(self.t0 * 1e6) & 0xFFFFFFFF
        self.i = 0
        self.seg_t0 = self.t0
        self.led: str | None = None
        self.seq = 0
        self.active = bool(self.plan)
        if axis == "C":
            self.phys0, self.phys_u, self.us0, self.us_u, self.unit = 0.55, 0.45, 1525.0, 375.0, "k"
        else:
            self.phys0, self.phys_u, self.us0, self.us_u, self.unit = 0.0, amax, 1500.0, amax * 20.0, "deg_nozzle"
        self.mask, self.hold_ms = mask, hold_ms

    def header(self) -> str:
        sv = {"X": 0, "Y": 1, "C": 2}[self.axis]
        d = {"axis": self.axis, "sv": sv, "ch": 5 + sv, "unit": self.unit, "phys0": self.phys0,
             "phys_per_u": self.phys_u, "us0": self.us0, "us_per_u": self.us_u, "us_lo": 900,
             "us_hi": 2100, "tvc_ratio": 1.8687, "us_per_deg": 10.0, "pwm_hz": 339.0, "tick_us": 5000,
             "mask": self.mask, "hold_ms": self.hold_ms, "nseg": len(self.plan),
             "total_ms": plan_duration_ms(self.plan), "fw": 341, "t0_us": self.t0_us}
        return "KH " + json.dumps(d, separators=(",", ":"))

    def _us(self, t: float) -> int:
        return int(t * 1e6) & 0xFFFFFFFF

    def lines(self, now: float) -> list[str]:
        out: list[str] = []
        if not self.active:
            return out
        new_seg = self.led is None
        while now - self.seg_t0 >= self.plan[self.i]["dur_ms"] * 1e-3:
            self.seg_t0 += self.plan[self.i]["dur_ms"] * 1e-3
            self.i += 1
            if self.i >= len(self.plan):
                self.active = False
                out.append(f"KD {self.seq} {self._us(now)} done")
                self.seq += 1
                return out
            new_seg = True
        s = self.plan[self.i]
        t = now - self.seg_t0
        u = seg_u(s, t)
        led = seg_led(s, t)
        if new_seg:
            out.append(f"KS {self.seq} {self._us(self.seg_t0)} {self._us(now)} {self.i} {s['group']} "
                       f"{s['type']} {s['u0']:.4f} {s['u1']:.4f} {s['f_hz']:.3f} {s['dur_ms']}")
            self.seq += 1
        if led != self.led:
            self.led = led
            out.append(f"KE {self.seq} {self._us(now)} {self._us(now)} {led} {u:.4f} "
                       f"{self.us0 + u * self.us_u:.1f} {self.phys0 + u * self.phys_u:.4f}")
            self.seq += 1
        return out

    def stop(self, reason: str) -> list[str]:
        if not self.active:
            return []
        self.active = False
        line = f"KD {self.seq} {self._us(time.monotonic())} {reason}"
        self.seq += 1
        return [line]


def parse_k(line: str) -> dict | None:
    """Decode a KH / KS / KE / KD line; None if it is not one."""
    try:
        if line.startswith("KH "):
            d = json.loads(line[3:])
            d["kind"] = "KH"
            return d
        p = line.split()
        if p[0] == "KS" and len(p) >= 11:
            return {"kind": "KS", "seq": int(p[1]), "t_nom_us": int(p[2]), "t_us": int(p[3]),
                    "idx": int(p[4]), "group": int(p[5]), "type": p[6], "u0": float(p[7]),
                    "u1": float(p[8]), "f_hz": float(p[9]), "dur_ms": int(p[10])}
        if p[0] == "KE" and len(p) >= 8:
            return {"kind": "KE", "seq": int(p[1]), "t_led_us": int(p[2]), "t_cmd_us": int(p[3]),
                    "led": p[4], "u": float(p[5]), "us": float(p[6]), "phys": float(p[7])}
        if p[0] == "KD" and len(p) >= 4:
            return {"kind": "KD", "seq": int(p[1]), "t_us": int(p[2]), "reason": p[3]}
    except (ValueError, IndexError):
        return None
    return None


# ============================================================================
#  the tab
# ============================================================================
try:
    from PyQt6 import QtCore, QtWidgets
    from actuator_gui import button, label, Card
except ImportError:                     # the plan above is usable without Qt (tests, analyser)
    QtWidgets = None

if QtWidgets is not None:
    class ActidTab(QtWidgets.QWidget):
        AXES = [("TVC osa X (tělesová osa 1)", "X"), ("TVC osa Y (tělesová osa 2)", "Y"),
                ("Klapka (clamp)", "C")]
        GROUPS = [(1, "Skoky ±A, prodleva", True), (2, "Rampy 7 rychlostí", True),
                  (4, "Sinus malý (A = 0,2)", True), (8, "Sinus velký (A = 0,8)", True),
                  (16, "Náhodný telegraf (PRBS)", True)]

        def __init__(self, win):
            super().__init__()
            self.win = win
            self.running = False
            self.f = None                      # the open log file
            self.path = ""
            self.kh: dict | None = None
            self.plan: list[dict] = []
            self.seg_i = 0
            self.last_seq = -1
            self.lost = 0
            self.n_edges = 0
            self.t_start = 0.0
            self.cur: dict = {}
            self.folder = os.path.join(os.path.expanduser("~"), "Daidalos_ACTID")

            g = QtWidgets.QGridLayout(self)
            g.setContentsMargins(20, 16, 20, 20)
            g.setSpacing(16)
            intro = label(
                "Změří skutečnou rychlost, zrychlení, mrtvý čas a frekvenční odezvu TVC a klapky kamerou. "
                "Na pohyblivé díly nalepte kruhové terče (černobílé kvadranty), kameru 100 fps postavte "
                "tak, aby v záběru byly terče I RGB LED Masteru, spusťte natáčení a pak Start. Master "
                "hýbe vždy jen jednou osou; barva LED říká, co právě dělá, a každá změna příkazu je "
                "změna barvy ve stejném 5 ms taktu. Řádky s časy se ukládají do souboru .actid pro "
                "program, který pak z videa spočítá skutečné chování mechanismu. Jen IDLE, RBF "
                "zastrčený (pyro bezpečné), mimo TEST / HIL / POLARITY.", "muted")
            intro.setWordWrap(True)
            g.addWidget(intro, 0, 0, 1, 2)

            # ------------------------------------------------------ settings
            c = Card("Nastavení", "Osa a program")
            form = QtWidgets.QFormLayout()
            self.axis_box = QtWidgets.QComboBox()
            for name, key in self.AXES:
                self.axis_box.addItem(name, key)
            self.axis_box.currentIndexChanged.connect(self._update_estimate)
            form.addRow("Osa", self.axis_box)
            self.grp_checks: list[tuple[int, QtWidgets.QCheckBox]] = []
            gw = QtWidgets.QWidget()
            gl = QtWidgets.QVBoxLayout(gw)
            gl.setContentsMargins(0, 0, 0, 0)
            for bit, name, on in self.GROUPS:
                cb = QtWidgets.QCheckBox(name)
                cb.setChecked(on)
                cb.toggled.connect(self._update_estimate)
                gl.addWidget(cb)
                self.grp_checks.append((bit, cb))
            form.addRow("Skupiny", gw)
            self.hold_spin = QtWidgets.QSpinBox()
            self.hold_spin.setRange(200, 5000)
            self.hold_spin.setSingleStep(100)
            self.hold_spin.setValue(1000)
            self.hold_spin.setSuffix(" ms")
            self.hold_spin.valueChanged.connect(self._update_estimate)
            form.addRow("Prodleva skoku", self.hold_spin)
            self.amax_spin = QtWidgets.QDoubleSpinBox()
            self.amax_spin.setRange(0.5, 10.0)
            self.amax_spin.setSingleStep(0.5)
            self.amax_spin.setDecimals(2)
            self.amax_spin.setValue(5.0)
            self.amax_spin.setSuffix(" ° trysky")
            self.amax_spin.setToolTip(
                "Plný rozsah TVC (u = ±1) ve stupních TRYSKY. 5° = letový rozsah (±10° serva, "
                "DG_SERVO_MAX_DEG / DG_TVC_RATIO). Víc jen pokud to mechanika dovolí - pulz stejně "
                "omezí srv.tvc_*_min_us / _max_us. U klapky se nepoužije (k = 0,10 … 1,00).")
            form.addRow("Rozsah TVC", self.amax_spin)
            c.lay.addLayout(form)
            row = QtWidgets.QHBoxLayout()
            self.folder_lbl = label(self.folder, "muted")
            self.folder_lbl.setWordWrap(True)
            b = button("Složka…")
            b.clicked.connect(self._pick_folder)
            row.addWidget(b)
            row.addWidget(self.folder_lbl, 1)
            c.lay.addLayout(row)
            self.est_lbl = label("—", "muted")
            c.lay.addWidget(self.est_lbl)
            row = QtWidgets.QHBoxLayout()
            self.start_btn = button("Start", "primary")
            self.start_btn.clicked.connect(self.start)
            row.addWidget(self.start_btn)
            self.stop_btn = button("Stop")
            self.stop_btn.clicked.connect(self.stop)
            self.stop_btn.setEnabled(False)
            row.addWidget(self.stop_btn)
            row.addStretch(1)
            c.lay.addLayout(row)
            g.addWidget(c, 1, 0)

            # ------------------------------------------------------ live
            c = Card("Průběh", "Co právě dělá (= barva LED)")
            row = QtWidgets.QHBoxLayout()
            self.swatch = QtWidgets.QLabel()
            self.swatch.setFixedSize(90, 90)
            self._swatch("off")
            row.addWidget(self.swatch)
            self.led_lbl = label("—")
            self.led_lbl.setWordWrap(True)
            row.addWidget(self.led_lbl, 1)
            c.lay.addLayout(row)
            self.prog = QtWidgets.QProgressBar()
            self.prog.setRange(0, 1000)
            self.prog.setFormat("%p %")
            c.lay.addWidget(self.prog)
            self.seg_lbl = label("Neběží.", "muted")
            self.seg_lbl.setWordWrap(True)
            c.lay.addWidget(self.seg_lbl)
            self.file_lbl = label("", "muted")
            self.file_lbl.setWordWrap(True)
            self.file_lbl.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
            c.lay.addWidget(self.file_lbl)
            g.addWidget(c, 1, 1)

            # ------------------------------------------------------ how to film
            c = Card("Postup", "Natáčení (Sony a6300, 100 fps)")
            t = label(
                "1. Terče: kruh s černobílými kvadranty, střed na ose otáčení NEBO co nejdál od ní "
                "(větší dráha = přesnější úhel). Na každý pohyblivý díl dva terče (nebo terč + pevný "
                "terč na rámu jako reference), na rám aspoň jeden pevný terč.\n"
                "2. Kamera na stativu kolmo na rovinu pohybu osy, kterou měříte. Režim 100p (HFR/"
                "S&Q nebo XAVC S HD 100p), čas závěrky 1/1000 s nebo kratší (ostré terče), ruční "
                "ostření a expozice, vypnutá stabilizace. Hodně světla.\n"
                "3. LED Masteru v záběru, ne přepálená (raději menší expozice: barvy musí být "
                "rozeznatelné). LED a terče pokud možno ve stejné výšce obrazu (rolling shutter).\n"
                "4. Spusťte nahrávání, pak Start. Na začátku a na konci je 5 bílých záblesků - "
                "nahrávejte od prvního po poslední. Jedna osa ≈ 3 min.\n"
                "5. Video + soubor .actid dejte analyzačnímu programu. Pro kalibraci měřítka "
                "si poznamenejte průměr terče a vzdálenost terče od osy otáčení.", "muted")
            t.setWordWrap(True)
            c.lay.addWidget(t)
            g.addWidget(c, 2, 0, 1, 2)
            g.setRowStretch(3, 1)

            self.timer = QtCore.QTimer(self, interval=200, timeout=self._tick)
            self.timer.start()
            self._update_estimate()

        # ------------------------------------------------------------ helpers
        def _mask(self) -> int:
            return sum(bit for bit, cb in self.grp_checks if cb.isChecked())

        def _swatch(self, led: str) -> None:
            self.swatch.setStyleSheet(f"background: {LED_RGB.get(led, '#202020')}; "
                                      "border: 2px solid #555; border-radius: 45px;")

        def _update_estimate(self, *_a) -> None:
            mask = self._mask()
            self.amax_spin.setEnabled(self.axis_box.currentData() != "C")
            plan = build_plan(mask, self.hold_spin.value()) if mask else []
            if not plan:
                self.est_lbl.setText("Vyberte aspoň jednu skupinu.")
                self.start_btn.setEnabled(False)
                return
            self.start_btn.setEnabled(not self.running)
            s = plan_duration_ms(plan) / 1000.0
            self.est_lbl.setText(f"Program: {len(plan)} úseků, {int(s // 60)} min {s % 60:.0f} s.")

        def _pick_folder(self) -> None:
            d = QtWidgets.QFileDialog.getExistingDirectory(self, "Složka pro záznamy ACTID", self.folder)
            if d:
                self.folder = d
                self.folder_lbl.setText(d)

        def _gui_params(self) -> dict:
            out = {}
            for q in getattr(self.win, "params", []):
                k = q.get("key", "")
                if k.startswith(("srv.", "gim.")):
                    out[k] = q.get("val")
            return out

        def _open_log(self, axis: str) -> None:
            os.makedirs(self.folder, exist_ok=True)
            stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
            self.path = os.path.join(self.folder, f"actid_{axis}_{stamp}.actid")
            self.f = open(self.path, "w", encoding="utf-8", newline="\n")
            self.f.write("# daidalos ACTID log 1\n")
            self.f.write(f"# host_start {_dt.datetime.now().isoformat(timespec='milliseconds')}\n")
            self.f.write("# gui_params " + json.dumps(self._gui_params(), separators=(",", ":")) + "\n")
            self.f.flush()

        def _close_log(self, keep: bool = True) -> None:
            if self.f is None:
                return
            self.f.close()
            self.f = None
            if not keep:
                try:
                    os.remove(self.path)
                except OSError:
                    pass
                self.path = ""

        # ------------------------------------------------------------ actions
        def start(self) -> None:
            if not self.win.link.is_open:
                self.seg_lbl.setText("Není připojeno.")
                return
            axis = self.axis_box.currentData()
            mask = self._mask()
            hold = self.hold_spin.value()
            amax = self.amax_spin.value()
            r = QtWidgets.QMessageBox.question(
                self, "ACTID",
                f"Spustit identifikaci osy {axis}?\n\nServo se bude ~{plan_duration_ms(build_plan(mask, hold)) / 60000:.1f} "
                "min samo pohybovat až do plného rozsahu. Ruce pryč od mechanismu, kamera nahrává?",
                QtWidgets.QMessageBox.StandardButton.Yes | QtWidgets.QMessageBox.StandardButton.Cancel)
            if r != QtWidgets.QMessageBox.StandardButton.Yes:
                return
            self._close_log()
            self._open_log(axis)
            self.plan = build_plan(mask, hold)
            self.kh, self.seg_i, self.last_seq, self.lost, self.n_edges = None, 0, -1, 0, 0
            self.t_start = time.monotonic()
            self.running = True
            self.start_btn.setEnabled(False)
            self.stop_btn.setEnabled(True)
            self.file_lbl.setText(f"Záznam: {self.path}")
            self.win._cmd(f"ACTID {axis} {mask} {hold} {amax:.2f}")

        def stop(self) -> None:
            if self.win.link.is_open:
                self.win._cmd("ACTID 0")

        def _finish(self, text: str, keep: bool = True) -> None:
            self.running = False
            self._close_log(keep)
            self.start_btn.setEnabled(bool(self._mask()))
            self.stop_btn.setEnabled(False)
            self.seg_lbl.setText(text)

        # ------------------------------------------------------------ input
        def on_line(self, line: str) -> None:
            if self.f is not None:
                self.f.write(f"{time.monotonic():.6f} {line}\n")
            if line.startswith("ERR ACTID"):
                if self.running:
                    self._finish(f"Odmítnuto: {line[10:]}", keep=False)
                    self.file_lbl.setText("")
                self.win.log(line)
                return
            if line.startswith("OK ACTID"):
                self.win.log(line)
                return
            d = parse_k(line)
            if d is None:
                return
            seq = d.get("seq")
            if seq is not None:
                if self.last_seq >= 0 and seq > self.last_seq + 1:
                    self.lost += seq - self.last_seq - 1
                self.last_seq = seq
            k = d["kind"]
            if k == "KH":
                self.kh = d
                if not self.running:              # started from elsewhere: follow it anyway
                    self.running = True
                    self.t_start = time.monotonic()
                    self.plan = build_plan(int(d.get("mask", MASK_ALL)), int(d.get("hold_ms", 1000)))
            elif k == "KS":
                self.seg_i = d["idx"]
                self.cur = d
            elif k == "KE":
                self.n_edges += 1
                self._swatch(d["led"])
                unit = "°" if (self.kh or {}).get("unit", "") != "k" else " k"
                self.led_lbl.setText(f"<b>{d['led']}</b> - {LED_MEANING.get(d['led'], '')}<br>"
                                     f"u = {d['u']:+.3f}, {d['phys']:+.3f}{unit}, {d['us']:.1f} µs")
            elif k == "KD":
                why = {"done": "hotovo", "user": "zastaveno", "gui": "GUI se odmlčelo",
                       "rbf": "vytažený RBF", "state": "změna stavu", "mode": "jiný režim",
                       "servocheck": "kontrola serv"}.get(d["reason"], d["reason"])
                self._swatch("off")
                lost = f", ztracených řádků {self.lost}" if self.lost else ""
                self._finish(f"Konec ({why}): {self.n_edges} hran LED{lost}.")
                if self.path:
                    self.file_lbl.setText(f"Uloženo: {self.path}")
                self.win.log(f"# ACTID {why}, {self.n_edges} LED edges, log {self.path}")

        def _tick(self) -> None:
            if not self.running:
                return
            if not self.win.link.is_open:
                self._finish("Spojení ztraceno - Master běh zastavil (GUI se odmlčelo).")
                return
            total = plan_duration_ms(self.plan) / 1000.0 if self.plan else 0.0
            el = time.monotonic() - self.t_start
            if total > 0:
                self.prog.setValue(int(1000 * min(1.0, el / total)))
            if self.cur:
                d = self.cur
                grp = GROUP_NAMES.get(d["group"], str(d["group"]))
                extra = f", {d['f_hz']:.1f} Hz" if d["type"] == "sine" else ""
                rem = max(0.0, total - el)
                self.seg_lbl.setText(
                    f"Úsek {d['idx'] + 1}/{len(self.plan)}: {grp}, {d['type']}{extra}, "
                    f"{d['dur_ms']} ms. Zbývá {int(rem // 60)}:{int(rem % 60):02d}. "
                    f"Hran LED {self.n_edges}" + (f", ztraceno řádků {self.lost}" if self.lost else ""))
