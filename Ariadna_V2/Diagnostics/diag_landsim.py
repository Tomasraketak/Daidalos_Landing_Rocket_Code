"""
"LandSim simulace" tab of the diagnostic console.

A front end for LandSim_Light, the simulator that lives in its own repository
(https://github.com/Tomasraketak/LandSim_Light). Nothing of the simulation is
copied here: the tab starts LandSim's own `landsim_api.py` in a separate
process and talks to it in two ways:

  * `landsim_api.py describe` - every input field, its default, unit and hint,
    the switches and the modes, as JSON. The form on this tab is BUILT from
    that answer, so a field added to LandSim shows up here without touching
    this file.
  * `landsim_api.py run spec.json` - runs one job (Monte Carlo campaign, one
    flight with its figure, gain tuning, 1-D ignition window, apogee from the
    ground, swinging-motor stability, self-check). The log streams into the
    tab, `@@PROGRESS` lines move the progress bar, and `result.json` brings the
    headline, the figures and (after tuning) the gains.

What the rocket knows (mass, Cd, gains, the swinging motor, ...) is copied into
the form with one button, and tuned gains go back to the rocket with another
(PARAM SET, then "Uložit do flash" on the parameter tab, as everywhere else).
"""
from __future__ import annotations

import json
import os
import sys
import time

from PyQt6 import QtCore, QtGui, QtWidgets

import actuator_gui as ag
from actuator_gui import button, label, Card

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
API_VERSION = 1

# Czech names for LandSim's modes and groups (LandSim's own English label is the
# fallback, so a new mode still shows up - just in English).
MODE_CS = {
    "campaign": "Kampaň Monte Carlo",
    "single": "Jeden let + graf",
    "tune": "Ladění zisků smyček",
    "window1d": "1-D okno zážehu",
    "ascent": "Apogeum ze země",
    "twd": "Stabilita s houpajícím se motorem (lineární)",
    "verify": "Kontrola fyziky simulátoru",
    "info": "Kontrola vozidla (motor, křidélka)",
}
MODE_HELP = {
    "campaign": "Celá mřížka vstupních stavů (výška × vodorovná rychlost), každá buňka N letů "
                "s náhodným zpožděním roznětu, rozptylem tahu, větrem a chybami senzorů. "
                "Výsledek: úspěšnost přes všechny brány a pět grafů.",
    "single": "Jeden let s telemetrií – výška, rychlosti, tah a klapka, náklon a obě osy "
              "gimbalu, křidélka, rotace.",
    "tune": "Hledá zisky smyček (TVC, křidélka, rotace) na zmenšené kampani. Trvá minuty. "
            "Výsledné zisky se dají přepsat do formuláře a poslat do rakety.",
    "window1d": "Jen svislá osa: rozsah výšek zážehu, ze kterých existuje profil klapky "
                "pro měkké přistání.",
    "ascent": "Vedlejší výpočet: svislý start ze země, apogeum.",
    "twd": "Rezervy fáze a zisku smyčky náklonu pro každý tah, nabitý i prázdný motor, "
           "s předfiltrem i bez (docs/TVC_GIMBAL_REAKCE.md). Bodeho graf při zvoleném tahu.",
    "verify": "Vlastní testy simulátoru (fyzika, aerodynamika, plánovač). ~1 min.",
    "info": "Spočítá parametry motoru a křidélek ze zadaného vozidla, a moment "
            "setrvačnosti jako tyče 1,40 m.",
}
GROUP_CS = {
    "motor": "Přistávací motor", "airframe": "Trup", "inertia": "Setrvačnost a ramena",
    "actuators": "Aktuátory (servo TVC, klapka)", "fins": "Křidélka",
    "campaign": "Kampaň a rozptyly", "gates": "Brány dosednutí (podvozek)",
    "gains": "Zisky smyček", "env": "Prostředí, senzory a nedokonalosti hardwaru (0 = vypnuto)",
    "single": "Jeden let", "scenario1d": "1-D scénář a hledání", "ascent": "Apogeum ze země",
    "twd": "Rozbor stability (houpající se motor)",
}

# rocket parameter -> (LandSim field, multiplier). Read by "Načíst z rakety".
PARAM_TO_FIELD = {
    "g.mass_gross_kg": ("mass", 1.0), "g.mass_prop_kg": ("propellant", 1.0),
    "g.diameter_m": ("diameter", 1000.0), "g.cd_body": ("cd", 1.0),
    "g.thrust_scale": ("thrust_mult", 1.0), "g.ign_delay_pad_s": ("delay_pad", 1.0),
    "g.wn_tvc": ("wn", 1.0), "g.zeta_tvc": ("zeta", 1.0), "g.sched_tvc": ("sched_tvc", 1.0),
    "g.wn_fin": ("wn_fin", 1.0), "g.zeta_fin": ("zeta_fin", 1.0),
    "g.sched_fin": ("sched_fin", 1.0), "g.roll_gain": ("roll_gain", 1.0),
    "g.att_ki": ("att_ki", 1.0),
    "g.tilt_min_deg": ("tilt_min", 1.0), "g.tilt_slope": ("tilt_slope", 1.0),
    "g.tilt_cap_deg": ("tilt_cap", 1.0), "g.alt_pad_m": ("alt_pad", 1.0),
    "g.plan_margin": ("plan_margin", 1.0), "g.plan_ts_tau_s": ("plan_thrust_tau", 1.0),
    "fin.max_deg": ("fin_deflect", 1.0),
    "gim.s_full_kgm": ("gim_s_full", 1.0), "gim.s_empty_kgm": ("gim_s_empty", 1.0),
    "gim.j_full_kgm2": ("gim_j_full", 1.0), "gim.j_empty_kgm2": ("gim_j_empty", 1.0),
    "gim.wf_ratio": ("twd_wf_ratio", 1.0), "gim.wf_max_rads": ("twd_wf_max", 1.0),
    "gim.servo_wn_rads": ("twd_servo_wn", 1.0), "gim.lag_s": ("twd_lag", 1.0),
}
# what the ignition tab remembers for LandSim (QSettings landsim/<key>, 0 = unset)
IGN_SETTINGS_TO_FIELD = {"inertia_t": "mmoi", "inertia_r": "mmoi_r", "fin_arm_m": "fin_arm",
                         "fin_stall_deg": "fin_stall"}
# LandSim gain field -> rocket parameter ("Zisky do rakety")
GAIN_TO_PARAM = {"wn": "g.wn_tvc", "zeta": "g.zeta_tvc", "sched_tvc": "g.sched_tvc",
                 "wn_fin": "g.wn_fin", "zeta_fin": "g.zeta_fin", "sched_fin": "g.sched_fin",
                 "roll_gain": "g.roll_gain", "att_ki": "g.att_ki"}


def fmt(x: float) -> str:
    return f"{x:.6g}"


def sim_folder_default(settings: QtCore.QSettings) -> str:
    # DAIDALOS_LANDSIM is set by the Windows launcher (tools/windows), which keeps
    # LandSim_Light up to date next to the repository; the ignition tab uses the
    # same setting, so the folder is chosen once for both tabs.
    env_sim = os.environ.get("DAIDALOS_LANDSIM", "")
    if env_sim and os.path.isdir(env_sim):
        return env_sim
    return str(settings.value("landsim_path", os.path.join(ROOT, "..", "LandSim_Light")))


class FigureView(QtWidgets.QLabel):
    """A PNG scaled to the width it is given, click = open it full size."""

    def __init__(self):
        super().__init__()
        self.setAlignment(QtCore.Qt.AlignmentFlag.AlignHCenter | QtCore.Qt.AlignmentFlag.AlignTop)
        self.setMinimumHeight(260)
        self.pix: QtGui.QPixmap | None = None
        self.path = ""
        self.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
        self.setToolTip("Kliknutím otevřete obrázek v plné velikosti")

    def show_png(self, path: str) -> None:
        self.path = path
        self.pix = QtGui.QPixmap(path) if path else None
        self._rescale()

    def _rescale(self) -> None:
        if not self.pix or self.pix.isNull():
            self.clear()
            self.setText("žádný obrázek" if not self.path else f"nelze načíst {self.path}")
            return
        w = max(self.width() - 8, 200)
        self.setPixmap(self.pix.scaledToWidth(w, QtCore.Qt.TransformationMode.SmoothTransformation))

    def resizeEvent(self, e):                                     # noqa: N802
        super().resizeEvent(e)
        if self.pix:
            QtCore.QTimer.singleShot(0, self._rescale)

    def mousePressEvent(self, _e):                                # noqa: N802
        if self.path and os.path.exists(self.path):
            QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(self.path))


class LandSimTab(QtWidgets.QWidget):
    def __init__(self, win):
        super().__init__()
        self.win = win
        self.settings = QtCore.QSettings("VoltinoLabs", "DaidalosDiag")
        self.desc: dict | None = None
        self.edits: dict[str, QtWidgets.QLineEdit] = {}
        self.defaults: dict[str, str] = {}
        self.choice_w: dict[str, QtWidgets.QWidget] = {}
        self.group_cards: dict[str, Card] = {}
        self.result: dict | None = None
        self.run_dir = ""
        self.stop_file = ""
        self._buf = ""
        self._queue: list[str] = []

        self.proc = QtCore.QProcess(self)
        self.proc.setProcessChannelMode(QtCore.QProcess.ProcessChannelMode.MergedChannels)
        self.proc.readyReadStandardOutput.connect(self._proc_out)
        self.proc.finished.connect(self._proc_done)
        self.proc.errorOccurred.connect(self._proc_error)
        self.dproc = QtCore.QProcess(self)              # describe
        self.dproc.finished.connect(self._describe_done)
        self.dproc.errorOccurred.connect(lambda _e: self._describe_failed(self.dproc.errorString()))

        lay = QtWidgets.QGridLayout(self)
        lay.setContentsMargins(20, 16, 20, 20)
        lay.setSpacing(16)
        lay.setColumnStretch(0, 5)
        lay.setColumnStretch(1, 6)

        # ---- LandSim folder + job
        top = Card("LandSim_Light", "Simulace z diagnostiky")
        r = QtWidgets.QHBoxLayout()
        self.sim_path = QtWidgets.QLineEdit(sim_folder_default(self.settings))
        self.sim_path.setToolTip("Složka LandSim_Light (git clone -b main https://github.com/Tomasraketak/LandSim_Light). "
                                 "Stejná jako v záložce Zážeh a LandSim.")
        r.addWidget(label("Složka", "muted"))
        r.addWidget(self.sim_path, 1)
        b = button("…")
        b.clicked.connect(self.browse)
        r.addWidget(b)
        b = button("Načíst", tip="Zeptá se LandSimu na všechna pole a režimy (landsim_api.py describe)")
        b.clicked.connect(self.load_describe)
        r.addWidget(b)
        top.lay.addLayout(r)
        self.status = label("", "muted")
        self.status.setWordWrap(True)
        top.lay.addWidget(self.status)

        r = QtWidgets.QHBoxLayout()
        r.addWidget(label("Úloha", "muted"))
        self.mode = QtWidgets.QComboBox()
        self.mode.currentIndexChanged.connect(self._mode_changed)
        r.addWidget(self.mode, 1)
        top.lay.addLayout(r)
        self.mode_help = label("", "muted")
        self.mode_help.setWordWrap(True)
        top.lay.addWidget(self.mode_help)
        r = QtWidgets.QHBoxLayout()
        self.run_btn = button("Spustit", "primary")
        self.run_btn.clicked.connect(self.run)
        r.addWidget(self.run_btn)
        self.stop_btn = button("Zastavit")
        self.stop_btn.setEnabled(False)
        self.stop_btn.clicked.connect(self.stop)
        r.addWidget(self.stop_btn)
        self.prog = QtWidgets.QProgressBar()
        self.prog.setTextVisible(True)
        self.prog.setRange(0, 1)
        self.prog.setValue(0)
        r.addWidget(self.prog, 1)
        top.lay.addLayout(r)
        r = QtWidgets.QHBoxLayout()
        b = button("Otevřít GUI LandSimu", tip="Spustí LandSim_Light/gui.py (prohlížeč letu ve 3-D, "
                                                "import .ork, grafy kampaně)")
        b.clicked.connect(self.open_landsim_gui)
        r.addWidget(b)
        r.addStretch(1)
        top.lay.addLayout(r)
        lay.addWidget(top, 0, 0)

        # ---- the rocket <-> the form
        rc = Card("Raketa ↔ simulace", "Vozidlo a zisky")
        note = label("„Načíst z rakety“ přepíše pole, která raketa zná (hmotnost, palivo, průměr, "
                     "Cd, tah, zisky, kužel náklonu, houpající se motor gim.*, …) hodnotami z tabulky "
                     "parametrů, a setrvačnost a křidélka ze záložky Zážeh a LandSim. Zbytek zůstane. "
                     "„Zisky do rakety“ pošle zisky z formuláře (PARAM SET); trvale je uloží "
                     "„Uložit do flash“ v záložce Parametry.", "muted")
        note.setWordWrap(True)
        rc.lay.addWidget(note)
        r = QtWidgets.QHBoxLayout()
        b = button("Načíst z rakety")
        b.clicked.connect(self.load_from_rocket)
        r.addWidget(b)
        self.gains_btn = button("Zisky do rakety")
        self.gains_btn.clicked.connect(self.gains_to_rocket)
        r.addWidget(self.gains_btn)
        r.addStretch(1)
        rc.lay.addLayout(r)
        r = QtWidgets.QHBoxLayout()
        for text, fn, tip in (("Uložit sadu…", self.save_preset, "Všechna pole a přepínače do .json"),
                              ("Načíst sadu…", self.load_preset, ""),
                              ("Výchozí hodnoty", self.reset_defaults, "Výchozí hodnoty LandSimu")):
            b = button(text, tip=tip)
            b.clicked.connect(fn)
            r.addWidget(b)
        r.addStretch(1)
        rc.lay.addLayout(r)
        lay.addWidget(rc, 1, 0)

        # ---- switches + field groups (built from describe)
        self.form_host = QtWidgets.QWidget()
        self.form_lay = QtWidgets.QVBoxLayout(self.form_host)
        self.form_lay.setContentsMargins(0, 0, 0, 0)
        self.form_lay.setSpacing(16)
        lay.addWidget(self.form_host, 2, 0)

        # ---- output
        out = Card("Výsledek", "Log a grafy")
        self.headline = label("–", "cardTitle")
        self.headline.setWordWrap(True)
        out.lay.addWidget(self.headline)
        r = QtWidgets.QHBoxLayout()
        r.addWidget(label("Běh", "muted"))
        self.history = QtWidgets.QComboBox()
        self.history.setToolTip("Předchozí běhy (složky s result.json)")
        self.history.activated.connect(self._history_pick)
        r.addWidget(self.history, 1)
        b = button("Otevřít složku")
        b.clicked.connect(self.open_run_dir)
        r.addWidget(b)
        out.lay.addLayout(r)
        r = QtWidgets.QHBoxLayout()
        r.addWidget(label("Graf", "muted"))
        self.fig_box = QtWidgets.QComboBox()
        self.fig_box.currentIndexChanged.connect(self._fig_pick)
        r.addWidget(self.fig_box, 1)
        out.lay.addLayout(r)
        self.fig = FigureView()
        out.lay.addWidget(self.fig, 3)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setLineWrapMode(QtWidgets.QPlainTextEdit.LineWrapMode.NoWrap)
        f = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont)
        f.setPointSize(9)
        self.log.setFont(f)
        self.log.setMinimumHeight(320)
        self.log.setMaximumBlockCount(20000)
        out.lay.addWidget(self.log, 4)
        lay.addWidget(out, 0, 1, 3, 1)
        lay.setRowStretch(2, 1)

        self._refresh_history()
        self._set_status("Stiskněte „Načíst“ (zeptá se LandSimu na pole a režimy).")
        QtCore.QTimer.singleShot(300, self.load_describe)

    # ------------------------------------------------------------------ helpers
    def _set_status(self, text: str, bad: bool = False) -> None:
        self.status.setText(text)
        self.status.setStyleSheet(f"color: {ag.C['danger']};" if bad else "")

    def _python(self) -> str:
        return sys.executable

    def _api_path(self) -> str:
        return os.path.join(self.sim_path.text().strip(), "landsim_api.py")

    def runs_root(self) -> str:
        base = QtCore.QStandardPaths.writableLocation(
            QtCore.QStandardPaths.StandardLocation.AppDataLocation) or os.path.expanduser("~")
        d = os.path.join(base, "landsim_runs")
        os.makedirs(d, exist_ok=True)
        return d

    def browse(self) -> None:
        d = QtWidgets.QFileDialog.getExistingDirectory(self, "Složka LandSim_Light", self.sim_path.text())
        if d:
            self.sim_path.setText(d)
            self.load_describe()

    def _missing_numpy(self) -> bool:
        import importlib.util
        if importlib.util.find_spec("numpy") is not None:
            return False
        cmd = f'"{sys.executable}" -m pip install -r "{os.path.join(self.sim_path.text().strip(), "requirements.txt")}"'
        self._set_status("V Pythonu, ve kterém běží diagnostika, chybí numpy (LandSim ho potřebuje). "
                         f"Nainstalujte: {cmd}", bad=True)
        return True

    # ------------------------------------------------------------------ describe
    def load_describe(self) -> None:
        if self.dproc.state() != QtCore.QProcess.ProcessState.NotRunning:
            return
        sim = self.sim_path.text().strip()
        if not os.path.isfile(self._api_path()):
            msg = (f"V {sim} není landsim_api.py." if os.path.isfile(os.path.join(sim, "tvc_sim.py"))
                   else f"V {sim} není LandSim_Light.")
            self._set_status(msg + " Stáhněte nebo aktualizujte LandSim_Light: "
                             "git clone -b main https://github.com/Tomasraketak/LandSim_Light, "
                             "nebo v jeho složce git pull origin main.", bad=True)
            return
        if self._missing_numpy():
            return
        self.settings.setValue("landsim_path", sim)
        self._set_status("Ptám se LandSimu na pole a režimy… (poprvé může trvat i 30 s, překládá se numba)")
        self.dproc.setWorkingDirectory(sim)
        env = QtCore.QProcessEnvironment.systemEnvironment()
        env.insert("PYTHONIOENCODING", "utf-8")
        self.dproc.setProcessEnvironment(env)
        self.dproc.start(self._python(), ["-u", self._api_path(), "describe"])

    def _describe_failed(self, why: str) -> None:
        self._set_status(f"LandSim neodpověděl: {why}", bad=True)

    def _describe_done(self, code: int, _status) -> None:
        raw = bytes(self.dproc.readAllStandardOutput()).decode("utf-8", errors="replace")
        err = bytes(self.dproc.readAllStandardError()).decode("utf-8", errors="replace")
        try:
            if code != 0:
                raise ValueError(err.strip().splitlines()[-1] if err.strip() else f"kód {code}")
            d = json.loads(raw[raw.index("{"):])
        except (ValueError, IndexError) as exc:
            self._describe_failed(str(exc))
            if err.strip():
                self.log.appendPlainText(err)
            return
        if int(d.get("api", 0)) != API_VERSION:
            self._describe_failed(f"LandSim má rozhraní verze {d.get('api')}, diagnostika umí "
                                  f"{API_VERSION}. Aktualizujte obojí.")
            return
        self.desc = d
        self._build_form(d)
        git = (d.get("git") or "?")[:10] + (" (upravený)" if d.get("dirty") else "")
        warn = []
        if not d.get("numba"):
            warn.append("numba CHYBÍ – simulace poběží ~40× pomaleji (pip install numba)")
        if not d.get("matplotlib"):
            warn.append("matplotlib CHYBÍ – nebudou grafy (pip install matplotlib)")
        self._set_status(f"LandSim {git}, rozhraní v{d['api']}, numba "
                         f"{'ano' if d.get('numba') else 'NE'}, matplotlib "
                         f"{'ano' if d.get('matplotlib') else 'NE'}"
                         + ("  ·  " + "; ".join(warn) if warn else ""), bad=bool(warn))

    def _build_form(self, d: dict) -> None:
        saved_vals = self._saved("landsim_ui/values")
        saved_choices = self._saved("landsim_ui/choices")
        cur_mode = self.mode.currentData() or self.settings.value("landsim_ui/mode", "campaign")
        while self.form_lay.count():
            w = self.form_lay.takeAt(0).widget()
            if w is not None:
                w.deleteLater()
        self.edits.clear()
        self.choice_w.clear()
        self.group_cards.clear()
        self.defaults.clear()

        sw = Card("Přepínače", "Motor a režimy křidélek")
        form = QtWidgets.QFormLayout()
        for c in d["choices"]:
            if c["kind"] == "bool":
                w = QtWidgets.QCheckBox()
                w.setChecked(bool(saved_choices.get(c["key"], c["default"])))
            else:
                w = QtWidgets.QComboBox()
                w.addItems([str(x) for x in c["values"]])
                w.setCurrentText(str(saved_choices.get(c["key"], c["default"])))
            self.choice_w[c["key"]] = w
            form.addRow(c["label"], w)
        sw.lay.addLayout(form)
        self.form_lay.addWidget(sw)

        for g in d["groups"]:
            card = Card("LandSim", GROUP_CS.get(g["id"], g["title"]))
            grid = QtWidgets.QGridLayout()
            grid.setHorizontalSpacing(8)
            grid.setVerticalSpacing(4)
            cols = 2
            for i, f in enumerate(g["fields"]):
                row, col = divmod(i, cols)
                lab = label(f["label"], "muted")
                ed = QtWidgets.QLineEdit(str(saved_vals.get(f["key"], f["default"])))
                ed.setPlaceholderText(f["default"] or "výchozí")
                ed.setMaximumWidth(110)
                unit = label(f["unit"], "muted")
                tip = f"{f['key']}" + (f" – {f['hint']}" if f["hint"] else "") + \
                      f"\nvýchozí: {f['default'] or '(prázdné)'}"
                for w in (lab, ed, unit):
                    w.setToolTip(tip)
                grid.addWidget(lab, row, col * 3)
                grid.addWidget(ed, row, col * 3 + 1)
                grid.addWidget(unit, row, col * 3 + 2)
                self.edits[f["key"]] = ed
                self.defaults[f["key"]] = f["default"]
            grid.setColumnStretch(2, 1)
            grid.setColumnStretch(5, 1)
            card.lay.addLayout(grid)
            self.group_cards[g["id"]] = card
            self.form_lay.addWidget(card)

        self.mode.blockSignals(True)
        self.mode.clear()
        for m in d["modes"]:
            self.mode.addItem(MODE_CS.get(m["id"], m["label"]), m["id"])
        i = self.mode.findData(cur_mode)
        self.mode.setCurrentIndex(max(i, 0))
        self.mode.blockSignals(False)
        self._mode_changed()

    def _saved(self, key: str) -> dict:
        try:
            return json.loads(str(self.settings.value(key, "{}")))
        except ValueError:
            return {}

    def _mode_changed(self) -> None:
        mid = self.mode.currentData()
        if not self.desc or mid is None:
            return
        groups = next((m["groups"] for m in self.desc["modes"] if m["id"] == mid), [])
        for gid, card in self.group_cards.items():
            card.setVisible(gid in groups)
        self.mode_help.setText(MODE_HELP.get(mid, ""))
        self.settings.setValue("landsim_ui/mode", mid)

    # ------------------------------------------------------------------ values
    def values(self) -> dict:
        return {k: e.text().strip() for k, e in self.edits.items()}

    def choices(self) -> dict:
        out = {}
        for k, w in self.choice_w.items():
            out[k] = w.isChecked() if isinstance(w, QtWidgets.QCheckBox) else w.currentText()
        return out

    def _remember(self) -> None:
        self.settings.setValue("landsim_ui/values", json.dumps(self.values()))
        self.settings.setValue("landsim_ui/choices", json.dumps(self.choices()))

    def set_values(self, vals: dict, choices: dict | None = None) -> list[str]:
        done = []
        for k, v in vals.items():
            if k in self.edits:
                self.edits[k].setText(str(v))
                done.append(k)
        for k, v in (choices or {}).items():
            w = self.choice_w.get(k)
            if isinstance(w, QtWidgets.QCheckBox):
                w.setChecked(bool(v))
            elif isinstance(w, QtWidgets.QComboBox):
                w.setCurrentText(str(v))
        return done

    def reset_defaults(self) -> None:
        if not self.desc:
            return
        self.set_values(self.defaults, {c["key"]: c["default"] for c in self.desc["choices"]})
        self._remember()

    def save_preset(self) -> None:
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Uložit sadu", "landsim_sada.json", "JSON (*.json)")
        if path:
            with open(path, "w", encoding="utf-8") as fh:
                json.dump({"values": self.values(), "choices": self.choices()}, fh, indent=1, ensure_ascii=False)

    def load_preset(self) -> None:
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Načíst sadu", "", "JSON (*.json)")
        if not path:
            return
        try:
            with open(path, encoding="utf-8") as fh:
                d = json.load(fh)
        except (OSError, ValueError) as exc:
            QtWidgets.QMessageBox.warning(self, "LandSim", str(exc))
            return
        self.set_values(d.get("values", {}), d.get("choices", {}))
        self._remember()

    # ------------------------------------------------------------------ rocket
    def params_by_key(self) -> dict:
        return {p["key"]: self.win.param_edits.get(p["id"], p["val"]) for p in self.win.params}

    def load_from_rocket(self) -> None:
        if not self.edits:
            return
        pk = self.params_by_key()
        vals, choices = {}, {}
        for key, (field, mul) in PARAM_TO_FIELD.items():
            if key in pk and field in self.edits:
                vals[field] = fmt(float(pk[key]) * mul)
        if "fin.enable" in pk:
            choices["fins"] = float(pk["fin.enable"]) > 0.5
        if "fin.brake" in pk:
            choices["fin_brake"] = "auto" if float(pk["fin.brake"]) > 0.5 else "off"
        if "gim.comp" in pk:
            choices["twd_comp"] = float(pk["gim.comp"]) > 0.5
        for skey, field in IGN_SETTINGS_TO_FIELD.items():
            try:
                x = float(self.settings.value(f"landsim/{skey}", 0.0))
            except (TypeError, ValueError):
                x = 0.0
            if x > 0 and field in self.edits:
                vals[field] = fmt(x)
        done = self.set_values(vals, choices)
        self._remember()
        self.log.appendPlainText(f"# z rakety: {len(done)} polí – " + ", ".join(sorted(done)))

    def gains_to_rocket(self) -> None:
        if not self.edits:
            return
        if not self.win.link.is_open:
            QtWidgets.QMessageBox.information(self, "LandSim", "Raketa není připojená.")
            return
        cmds, rows = [], []
        for field, key in GAIN_TO_PARAM.items():
            txt = self.edits.get(field).text().strip().replace(",", ".") if field in self.edits else ""
            try:
                x = float(txt)
            except ValueError:
                continue
            cmds.append(f"PARAM SET {key} {fmt(x)}")
            rows.append(f"{key} = {fmt(x)}")
        if not cmds:
            return
        if QtWidgets.QMessageBox.question(
                self, "Zisky do rakety",
                "Poslat do rakety tyto zisky?\n\n" + "\n".join(rows) +
                "\n\nTrvale je uloží „Uložit do flash“ v záložce Parametry.") != \
                QtWidgets.QMessageBox.StandardButton.Yes:
            return
        self._queue = cmds
        self._tick = QtCore.QTimer(self, interval=30, timeout=self._send_next)
        self._tick.start()
        self.win.log(f"> odesílám {len(cmds)} zisků z LandSimu")

    def _send_next(self) -> None:
        if not self._queue or not self.win.link.is_open:
            self._tick.stop()
            QtCore.QTimer.singleShot(400, lambda: self.win._cmd("PARAM LIST"))
            return
        self.win.link.send(self._queue.pop(0))

    # ------------------------------------------------------------------ run
    def run(self) -> None:
        if not self.desc or self.proc.state() != QtCore.QProcess.ProcessState.NotRunning:
            return
        mid = self.mode.currentData()
        self._remember()
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.run_dir = os.path.join(self.runs_root(), f"{stamp}_{mid}")
        os.makedirs(self.run_dir, exist_ok=True)
        self.stop_file = os.path.join(self.run_dir, "STOP")
        spec = {"mode": mid, "values": self.values(), "choices": self.choices(),
                "out_dir": self.run_dir, "stop_file": self.stop_file}
        spath = os.path.join(self.run_dir, "spec.json")
        with open(spath, "w", encoding="utf-8") as fh:
            json.dump(spec, fh, indent=1, ensure_ascii=False)
        self.log.clear()
        self.log.appendPlainText(f"> landsim_api.py run {spath}")
        self.headline.setText(f"{self.mode.currentText()} běží…")
        self.fig_box.clear()
        self.fig.show_png("")
        self.prog.setRange(0, 0)                 # busy until the first @@PROGRESS
        self.run_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)
        self.result = None
        self._buf = ""
        self.t0 = time.time()
        self.proc.setWorkingDirectory(self.sim_path.text().strip())
        env = QtCore.QProcessEnvironment.systemEnvironment()
        env.insert("PYTHONIOENCODING", "utf-8")
        env.insert("MPLBACKEND", "Agg")
        self.proc.setProcessEnvironment(env)
        self.proc.start(self._python(), ["-u", self._api_path(), "run", spath])

    def stop(self) -> None:
        # a stop file, not kill(): the campaign's worker processes are shut down by
        # LandSim itself, and the flights already flown still make a result.json
        if self.stop_file:
            with open(self.stop_file, "w") as fh:
                fh.write("stop")
        self.log.appendPlainText("# zastavuji…")
        QtCore.QTimer.singleShot(30000, self._kill_if_stuck)

    def _kill_if_stuck(self) -> None:
        if self.proc.state() != QtCore.QProcess.ProcessState.NotRunning:
            self.log.appendPlainText("# LandSim nereaguje, ukončuji proces")
            self.proc.kill()

    def _proc_out(self) -> None:
        self._buf += bytes(self.proc.readAllStandardOutput()).decode("utf-8", errors="replace")
        *lines, self._buf = self._buf.split("\n")
        for ln in lines:
            self._line(ln.rstrip("\r"))

    def _line(self, ln: str) -> None:
        if ln.startswith("@@PROGRESS"):
            try:
                _, done, total = ln.split()
                self.prog.setRange(0, int(total))
                self.prog.setValue(int(done))
                el = time.time() - self.t0
                frac = int(done) / max(int(total), 1)
                left = el / frac - el if frac > 0 else 0
                self.prog.setFormat(f"%p %  ·  zbývá {left:.0f} s")
            except ValueError:
                pass
            return
        if ln.startswith("@@RESULT"):
            self._load_result(ln.split(" ", 1)[1].strip())
            return
        self.log.appendPlainText(ln)

    def _proc_done(self, code: int, _status) -> None:
        if self._buf:
            self._line(self._buf)
            self._buf = ""
        self.run_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)
        self.prog.setRange(0, 1)
        self.prog.setValue(1 if code == 0 else 0)
        self.prog.setFormat("%p %")
        if self.result is None:
            rj = os.path.join(self.run_dir, "result.json")
            if os.path.exists(rj):
                self._load_result(rj)
            else:
                self.headline.setText(f"LandSim skončil s chybou (kód {code}) – viz log")
        self._refresh_history()

    def _proc_error(self, _err) -> None:
        if self.proc.state() == QtCore.QProcess.ProcessState.NotRunning:
            self.log.appendPlainText(f"# nelze spustit LandSim: {self.proc.errorString()}")
            self.run_btn.setEnabled(True)
            self.stop_btn.setEnabled(False)
            self.prog.setRange(0, 1)

    def _load_result(self, path: str) -> None:
        try:
            with open(path, encoding="utf-8") as fh:
                r = json.load(fh)
        except (OSError, ValueError) as exc:
            self.headline.setText(f"result.json nelze přečíst: {exc}")
            return
        self.result = r
        self.run_dir = os.path.dirname(path)
        head = r.get("headline") or ("hotovo" if r.get("ok") else "chyba")
        if r.get("cancelled"):
            head = "zastaveno"
        self.headline.setText(head + f"   ({r.get('elapsed_s', 0):.0f} s)")
        self.headline.setStyleSheet(f"color: {ag.C['danger']};" if (r.get("error") or not r.get("ok"))
                                    and not r.get("cancelled") else "")
        self.fig_box.blockSignals(True)
        self.fig_box.clear()
        for p in r.get("figures", []):
            self.fig_box.addItem(os.path.basename(p), p)
        self.fig_box.blockSignals(False)
        self._fig_pick()
        if r.get("mode") == "tune" and r.get("gains"):
            vals = {k: f"{v:.3f}" for k, v in r["gains"].items() if k in self.edits}
            if QtWidgets.QMessageBox.question(
                    self, "Vyladěné zisky",
                    "Přepsat zisky ve formuláři vyladěnými?\n\n" +
                    "\n".join(f"{k} = {v}" for k, v in vals.items()) +
                    "\n\nPotom je můžete ověřit kampaní a poslat do rakety "
                    "tlačítkem „Zisky do rakety“.") == QtWidgets.QMessageBox.StandardButton.Yes:
                self.set_values(vals)
                self._remember()
        if r.get("mode") == "info" and r.get("mmoi_rod"):
            self.log.appendPlainText("# (moment setrvačnosti tyče se do formuláře nepřepisuje – "
                                     "je to jen odhad, změřte ho bifilárním kyvadlem)")

    def _fig_pick(self) -> None:
        self.fig.show_png(self.fig_box.currentData() or "")

    # ------------------------------------------------------------------ history
    def _refresh_history(self) -> None:
        root = self.runs_root()
        try:
            runs = sorted((d for d in os.listdir(root)
                           if os.path.exists(os.path.join(root, d, "result.json"))), reverse=True)[:40]
        except OSError:
            runs = []
        self.history.blockSignals(True)
        self.history.clear()
        for d in runs:
            self.history.addItem(d, os.path.join(root, d))
        self.history.blockSignals(False)

    def _history_pick(self) -> None:
        d = self.history.currentData()
        if d:
            self.log.clear()
            spec = os.path.join(d, "spec.json")
            if os.path.exists(spec):
                self.log.appendPlainText(f"# {spec}")
            self._load_result(os.path.join(d, "result.json"))

    def open_run_dir(self) -> None:
        d = self.run_dir or self.runs_root()
        QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(d))

    def open_landsim_gui(self) -> None:
        sim = self.sim_path.text().strip()
        gui = os.path.join(sim, "gui.py")
        if not os.path.isfile(gui):
            QtWidgets.QMessageBox.warning(self, "LandSim", f"V {sim} není gui.py.")
            return
        QtCore.QProcess.startDetached(self._python(), [gui], sim)
