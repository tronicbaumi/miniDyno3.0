#!/usr/bin/env python
"""dyno_gui.py -- miniDyno control GUI (PyQt5 + pyqtgraph + pyx2cscope).

  python dyno_gui.py                                  # then pick port / ELF in the window
  python dyno_gui.py --port COM5 --elf x.elf --profile-file p.json --autostart
  python dyno_gui.py --sim                            # offline demo

The profile engine runs in the firmware; the GUI writes its parameters, starts / stops it and plots the numbers.
Use the same JSON profile files with dyno_cli.py.
"""
import argparse
import sys
import time
from collections import deque

import pyqtgraph as pg
from PyQt5 import QtCore, QtWidgets

from dyno_core import PROFILE_LABELS, CsvLog, Profile, open_link
from dyno_cli import add_connection_args, add_profile_args, build_profile

# (attribute, label, unit, min, max, step, decimals, kinds that show it)
ALL = ("const", "trap", "fan", "constload", "angle")
PARAMS = [
    ("level", "Level", "", -7000, 7000, 0.01, 4, ("const", "constload")),
    ("low", "Low", "", -7000, 7000, 0.01, 4, ("trap",)),
    ("high", "High", "", -7000, 7000, 0.01, 4, ("trap",)),
    ("t_delay", "Delay at low", "s", 0, 3600, 0.5, 2, ("trap",)),
    ("t_rise", "Rising ramp", "s", 0, 3600, 0.5, 2, ("trap",)),
    ("t_high", "Hold high", "s", 0, 3600, 0.5, 2, ("trap",)),
    ("t_fall", "Falling ramp", "s", 0, 3600, 0.5, 2, ("trap",)),
    ("t_low", "Hold low", "s", 0, 3600, 0.5, 2, ("trap",)),
    ("repeat", "Repeat (0 = forever)", "", 0, 100000, 1, 0, ("trap",)),
    ("t0", "Constant part T0", "Nm", -1, 1, 0.005, 4, ("fan", "angle")),
    ("fan_k", "Fan load at 1000 rpm", "Nm", 0, 1, 0.001, 4, ("fan",)),
    ("amp0", "Angle amplitude 1st harm.", "Nm", -1, 1, 0.005, 4, ("angle",)),
    ("amp1", "Angle amplitude 2nd harm.", "Nm", -1, 1, 0.005, 4, ("angle",)),
    ("amp2", "Angle amplitude 3rd harm.", "Nm", -1, 1, 0.005, 4, ("angle",)),
    ("ph0", "Phase 1st harm.", "rad", -7, 7, 0.1, 3, ("angle",)),
    ("ph1", "Phase 2nd harm.", "rad", -7, 7, 0.1, 3, ("angle",)),
    ("ph2", "Phase 3rd harm.", "rad", -7, 7, 0.1, 3, ("angle",)),
    ("angle_offset_deg", "Angle offset", "deg", -360, 360, 1, 1, ("angle",)),
    ("blend_rpm", "Sign blend (load models)", "rpm", 1, 2000, 10, 0, ("fan", "constload", "angle")),
    ("load_max_nm", "Load limit", "Nm", 0, 1, 0.01, 3, ("fan", "constload", "angle")),
    ("torque_limit_nm", "Torque limit", "Nm", 0, 1, 0.01, 3, ALL),
    ("torque_slew_nmps", "Torque slew (0 = none)", "Nm/s", 0, 100, 0.1, 2, ALL),
    ("speed_limit_rpm", "Speed limit in torque mode", "rpm", 0, 7000, 100, 0, ALL),
]


def big_label(title, unit):
    box = QtWidgets.QGroupBox(title)
    lay = QtWidgets.QVBoxLayout(box)
    val = QtWidgets.QLabel("--")
    f = val.font()
    f.setPointSize(24)
    f.setBold(True)
    val.setFont(f)
    val.setAlignment(QtCore.Qt.AlignCenter)
    u = QtWidgets.QLabel(unit)
    u.setAlignment(QtCore.Qt.AlignCenter)
    lay.addWidget(val)
    lay.addWidget(u)
    return box, val


class Win(QtWidgets.QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.setWindowTitle("miniDyno 3.0")
        self.link = None
        self.log = None
        self.running = False
        self.paused = False
        self.win_s = 60.0
        self.buf = {k: deque() for k in ("t", "ref", "torque", "speed", "power", "elec")}
        self._build()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._poll)
        if args.profile_file or any(getattr(args, k, None) is not None for k in ("kind", "level", "low", "high")):
            try:
                self._to_ui(build_profile(args))
            except Exception as e:  # noqa: BLE001
                self._msg(f"profile: {e}")
        self._kind_changed()
        if args.sim or (args.port and args.elf):
            QtCore.QTimer.singleShot(100, self._connect)
            if args.autostart:
                QtCore.QTimer.singleShot(600, self._start)

    # ---------------------------------------------------------------- UI
    def _build(self):
        c = QtWidgets.QWidget()
        self.setCentralWidget(c)
        root = QtWidgets.QHBoxLayout(c)

        left = QtWidgets.QVBoxLayout()
        left_w = QtWidgets.QWidget()
        left_w.setLayout(left)
        left_w.setFixedWidth(420)
        root.addWidget(left_w, 0)

        g = QtWidgets.QGroupBox("Connection")
        f = QtWidgets.QFormLayout(g)
        self.e_port = QtWidgets.QLineEdit(self.args.port or "")
        self.e_elf = QtWidgets.QLineEdit(self.args.elf or "")
        b_elf = QtWidgets.QPushButton("...")
        b_elf.setMaximumWidth(30)
        b_elf.clicked.connect(self._pick_elf)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.e_elf)
        row.addWidget(b_elf)
        self.s_baud = QtWidgets.QSpinBox()
        self.s_baud.setRange(1200, 4000000)
        self.s_baud.setValue(self.args.baud)
        self.c_sim = QtWidgets.QCheckBox("Simulator (no hardware)")
        self.c_sim.setChecked(self.args.sim)
        self.b_conn = QtWidgets.QPushButton("Connect")
        self.b_conn.clicked.connect(self._toggle_connect)
        f.addRow("Port", self.e_port)
        f.addRow("ELF", row)
        f.addRow("Baud", self.s_baud)
        f.addRow(self.c_sim)
        f.addRow(self.b_conn)
        left.addWidget(g)

        g = QtWidgets.QGroupBox("Profile")
        f = QtWidgets.QFormLayout(g)
        self.c_kind = QtWidgets.QComboBox()
        for k, v in PROFILE_LABELS.items():
            self.c_kind.addItem(v, k)
        self.c_kind.setCurrentIndex(list(PROFILE_LABELS).index("trap"))
        self.c_kind.currentIndexChanged.connect(self._kind_changed)
        self.c_mode = QtWidgets.QComboBox()
        self.c_mode.addItem("Torque control  (reference = machine torque [Nm])", "torque")
        self.c_mode.addItem("Speed control  (reference = speed [rpm])", "speed")
        self.c_mode.currentIndexChanged.connect(self._kind_changed)
        f.addRow("Kind", self.c_kind)
        f.addRow("Mode", self.c_mode)
        self.fields = {}
        self.rows = {}
        for key, label, unit, lo, hi, step, dec, kinds in PARAMS:
            sp = QtWidgets.QDoubleSpinBox()
            sp.setRange(lo, hi)
            sp.setSingleStep(step)
            sp.setDecimals(dec)
            if unit:
                sp.setSuffix(" " + unit)
            sp.valueChanged.connect(self._preview)
            lab = QtWidgets.QLabel(label)
            f.addRow(lab, sp)
            self.fields[key] = sp
            self.rows[key] = (lab, sp, kinds)
        self.fields["torque_limit_nm"].setValue(0.31)
        self.fields["load_max_nm"].setValue(0.31)
        self.fields["speed_limit_rpm"].setValue(6000)
        self.fields["blend_rpm"].setValue(100)
        left.addWidget(g)

        row = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton("Load...")
        b.clicked.connect(self._load)
        row.addWidget(b)
        b = QtWidgets.QPushButton("Save...")
        b.clicked.connect(self._save)
        row.addWidget(b)
        left.addLayout(row)

        row = QtWidgets.QHBoxLayout()
        self.b_start = QtWidgets.QPushButton("START")
        self.b_start.setStyleSheet("background:#2e7d32;color:white;font-weight:bold;padding:8px")
        self.b_start.clicked.connect(self._start)
        self.b_stop = QtWidgets.QPushButton("STOP (coast)")
        self.b_stop.setStyleSheet("background:#c62828;color:white;font-weight:bold;padding:8px")
        self.b_stop.clicked.connect(self._stop)
        row.addWidget(self.b_start)
        row.addWidget(self.b_stop)
        left.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton("Clear fault")
        b.clicked.connect(lambda: self.link and self.link.clear_fault())
        row.addWidget(b)
        self.b_pause = QtWidgets.QPushButton("Pause plot")
        self.b_pause.setCheckable(True)
        self.b_pause.toggled.connect(lambda v: setattr(self, "paused", v))
        row.addWidget(self.b_pause)
        left.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton("Record CSV...")
        b.clicked.connect(self._record)
        row.addWidget(b)
        self.s_win = QtWidgets.QSpinBox()
        self.s_win.setRange(5, 3600)
        self.s_win.setValue(60)
        self.s_win.setSuffix(" s window")
        self.s_win.valueChanged.connect(lambda v: setattr(self, "win_s", float(v)))
        row.addWidget(self.s_win)
        left.addLayout(row)
        self.c_dut = QtWidgets.QCheckBox("Show DUT convention (torque / power the DUT delivers)")
        self.c_dut.setChecked(True)
        left.addWidget(self.c_dut)
        self.status = QtWidgets.QLabel("disconnected")
        self.status.setWordWrap(True)
        left.addWidget(self.status)
        left.addStretch(1)

        right = QtWidgets.QVBoxLayout()
        root.addLayout(right, 1)
        tiles = QtWidgets.QGridLayout()
        right.addLayout(tiles)
        specs = [("t", "Torque", "Nm"), ("n", "Speed", "rpm"), ("p", "Mechanical power", "W"),
                 ("pe", "Electrical power (dyno inverter)", "W"), ("q", "Quadrant (dyno machine)", ""),
                 ("v", "Bus voltage / Iq", ""), ("s", "State", "")]
        self.val = {}
        for i, (k, t, u) in enumerate(specs):
            box, lab = big_label(t, u)
            self.val[k] = (box, lab)
            tiles.addWidget(box, i // 4, i % 4)

        self.plots = []
        pg.setConfigOptions(antialias=False, background="w", foreground="k")
        gl = pg.GraphicsLayoutWidget()
        right.addWidget(gl, 1)
        p1 = gl.addPlot(row=0, col=0)
        p1.setLabel("left", "Torque", "Nm")
        p1.showGrid(x=True, y=True)
        p1.addLegend()
        self.c_tq = p1.plot(pen=pg.mkPen("b", width=2), name="torque")
        self.c_ref_t = p1.plot(pen=pg.mkPen("r", style=QtCore.Qt.DashLine), name="reference")
        p2 = gl.addPlot(row=1, col=0)
        p2.setLabel("left", "Speed", "rpm")
        p2.showGrid(x=True, y=True)
        p2.addLegend()
        p2.setXLink(p1)
        self.c_sp = p2.plot(pen=pg.mkPen("g", width=2), name="speed")
        self.c_ref_s = p2.plot(pen=pg.mkPen("r", style=QtCore.Qt.DashLine), name="reference")
        p3 = gl.addPlot(row=2, col=0)
        p3.setLabel("left", "Power", "W")
        p3.setLabel("bottom", "time", "s")
        p3.showGrid(x=True, y=True)
        p3.addLegend()
        p3.setXLink(p1)
        self.c_pw = p3.plot(pen=pg.mkPen("m", width=2), name="mechanical")
        self.c_pe = p3.plot(pen=pg.mkPen((255, 140, 0), width=1), name="electrical")
        self.plots = (p1, p2, p3)
        pv = gl.addPlot(row=3, col=0)
        pv.showGrid(x=True, y=True)
        self.pv = pv
        self.c_pv = pv.plot(pen=pg.mkPen("k", width=2))
        gl.ci.layout.setRowStretchFactor(3, 1)

    # ---------------------------------------------------------------- helpers
    def _msg(self, text):
        self.status.setText(text)

    def _pick_elf(self):
        p, _ = QtWidgets.QFileDialog.getOpenFileName(self, "ELF", "", "ELF (*.elf);;all (*)")
        if p:
            self.e_elf.setText(p)

    def _kind(self):
        return self.c_kind.currentData()

    def _kind_changed(self, *_):
        k = self._kind()
        loads = k in ("fan", "constload", "angle")
        self.c_mode.setEnabled(not loads)
        for key, (lab, sp, kinds) in self.rows.items():
            vis = k in kinds
            lab.setVisible(vis)
            sp.setVisible(vis)
        unit = "rpm" if (self.c_mode.currentData() == "speed" and not loads) else "Nm"
        for key in ("level", "low", "high"):
            self.fields[key].setSuffix(" " + unit)
        self._preview()

    def _from_ui(self) -> Profile:
        g = {k: sp.value() for k, sp in self.fields.items()}
        p = Profile(mode=self.c_mode.currentData(), kind=self._kind())
        for k in ("level", "low", "high", "t_delay", "t_rise", "t_high", "t_fall", "t_low", "t0", "fan_k",
                  "angle_offset_deg", "blend_rpm", "load_max_nm", "torque_limit_nm", "torque_slew_nmps", "speed_limit_rpm"):
            setattr(p, k, g[k])
        p.repeat = int(g["repeat"])
        p.amp = [g["amp0"], g["amp1"], g["amp2"]]
        p.ph = [g["ph0"], g["ph1"], g["ph2"]]
        return p

    def _to_ui(self, p: Profile):
        self.c_kind.setCurrentIndex(list(PROFILE_LABELS).index(p.kind))
        self.c_mode.setCurrentIndex(0 if p.mode == "torque" else 1)
        for k in ("level", "low", "high", "t_delay", "t_rise", "t_high", "t_fall", "t_low", "repeat", "t0", "fan_k",
                  "angle_offset_deg", "blend_rpm", "load_max_nm", "torque_limit_nm", "torque_slew_nmps", "speed_limit_rpm"):
            self.fields[k].setValue(float(getattr(p, k)))
        for h in range(3):
            self.fields[f"amp{h}"].setValue(p.amp[h])
            self.fields[f"ph{h}"].setValue(p.ph[h])
        self._kind_changed()

    def _preview(self, *_):
        if not hasattr(self, "c_pv"):
            return                                  # called while the window is still being built
        try:
            xl, yl, x, y = self._from_ui().preview()
        except Exception:  # noqa: BLE001
            return
        self.pv.setLabel("bottom", xl)
        self.pv.setLabel("left", yl)
        self.pv.setTitle("Profile preview", size="9pt")
        self.c_pv.setData(x, y)

    def _load(self):
        p, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Load profile", "", "JSON (*.json)")
        if p:
            try:
                self._to_ui(Profile.load(p))
            except Exception as e:  # noqa: BLE001
                self._msg(f"load failed: {e}")

    def _save(self):
        p, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Save profile", "profile.json", "JSON (*.json)")
        if p:
            self._from_ui().save(p)

    def _record(self):
        if self.log:
            self.log.close()
            self.log = None
            self._msg("recording stopped")
            return
        p, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Record CSV", "dyno_log.csv", "CSV (*.csv)")
        if p:
            self.log = CsvLog(p)
            self._msg(f"recording to {p} (click again to stop)")

    # ---------------------------------------------------------------- link
    def _toggle_connect(self):
        if self.link:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        try:
            self.link = open_link(self.e_port.text() or None, self.e_elf.text() or None, self.s_baud.value(), self.args.motor,
                                  self.c_sim.isChecked())
        except Exception as e:  # noqa: BLE001
            self._msg(f"connection failed: {e}")
            self.link = None
            return
        self.b_conn.setText("Disconnect")
        self._msg("connected")
        self.timer.start(50)

    def _disconnect(self):
        self.timer.stop()
        if self.link:
            self._stop()
            self.link.close()
        self.link = None
        self.b_conn.setText("Connect")
        self._msg("disconnected")

    def _start(self):
        if not self.link:
            self._msg("not connected")
            return
        try:
            p = self._from_ui()
            self.link.apply(p)
            for v in self.buf.values():
                v.clear()
            self.link.start()
            self.running = True
            self._msg("running")
        except Exception as e:  # noqa: BLE001
            self._msg(f"start failed: {e}")

    def _stop(self):
        if self.link:
            try:
                self.link.stop()
            except Exception as e:  # noqa: BLE001
                self._msg(f"stop failed: {e}")
        self.running = False

    def _poll(self):
        try:
            d = self.link.sample()
        except Exception as e:  # noqa: BLE001
            self._msg(f"communication error: {e}")
            return
        if self.log:
            self.log.add(d)
        sgn = 1.0 if self.c_dut.isChecked() else -1.0       # DUT convention = minus the machine's
        sgn_t = -sgn
        tq = sgn_t * d["dyno.torqueNm"]
        pw = sgn_t * d["dyno.powerW"]
        ref = d["dyno.refOut"]
        torque_ref_mode = self._from_ui().torque_mode
        t = d["t"]
        b = self.buf
        b["t"].append(t)
        b["torque"].append(tq)
        b["speed"].append(d["dyno.speedRpm"])
        b["power"].append(pw)
        b["elec"].append(d["dyno.elecPowerW"])
        b["ref"].append(ref)
        while b["t"] and t - b["t"][0] > self.win_s:
            for v in b.values():
                v.popleft()
        self.val["t"][1].setText(f"{tq:+.4f}")
        self.val["n"][1].setText(f"{d['dyno.speedRpm']:+.1f}")
        self.val["p"][1].setText(f"{pw:+.2f}")
        self.val["pe"][1].setText(f"{d['dyno.elecPowerW']:+.2f}")
        self.val["q"][1].setText("Q%d" % d["dyno.quadrant"] if d["dyno.quadrant"] else "-")
        self.val["v"][1].setText(f"{d['meas.vdc']:.1f} V / {d['meas.idq.q']:+.2f} A")
        self.val["s"][1].setText(d["state_name"])
        regen = " | REGEN LIMITED" if d.get("dyno.regenLimited") else ""
        if self.link.faulted(d):
            self.val["s"][1].setStyleSheet("color:red")
            self._msg(f"FAULT sys.faults=0x{int(d['sys.faults']):04X} dyno.fault={int(d['dyno.fault'])}")
        else:
            self.val["s"][1].setStyleSheet("")
            if self.running:
                self._msg(f"running  phase={int(d['dyno.phase'])} cycles={int(d['dyno.cycles'])}  t={d['dyno.tProfile']:.1f}s{regen}")
        if self.running and self._from_ui().kind == "trap" and self._from_ui().repeat and self.link.done(d):
            self._stop()
            self._msg("profile finished")
        if self.paused:
            return
        ts = list(b["t"])
        self.c_tq.setData(ts, list(b["torque"]))
        # the reference is a machine torque in torque mode (shown in the selected convention), a speed in speed mode
        self.c_ref_t.setData(ts, [sgn_t * r for r in b["ref"]] if torque_ref_mode else [])
        self.c_sp.setData(ts, list(b["speed"]))
        self.c_ref_s.setData(ts, [] if torque_ref_mode else list(b["ref"]))
        self.c_pw.setData(ts, list(b["power"]))
        self.c_pe.setData(ts, list(b["elec"]))

    def closeEvent(self, e):
        self._disconnect()
        if self.log:
            self.log.close()
        e.accept()


def main():
    ap = argparse.ArgumentParser(description="miniDyno GUI (same options as dyno_cli.py)")
    add_connection_args(ap)
    add_profile_args(ap)
    ap.add_argument("--autostart", action="store_true", help="connect and start the profile right away")
    a = ap.parse_args()
    app = QtWidgets.QApplication(sys.argv[:1])
    w = Win(a)
    w.resize(1400, 900)
    w.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
