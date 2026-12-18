"""dyno_tune_dialog.py -- window of the controller auto tuning (logic in dyno_tune.py)."""
from PyQt5 import QtCore, QtWidgets             # before pyqtgraph: it uses the Qt binding imported first (else PySide6)
import pyqtgraph as pg  # noqa: E402

from dyno_core import SimLink
from dyno_tune import LOOPS, Aborted, HilBackend, SimBackend, config_lines, tune


class TuneThread(QtCore.QThread):
    log = QtCore.pyqtSignal(str)
    result = QtCore.pyqtSignal(object)
    done = QtCore.pyqtSignal(str)

    def __init__(self, backend, keys, steps, trials, parent=None):
        super().__init__(parent)
        self.backend, self.keys, self.steps, self.trials = backend, keys, steps, trials
        backend.cancelled = self.isInterruptionRequested

    def run(self):
        try:
            self.backend.check(self.keys)
            tune(self.backend, self.keys, self.steps, self.trials, self.log.emit, self.result.emit)
            msg = "finished"
        except Aborted:
            msg = "aborted"
        except Exception as e:  # noqa: BLE001
            msg = f"stopped: {e}"
        self.done.emit(msg + " - motor stopped, original gains restored")


class TuneDialog(QtWidgets.QDialog):
    def __init__(self, link, parent=None):
        super().__init__(parent)
        self.sim = isinstance(link, SimLink)
        self.backend = SimBackend() if self.sim else HilBackend(link)
        self.thread = None
        self.results = {}
        self.setWindowTitle("Controller auto tuning" + (" (simulated motor)" if self.sim else ""))
        self.resize(1100, 720)
        root = QtWidgets.QHBoxLayout(self)
        left = QtWidgets.QVBoxLayout()
        root.addLayout(left, 0)

        g = QtWidgets.QGroupBox("Controllers and step size")
        f = QtWidgets.QFormLayout(g)
        self.checks, self.steps = {}, {}
        for key, loop in LOOPS.items():
            c = QtWidgets.QCheckBox(loop.label)
            c.setChecked(True)
            s = QtWidgets.QDoubleSpinBox()
            s.setRange(0.2 if loop.unit == "A" else 50, loop.step_max)
            s.setSingleStep(0.1 if loop.unit == "A" else 50)
            s.setValue(loop.step)
            s.setSuffix(" " + loop.unit)
            f.addRow(c, s)
            self.checks[key], self.steps[key] = c, s
        self.s_trials = QtWidgets.QSpinBox()
        self.s_trials.setRange(3, 60)
        self.s_trials.setValue(20)
        f.addRow("Max. trials per controller", self.s_trials)
        left.addWidget(g)

        w = QtWidgets.QLabel("The motor energises and turns. The DUT must be unpowered and free to turn, with nothing "
                             "touching the shaft.")
        w.setWordWrap(True)
        w.setMaximumWidth(340)
        w.setStyleSheet("color:#c62828;font-weight:bold")
        left.addWidget(w)

        row = QtWidgets.QHBoxLayout()
        self.b_start = QtWidgets.QPushButton("Start tuning")
        self.b_start.clicked.connect(self._start)
        self.b_abort = QtWidgets.QPushButton("ABORT")
        self.b_abort.setStyleSheet("background:#c62828;color:white;font-weight:bold;padding:6px")
        self.b_abort.clicked.connect(self._abort)
        self.b_abort.setEnabled(False)
        row.addWidget(self.b_start)
        row.addWidget(self.b_abort)
        left.addLayout(row)

        self.status = QtWidgets.QLabel("ready")
        self.status.setWordWrap(True)
        self.status.setMaximumWidth(340)
        left.addWidget(self.status)
        self.t_log = QtWidgets.QPlainTextEdit()
        self.t_log.setReadOnly(True)
        self.t_log.setLineWrapMode(QtWidgets.QPlainTextEdit.NoWrap)
        self.t_log.setMinimumWidth(340)
        left.addWidget(self.t_log, 1)

        right = QtWidgets.QVBoxLayout()
        root.addLayout(right, 1)
        self.tabs = QtWidgets.QTabWidget()
        right.addWidget(self.tabs, 1)
        self.t_cfg = QtWidgets.QPlainTextEdit()
        self.t_cfg.setReadOnly(True)
        self.t_cfg.setMaximumHeight(120)
        right.addWidget(QtWidgets.QLabel("Tuned gains for mcf/mcf_config_m1.h (permanent after rebuild and flash):"))
        right.addWidget(self.t_cfg)
        self.b_apply = QtWidgets.QPushButton("Apply tuned gains to the target (RAM, lost at reset)")
        self.b_apply.setEnabled(False)
        self.b_apply.clicked.connect(self._apply)
        right.addWidget(self.b_apply)

    def _start(self):
        keys = [k for k, c in self.checks.items() if c.isChecked()]
        if not keys:
            self.status.setText("select at least one controller")
            return
        if not self.sim and QtWidgets.QMessageBox.warning(
                self, "Start auto tuning", "The motor will energise and turn.\n\nIs the DUT unpowered and the shaft free?",
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No) != QtWidgets.QMessageBox.Yes:
            return
        self.results.clear()
        self.tabs.clear()
        self.t_log.clear()
        self.t_cfg.clear()
        self._busy(True)
        self.status.setText("tuning...")
        self.thread = TuneThread(self.backend, keys, {k: s.value() for k, s in self.steps.items()},
                                 self.s_trials.value(), self)
        self.thread.log.connect(self.t_log.appendPlainText)
        self.thread.result.connect(self._result)
        self.thread.done.connect(self._done)
        self.thread.start()

    def _busy(self, on):
        self.b_start.setEnabled(not on)
        self.b_abort.setEnabled(on)
        self.b_apply.setEnabled(not on and bool(self.results))

    def _abort(self):
        if self.thread:
            self.status.setText("aborting...")
            self.thread.requestInterruption()

    def _result(self, r):
        self.results[r.loop.key] = r
        p = pg.PlotWidget(background="w")
        p.addLegend()
        p.showGrid(x=True, y=True)
        p.setLabel("bottom", "time after the step", "s")
        p.setLabel("left", f"{r.loop.label} [{r.loop.unit}]")
        p.plot(r.after.t, r.after.ref, pen=pg.mkPen("k", style=QtCore.Qt.DashLine), name="reference")
        p.plot(r.before.t, r.before.meas, pen=pg.mkPen("#999999", width=2), name="before")
        p.plot(r.after.t, r.after.meas, pen=pg.mkPen("#1f77b4", width=2), name="tuned")
        page = QtWidgets.QWidget()
        lay = QtWidgets.QVBoxLayout(page)
        lay.addWidget(p, 1)
        lay.addWidget(QtWidgets.QLabel(
            f"before: kp={r.kp0:.5g}  ki={r.ki0:.5g}   {r.before.text()}\n"
            f"tuned:   kp={r.kp:.5g}  ki={r.ki:.5g}   {r.after.text()}"))
        self.tabs.addTab(page, r.loop.label)
        self.t_cfg.appendPlainText(config_lines(r))

    def _done(self, msg):
        self.thread.wait()
        self.thread = None
        self._busy(False)
        self.status.setText(msg)

    def _apply(self):
        try:
            for r in self.results.values():
                self.backend.write_gains(r.loop, r.kp, r.ki)
        except Exception as e:  # noqa: BLE001
            self.status.setText(f"apply failed: {e}")
            return
        self.status.setText("tuned gains written to the target")

    def done(self, code):
        """Close / Escape: stop a running tuning first (the thread stops the motor)."""
        if self.thread:
            self.thread.requestInterruption()
            self.thread.wait()
        super().done(code)
