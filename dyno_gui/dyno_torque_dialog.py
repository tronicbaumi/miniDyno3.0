"""dyno_torque_dialog.py -- Settings > Torque sensor...: connect the Magtrol TS torque sensor (USB CDC port), its live
values, sign, filter / speed settings, tare, B.I.T.E. and encoder zero (dyno_torque.py does the talking)."""
from PyQt5 import QtCore, QtGui, QtWidgets

import dyno_torque as ts
from dyno_core import list_serial_ports
from dyno_torque import SIM_PORT


class TorqueSensorDialog(QtWidgets.QDialog):
    """'win' (the main window) owns the sensor: win.ts, win.ts_connect(port), win.ts_disconnect(), win.ts_sign."""

    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.setWindowTitle("Torque sensor (Magtrol TS)")
        self.setMinimumWidth(600)
        v = QtWidgets.QVBoxLayout(self)

        # ---- connection ----
        g = QtWidgets.QGroupBox("Connection")
        f = QtWidgets.QFormLayout(g)
        self.c_port = QtWidgets.QComboBox()
        b_ref = QtWidgets.QPushButton("Refresh")
        b_ref.setAutoDefault(False)
        b_ref.clicked.connect(self._fill_ports)
        self.b_conn = QtWidgets.QPushButton("Connect")
        self.b_conn.setAutoDefault(False)
        self.b_conn.clicked.connect(self._toggle)
        self.c_baud = QtWidgets.QComboBox()
        self.c_baud.setEditable(True)                   # any rate can be typed in
        self.c_baud.setValidator(QtGui.QIntValidator(300, 12000000, self))
        for b in ts.BAUD_RATES:
            self.c_baud.addItem(f"{b}" + ("  (default)" if b == ts.TS_BAUD else ""), b)
        self.c_baud.setCurrentText(str(win.ts_baud))
        self.c_baud.setToolTip(f"Baud rate of the sensor's COM port - the manual gives {ts.TS_BAUD} (8N1, no handshake)")
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.c_port, 1)
        row.addWidget(b_ref)
        row.addWidget(self.b_conn)
        f.addRow("Port", row)
        brow = QtWidgets.QHBoxLayout()
        brow.addWidget(self.c_baud)
        brow.addStretch(1)
        f.addRow("Baud rate", brow)
        self.l_info = QtWidgets.QLabel("")
        self.l_info.setWordWrap(True)
        self.l_info.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        f.addRow(self.l_info)
        v.addWidget(g)

        # ---- live values ----
        g = QtWidgets.QGroupBox("Live")
        f = QtWidgets.QFormLayout(g)
        self.l_live = QtWidgets.QLabel("--")
        f2 = self.l_live.font()
        f2.setPointSize(11)
        f2.setBold(True)
        self.l_live.setFont(f2)
        f.addRow("Sensor", self.l_live)
        self.l_cmp = QtWidgets.QLabel("--")
        f.addRow("Dyno estimate", self.l_cmp)
        self.c_sign = QtWidgets.QComboBox()
        self.c_sign.addItem("as measured  (sensor + = machine torque +)", 1)
        self.c_sign.addItem("inverted  (sensor + = machine torque -)", -1)
        self.c_sign.setCurrentIndex(0 if win.ts_sign > 0 else 1)
        self.c_sign.setToolTip("Sign of the sensor torque in the GUI (only here, nothing is written to the sensor). "
                               "Set it so that 'Torque sensor' and the dyno torque estimate (Kt x iq) agree in sign - "
                               "it depends on which shaft end of the sensor the dyno is coupled to.")
        self.c_sign.currentIndexChanged.connect(lambda _i: self.win.ts_set_sign(self.c_sign.currentData()))
        f.addRow("Torque sign", self.c_sign)
        v.addWidget(g)

        # ---- settings in the sensor ----
        g = QtWidgets.QGroupBox("Sensor settings (written to the sensor)")
        f = QtWidgets.QFormLayout(g)
        self.c_set = {}
        for key, label in (("filter", "Torque filter (-3 dB)"), ("speed", "Speed method"),
                           ("gatetime", "Gate time (gated method)"), ("speed_sign", "Speed sign")):
            cb = QtWidgets.QComboBox()
            for k, text in ts.SETTINGS[key][1].items():
                cb.addItem(text, k)
            cb.activated.connect(lambda _i, key=key: self._set(key))
            f.addRow(label, cb)
            self.c_set[key] = cb
        self.c_set["speed_sign"].setToolTip("absolute value: the speed is always >= 0 (factory setting); signed: + / - "
                                            "with the direction of rotation")
        v.addWidget(g)

        # ---- functions ----
        g = QtWidgets.QGroupBox("Functions")
        grid = QtWidgets.QGridLayout(g)
        self.b_fn = []
        for i, (text, tip, fn) in enumerate((
                ("Tare", "FUNC:TARE SET - the present torque becomes 0 (RAM: back to the saved zero at power off)",
                 lambda: self._func("tare", "SET")),
                ("Save tare (NVM)", "FUNC:TARE SAVE - keep the tare in the non-volatile memory of the sensor",
                 lambda: self._func("save tare", "SAVE")),
                ("Reset tare", "FUNC:TARE RESET - back to the calibrated zero of the sensor",
                 lambda: self._func("reset tare", "RESET")),
                ("B.I.T.E. test...", "FUNC:BITE - built-in test: output 0 for 5.5 s, then +60 % of the rated torque for "
                                     "5 s.  Only without torque on the shaft.", self._bite),
                ("Encoder: angle 0 here", "FUNC:QUADRESET ZERO - the encoder position is 0 at the present angle",
                 lambda: self._func("encoder zero", False)),
                ("Encoder: 0 at the index", "FUNC:QUADRESET INDEX - the encoder position becomes 0 at the next index pulse",
                 lambda: self._func("encoder zero at index", True)))):
            b = QtWidgets.QPushButton(text)
            b.setAutoDefault(False)
            b.setToolTip(tip)
            b.clicked.connect(lambda _=False, fn=fn: fn())
            grid.addWidget(b, i // 3, i % 3)
            self.b_fn.append(b)
        v.addWidget(g)

        note = QtWidgets.QLabel(
            "The USB does not power the sensor: it needs 12 ... 32 V DC (24 V) on the M12 8-pole connector. "
            "Overload: max. dynamic torque 200 % of the rated torque, 300 % static without damage.")
        note.setWordWrap(True)
        note.setStyleSheet("color:#555")
        v.addWidget(note)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(110)
        v.addWidget(self.log)
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Close)
        bb.rejected.connect(self.close)
        v.addWidget(bb)

        self._fill_ports()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._live)
        self.timer.start(200)
        self.refresh()

    # ---------------------------------------------------------------- connection
    def _fill_ports(self):
        keep = self.win.ts.port if self.win.ts else (self.c_port.currentData() or self.win.ts_port)
        self.c_port.clear()
        magtrol = ts.list_sensor_ports()
        for dev, desc in magtrol:
            self.c_port.addItem(desc, dev)
        known = {dev for dev, _ in magtrol}
        for dev, desc in list_serial_ports():
            if dev not in known:
                self.c_port.addItem(desc if dev in desc else f"{dev}  -  {desc}", dev)
        self.c_port.addItem("Simulator (no hardware)", SIM_PORT)
        i = self.c_port.findData(keep) if keep else -1
        self.c_port.setCurrentIndex(max(0, i))

    def _toggle(self):
        if self.win.ts:
            self.win.ts_disconnect()
            self._say("disconnected")
        else:
            port = self.c_port.currentData()
            baud = self._baud()
            if baud is None:
                self._say("baud rate: enter a number (e.g. 921600)")
                return
            QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
            try:
                err = self.win.ts_connect(port, baud)
            finally:
                QtWidgets.QApplication.restoreOverrideCursor()
            self._say(err or f"connected: {self.win.ts.describe()}")
        self.refresh()

    def _baud(self):
        """the baud rate of the combo (a list entry or a typed number), None if it is no number"""
        text = self.c_baud.currentText().split()[0] if self.c_baud.currentText().strip() else ""
        try:
            b = int(text)
        except ValueError:
            return None
        return b if b > 0 else None

    def refresh(self):
        """the widgets from the sensor state (connected or not, its settings)"""
        s = self.win.ts
        self.b_conn.setText("Disconnect" if s else "Connect")
        self.c_port.setEnabled(s is None)
        self.c_baud.setEnabled(s is None)               # a new rate applies at the next connect
        if s is not None:
            self.c_baud.setCurrentText(str(s.baud))
        for w in list(self.c_set.values()) + self.b_fn:
            w.setEnabled(s is not None)
        if s is None:
            self.l_info.setText("not connected")
            self.l_info.setStyleSheet("color:#c62828")
            return
        self.l_info.setText(s.describe())
        self.l_info.setStyleSheet("color:#2e7d32")
        for key, cb in self.c_set.items():
            val = s.settings.get(key)
            cb.blockSignals(True)
            i = cb.findData(val)
            if i < 0:
                cb.setCurrentIndex(-1)                  # not read (older sensor firmware)
            else:
                cb.setCurrentIndex(i)
            cb.blockSignals(False)

    # ---------------------------------------------------------------- live values
    def _live(self):
        s = self.win.ts
        if s is None:
            self.l_live.setText("--")
            self.l_cmp.setText("--")
            return
        d = self.win.ts_value()
        if d is None:
            self.l_live.setText(f"no data: {s.error or 'waiting'}")
            self.l_live.setStyleSheet("color:#c62828")
        else:
            tail = "\nB.I.T.E. running - not the shaft torque" if d["bite"] else f"    {d['power']:+.2f} W"
            self.l_live.setText(f"{d['torque']:+.4f} Nm    {d['speed']:+.1f} rpm    {d['angle']:.2f} deg{tail}")
            self.l_live.setStyleSheet("color:#e65100" if d["bite"] else "")
        last = self.win.link.last if self.win.link else None
        if last:
            self.l_cmp.setText(f"{last.get('dyno.torqueNm', 0.0):+.4f} Nm  (Kt x iq)    "
                               f"{last.get('dyno.speedRpm', 0.0):+.1f} rpm    machine convention")
        else:
            self.l_cmp.setText("dyno not connected")

    # ---------------------------------------------------------------- settings / functions
    def _say(self, text):
        self.log.appendPlainText(text)

    def _set(self, key):
        s = self.win.ts
        cb = self.c_set[key]
        if s is None or cb.currentData() is None:
            return
        try:
            s.set(key, cb.currentData())
            self._say(f"{ts.SETTINGS[key][0]} {cb.currentData()}  ({cb.currentText()}): OK")
        except Exception as e:  # noqa: BLE001
            self._say(f"{ts.SETTINGS[key][0]}: {e}")
        self.refresh()

    def _func(self, what, arg):
        s = self.win.ts
        if s is None:
            return
        try:
            if isinstance(arg, bool):
                s.encoder_zero(at_index=arg)
            else:
                s.tare(arg)
            self._say(f"{what}: OK")
        except Exception as e:  # noqa: BLE001
            self._say(f"{what}: {e}")

    def _bite(self):
        s = self.win.ts
        if s is None:
            return
        if QtWidgets.QMessageBox.question(
                self, "B.I.T.E.", "Built-in test of the sensor: the output is 0 for 5.5 s, then +60 % of the rated "
                "torque for 5 s - it is NOT the shaft torque during these 10.5 s.\n\nOnly without torque on the shaft. "
                "Start?") != QtWidgets.QMessageBox.Yes:
            return
        try:
            s.bite()
            self._say("B.I.T.E. started (10.5 s)")
        except Exception as e:  # noqa: BLE001
            self._say(f"B.I.T.E.: {e}")

    def closeEvent(self, e):
        self.timer.stop()
        super().closeEvent(e)

    def showEvent(self, e):
        self.timer.start(200)
        self.refresh()
        super().showEvent(e)
