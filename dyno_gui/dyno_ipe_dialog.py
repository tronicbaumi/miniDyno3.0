"""dyno_ipe_dialog.py -- Settings > Program boot loader (MPLAB IPE)...: first installation / recovery of the dsPIC33A
with a programmer (dyno_ipe.py does the work: unified hex, ipecmd)."""
import os
import tempfile

from PyQt5 import QtCore, QtWidgets

import dyno_boot
import dyno_ipe


class IpeThread(QtCore.QThread):
    log = QtCore.pyqtSignal(str)
    done = QtCore.pyqtSignal(bool, str)

    def __init__(self, cmd, cwd, parent=None):
        super().__init__(parent)
        self.cmd, self.cwd = cmd, cwd

    def run(self):
        try:
            ok, msg = dyno_ipe.run_ipecmd(self.cmd, self.cwd, self.log.emit)
            self.done.emit(ok, msg)
        except Exception as e:  # noqa: BLE001 - reported in the dialog
            self.done.emit(False, str(e))


def _file_row(edit, pick):
    b = QtWidgets.QPushButton("...")
    b.setMaximumWidth(30)
    b.setAutoDefault(False)
    b.clicked.connect(pick)
    row = QtWidgets.QHBoxLayout()
    row.addWidget(edit, 1)
    row.addWidget(b)
    return row


class IpeDialog(QtWidgets.QDialog):
    """'win' (the main window): settings, fw_take_link() before programming, fw_updated() to connect afterwards."""

    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.thread = None
        self.info = None                            # dyno_boot.ImageInfo of the application image
        self.boot_ok = False
        self.reconnect = None                       # (port, baud) to connect again after programming
        st = win.settings
        self.setWindowTitle("Program boot loader (MPLAB X IPE)")
        self.setMinimumWidth(720)
        v = QtWidgets.QVBoxLayout(self)
        f = QtWidgets.QFormLayout()
        v.addLayout(f)

        self.e_ipe = QtWidgets.QLineEdit(st.value("ipe/ipecmd", "") or dyno_ipe.find_ipecmd() or "")
        self.e_ipe.setPlaceholderText("ipecmd.exe of MPLAB X IPE not found")
        self.e_ipe.editingFinished.connect(self._check)
        f.addRow("ipecmd", _file_row(self.e_ipe, self._pick_ipe))

        self.e_boot = QtWidgets.QLineEdit(st.value("ipe/boot_hex", "") or dyno_ipe.DEFAULT_BOOT_HEX)
        self.e_boot.editingFinished.connect(self._check)
        f.addRow("Boot loader hex", _file_row(self.e_boot, self._pick_boot))
        self.l_boot = QtWidgets.QLabel("")
        self.l_boot.setWordWrap(True)
        f.addRow("", self.l_boot)

        self.c_app = QtWidgets.QCheckBox("Program the dyno firmware too (boot loader + application as one hex)")
        self.c_app.setChecked(st.value("ipe/with_app", True, type=bool))
        self.c_app.setToolTip("Unticked: only the boot loader - the board then waits in the boot loader (LED1) for "
                              "File > Firmware update")
        self.c_app.toggled.connect(self._check)
        f.addRow("", self.c_app)
        self.e_img = QtWidgets.QLineEdit(st.value("fw_image", "") or dyno_boot.DEFAULT_IMAGE)
        self.e_img.editingFinished.connect(self._check)
        self.w_img = QtWidgets.QWidget()
        self.w_img.setLayout(_file_row(self.e_img, self._pick_img))
        self.w_img.layout().setContentsMargins(0, 0, 0, 0)
        f.addRow("Application image", self.w_img)
        self.l_img = QtWidgets.QLabel("")
        self.l_img.setWordWrap(True)
        f.addRow("", self.l_img)

        self.c_tool = QtWidgets.QComboBox()
        for k, (label, _) in dyno_ipe.TOOLS.items():
            self.c_tool.addItem(f"{label}  [{k}]", k)
        self.c_tool.setCurrentIndex(max(0, self.c_tool.findData(st.value("ipe/tool", "PKOB4"))))
        self.c_tool.currentIndexChanged.connect(self._tool_changed)
        self.e_serial = QtWidgets.QLineEdit(st.value("ipe/serial", ""))
        self.e_serial.setPlaceholderText("optional: serial number of the programmer (first one found if empty)")
        self.e_serial.setToolTip("-TS<serial>, e.g. BUR214930032 - needed only with more than one programmer "
                                 "attached")
        trow = QtWidgets.QHBoxLayout()
        trow.addWidget(self.c_tool)
        trow.addWidget(self.e_serial, 1)
        f.addRow("Programmer", trow)
        self.e_dev = QtWidgets.QLineEdit(st.value("ipe/device", dyno_ipe.DEVICE))
        self.e_dev.setToolTip("ipecmd part name (-P): dsPIC33AK512MC510 of dyno_hurst300.X")
        self.c_dfp = QtWidgets.QComboBox()
        self.c_tp = QtWidgets.QComboBox()
        prow = QtWidgets.QHBoxLayout()
        prow.addWidget(self.e_dev)
        prow.addWidget(QtWidgets.QLabel("Device pack"))
        prow.addWidget(self.c_dfp)
        prow.addWidget(QtWidgets.QLabel("Tool pack"))
        prow.addWidget(self.c_tp)
        prow.addStretch(1)
        f.addRow("Device", prow)
        self._fill_packs()

        note = QtWidgets.QLabel(
            "First installation or recovery only: <b>the chip is erased</b>, then the boot loader (and the dyno firmware) "
            "is programmed with the programmer. Later updates go over the X2Cscope UART (File > Firmware update). "
            "Never program <i>dyno_hurst300.hex</i> on its own with a programmer - it would replace the boot loader's "
            "reset vector. With the firmware the board starts it at once and <b>aligns the encoder - the motor turns one "
            "revolution</b>; the GUI connects again afterwards.")
        note.setWordWrap(True)
        v.addWidget(note)
        self.bar = QtWidgets.QProgressBar()
        self.bar.setRange(0, 1)
        self.bar.setTextVisible(False)
        v.addWidget(self.bar)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMinimumHeight(200)
        v.addWidget(self.log, 1)
        bb = QtWidgets.QHBoxLayout()
        bb.addStretch(1)
        self.b_go = QtWidgets.QPushButton("Program")
        self.b_go.setStyleSheet("font-weight:bold;padding:6px 14px")
        self.b_go.clicked.connect(self._go)
        self.b_close = QtWidgets.QPushButton("Close")
        self.b_close.clicked.connect(self.close)
        bb.addWidget(self.b_go)
        bb.addWidget(self.b_close)
        v.addLayout(bb)
        self._check()

    # ---------------------------------------------------------------- inputs
    def _pick(self, edit, title, filt):
        p, _ = QtWidgets.QFileDialog.getOpenFileName(self, title, os.path.dirname(edit.text()), filt)
        if p:
            edit.setText(os.path.normpath(p))
            self._check()

    def _pick_ipe(self):
        self._pick(self.e_ipe, "ipecmd of MPLAB X IPE", "ipecmd (ipecmd.exe);;all (*)")

    def _pick_boot(self):
        self._pick(self.e_boot, "Boot loader hex (bootloader.X)", "Intel hex (*.hex)")

    def _pick_img(self):
        self._pick(self.e_img, "Application update image", "MDFU update image (*.bin)")

    def _fill_packs(self):
        dfps = dyno_ipe.pack_versions(dyno_ipe.DFP_NAME)
        keep = self.win.settings.value("ipe/dfp", "") or dyno_ipe.DFP_DEFAULT
        self.c_dfp.clear()
        self.c_dfp.addItem("IPE default", "")
        for d in reversed(dfps):
            self.c_dfp.addItem(d, d)
        self.c_dfp.setCurrentIndex(max(0, self.c_dfp.findData(keep)))
        self._tool_changed()

    def _tool_changed(self, *_):
        tool = self.c_tool.currentData()
        vers = dyno_ipe.pack_versions(dyno_ipe.TOOLS[tool][1])
        saved = self.win.settings.value("ipe/toolpack", "") if tool == self.win.settings.value("ipe/tool", "PKOB4") else ""
        keep = saved if saved in vers else dyno_ipe.default_toolpack(tool)
        self.c_tp.clear()
        self.c_tp.addItem("IPE default", "")
        for t in reversed(vers):
            self.c_tp.addItem(t, t)
        self.c_tp.setCurrentIndex(max(0, self.c_tp.findData(keep)))

    def _check(self, *_):
        """check the files at once: the button only with everything usable"""
        ok_ipe = os.path.isfile(self.e_ipe.text().strip())
        self.e_ipe.setStyleSheet("" if ok_ipe else "color:#c62828")
        self.boot_ok = False
        try:
            self.l_boot.setText(dyno_ipe.check_boot_hex(self.e_boot.text().strip()))
            self.l_boot.setStyleSheet("color:#2e7d32")
            self.boot_ok = True
        except (OSError, ValueError, dyno_ipe.IpeError) as e:
            self.l_boot.setText(f"not usable: {e}")
            self.l_boot.setStyleSheet("color:#c62828")
        app = self.c_app.isChecked()
        self.w_img.setEnabled(app)
        self.info = None
        if app:
            try:
                self.info = dyno_boot.check_image(self.e_img.text().strip())
                self.l_img.setText(self.info.summary())
                self.l_img.setStyleSheet("color:#e65100" if self.info.warnings else "color:#2e7d32")
            except (OSError, ValueError) as e:
                self.l_img.setText(f"not usable: {e}")
                self.l_img.setStyleSheet("color:#c62828")
        else:
            self.l_img.setText("not programmed: the board waits in the boot loader (LED1) for File > Firmware update")
            self.l_img.setStyleSheet("color:#555")
        self.b_go.setEnabled(ok_ipe and self.boot_ok and (self.info is not None or not app) and self.thread is None)

    # ---------------------------------------------------------------- programming
    def _say(self, text):
        self.log.appendPlainText(text)

    def _go(self):
        self._check()
        if not self.b_go.isEnabled():
            return
        app = self.c_app.isChecked()
        tool = self.c_tool.currentData()
        what = "the boot loader and the dyno firmware" + (f" {self.info.version}" if self.info else "") if app else \
            "only the boot loader"
        warn = "".join(f"\n\nWARNING: {w}" for w in self.info.warnings) if self.info else ""
        if QtWidgets.QMessageBox.question(
                self, "Program boot loader", f"ERASE the {self.e_dev.text().strip()} and program {what} with the "
                f"{dyno_ipe.TOOLS[tool][0]}?" + ("\n\nThe motor turns once after the start (encoder alignment)." if app
                                                 else "") + warn) != QtWidgets.QMessageBox.Yes:
            return
        port, baud = self.win.link_port or self.win.port, self.win.baud
        try:
            link = self.win.fw_take_link()               # polling stops, run commands off; the chip is reset anyway
        except RuntimeError as e:
            self._say(f"not started: {e}")
            return
        if link is not None:
            try:
                link.close()
            except Exception:  # noqa: BLE001
                pass
        self.reconnect = (port, baud) if app else None
        work = tempfile.mkdtemp(prefix="dyno_ipe_")      # the unified hex and ipecmd's log files
        hex_path = os.path.join(work, "dyno_boot_unified.hex" if app else "bootloader.hex")
        self.log.clear()
        try:
            dyno_ipe.unified_hex(self.e_boot.text().strip(), open(self.info.path, "rb").read() if app else None, hex_path)
        except (OSError, dyno_ipe.IpeError) as e:
            self._say(f"FAILED: {e}")
            return
        self._say(f"{'unified hex (boot loader + application ' + self.info.version + ')' if app else 'boot loader hex'}: "
                  f"{hex_path}")
        self._store()
        cmd = dyno_ipe.ipecmd_command(self.e_ipe.text().strip(), hex_path, self.e_dev.text().strip(), tool,
                                      self.e_serial.text().strip(), self.c_dfp.currentData(), self.c_tp.currentData())
        self.bar.setRange(0, 0)                          # busy
        self.b_go.setEnabled(False)
        self.b_close.setEnabled(False)
        self.thread = IpeThread(cmd, work, self)
        self.thread.log.connect(self._say)
        self.thread.done.connect(self._done)
        self.thread.start()

    def _store(self):
        st = self.win.settings
        st.setValue("ipe/ipecmd", self.e_ipe.text().strip())
        st.setValue("ipe/boot_hex", self.e_boot.text().strip())
        st.setValue("ipe/with_app", self.c_app.isChecked())
        st.setValue("ipe/tool", self.c_tool.currentData())
        st.setValue("ipe/serial", self.e_serial.text().strip())
        st.setValue("ipe/device", self.e_dev.text().strip())
        st.setValue("ipe/dfp", self.c_dfp.currentData())
        st.setValue("ipe/toolpack", self.c_tp.currentData())
        if self.info is not None:
            st.setValue("fw_image", self.info.path)

    def _done(self, ok, msg):
        self.thread.wait()
        self.thread = None
        self.bar.setRange(0, 1)
        self.bar.setValue(1 if ok else 0)
        self.b_close.setEnabled(True)
        self._say(("OK: programmed" if ok else "FAILED: ") + ("" if ok else msg))
        if ok and self.reconnect is not None:
            self._say("the dyno firmware starts (encoder alignment) - connecting in 3 s ...")
            self.win.fw_updated(self.info, *self.reconnect)
        elif ok:
            self._say("the board is in the boot loader (LED1): load the dyno firmware with File > Firmware update")
            self.win._msg("boot loader programmed - load the firmware with File > Firmware update")
        else:
            self.win._msg("boot loader programming failed (Settings > Program boot loader)")
        self._check()

    def closeEvent(self, e):
        if self.thread is not None:                     # never leave the chip half programmed without notice
            e.ignore()
            return
        super().closeEvent(e)

    def reject(self):                                   # Esc
        if self.thread is None:
            super().reject()
