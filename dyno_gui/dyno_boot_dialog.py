"""dyno_boot_dialog.py -- File > Firmware update...: load a new dyno firmware (MDFU update image .bin) over the
X2Cscope UART into the boot loader (dyno_boot.py does the work, this is the dialog and its worker thread)."""
import os

from PyQt5 import QtCore, QtWidgets

import dyno_boot
from dyno_core import list_serial_ports


class UpdateThread(QtCore.QThread):
    log = QtCore.pyqtSignal(str)
    progress = QtCore.pyqtSignal(int)
    done = QtCore.pyqtSignal(bool, str, object)     # ok, message, ImageInfo

    def __init__(self, image, port, baud, link, elf, parent=None):
        super().__init__(parent)
        self.image, self.port, self.baud, self.link, self.elf = image, port, baud, link, elf

    def run(self):
        try:
            info = dyno_boot.update_firmware(self.image, self.port, self.baud, link=self.link, elf=self.elf,
                                             log=self.log.emit, progress=lambda f: self.progress.emit(int(1000 * f)))
            self.done.emit(True, "firmware updated", info)
        except Exception as e:  # noqa: BLE001 - reported in the dialog
            self.done.emit(False, str(e), None)


class FirmwareDialog(QtWidgets.QDialog):
    """Image selection and check, port, progress and log of the update.  'win' (the main window) gives up its link for
    the boot request (fw_take_link) and connects again with the image's ELF afterwards (fw_updated)."""

    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.thread = None
        self.info = None
        self.setWindowTitle("Firmware update (boot loader)")
        self.setMinimumWidth(640)
        v = QtWidgets.QVBoxLayout(self)
        f = QtWidgets.QFormLayout()
        v.addLayout(f)
        self.e_img = QtWidgets.QLineEdit(win.settings.value("fw_image", "") or dyno_boot.DEFAULT_IMAGE)
        self.e_img.editingFinished.connect(self._check)
        b = QtWidgets.QPushButton("...")
        b.setMaximumWidth(30)
        b.setAutoDefault(False)
        b.clicked.connect(self._pick)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.e_img, 1)
        row.addWidget(b)
        f.addRow("Update image", row)
        self.l_info = QtWidgets.QLabel("")
        self.l_info.setWordWrap(True)
        self.l_info.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        f.addRow("", self.l_info)
        self.c_port = QtWidgets.QComboBox()
        port = win.link_port or win.port
        for dev, desc in list_serial_ports():
            self.c_port.addItem(desc if dev in desc else f"{dev}  -  {desc}", dev)
        if port and self.c_port.findData(port) < 0:
            self.c_port.addItem(f"{port}  (not present)", port)
        self.c_port.setCurrentIndex(max(0, self.c_port.findData(port)))
        self.s_baud = QtWidgets.QSpinBox()
        self.s_baud.setRange(1200, 4000000)
        self.s_baud.setValue(win.baud)
        prow = QtWidgets.QHBoxLayout()
        prow.addWidget(self.c_port, 1)
        prow.addWidget(QtWidgets.QLabel("Baud"))
        prow.addWidget(self.s_baud)
        f.addRow("Port", prow)
        note = QtWidgets.QLabel(
            "The motor must be stopped. The running firmware resets into the boot loader (also without the ELF of the "
            "running build), the image is transferred and checked by the boot loader (about 5 s), then the new firmware "
            "starts and <b>aligns the encoder - the motor turns one revolution forward and back</b>. Afterwards the GUI "
            "connects with the ELF next to the image. A board that is already in the boot loader (LED1) is found as well.")
        note.setWordWrap(True)
        v.addWidget(note)
        self.bar = QtWidgets.QProgressBar()
        self.bar.setRange(0, 1000)
        self.bar.setFormat("%p %")
        v.addWidget(self.bar)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMinimumHeight(170)
        v.addWidget(self.log, 1)
        bb = QtWidgets.QHBoxLayout()
        bb.addStretch(1)
        self.b_go = QtWidgets.QPushButton("Update firmware")
        self.b_go.setStyleSheet("font-weight:bold;padding:6px 14px")
        self.b_go.clicked.connect(self._go)
        self.b_close = QtWidgets.QPushButton("Close")
        self.b_close.clicked.connect(self.close)
        bb.addWidget(self.b_go)
        bb.addWidget(self.b_close)
        v.addLayout(bb)
        self._check()

    def _pick(self):
        p, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Update image", os.path.dirname(self.e_img.text()),
                                                     "MDFU update image (*.bin)")
        if p:
            self.e_img.setText(p)
            self._check()

    def _check(self):
        """check the image at once: the button only with a usable image"""
        self.info = None
        try:
            self.info = dyno_boot.check_image(self.e_img.text().strip())
            self.l_info.setText(self.info.summary())
            self.l_info.setStyleSheet("color:#e65100" if self.info.warnings else "color:#2e7d32")
        except (OSError, ValueError) as e:
            self.l_info.setText(f"not usable: {e}")
            self.l_info.setStyleSheet("color:#c62828")
        self.b_go.setEnabled(self.info is not None and self.thread is None)

    def _say(self, text):
        self.log.appendPlainText(text)

    def _go(self):
        self._check()
        port = self.c_port.currentData()
        if self.info is None or not port:
            return
        warn = "".join(f"\n\nWARNING: {w}" for w in self.info.warnings)
        if QtWidgets.QMessageBox.question(
                self, "Firmware update", f"Load\n{self.info.path}\n(version {self.info.version}) into the dyno on "
                f"{port}?\n\nThe motor turns once after the start (encoder alignment).{warn}") != QtWidgets.QMessageBox.Yes:
            return
        try:
            link = self.win.fw_take_link()               # the main window stops polling and hands over its link
        except RuntimeError as e:
            self._say(f"not started: {e}")
            return
        self.win.settings.setValue("fw_image", self.info.path)
        self.log.clear()
        self.bar.setValue(0)
        self.b_go.setEnabled(False)
        self.b_close.setEnabled(False)
        self.thread = UpdateThread(self.info.path, port, self.s_baud.value(), link, self.win.elf, self)
        self.thread.log.connect(self._say)
        self.thread.progress.connect(self.bar.setValue)
        self.thread.done.connect(self._done)
        self.thread.start()

    def _done(self, ok, msg, info):
        self.thread.wait()
        self.thread = None
        self.b_close.setEnabled(True)
        self._say(("OK: " if ok else "FAILED: ") + msg)
        if ok:
            self.bar.setValue(1000)
            self._say("connecting with the new firmware in 3 s (power-up, encoder alignment) ...")
            self.win.fw_updated(info, self.c_port.currentData(), self.s_baud.value())
        self._check()

    def closeEvent(self, e):
        if self.thread is not None:                     # never leave the board half updated without notice
            e.ignore()
            return
        super().closeEvent(e)

    def reject(self):                                   # Esc
        if self.thread is None:
            super().reject()
