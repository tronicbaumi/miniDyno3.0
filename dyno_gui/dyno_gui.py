#!/usr/bin/env python
"""dyno_gui.py -- miniDyno control GUI (PyQt5 + pyqtgraph + pyx2cscope).

  python dyno_gui.py                                  # searches all COM ports for the dyno (Settings menu)
  python dyno_gui.py --port COM5 --elf x.elf --profile-file p.json --autostart
  python dyno_gui.py --sim                            # offline demo

The profile engine runs in the firmware; the GUI writes its parameters, starts / stops it and plots the numbers.
Use the same JSON profile files with dyno_cli.py.
"""
import argparse
import math
import os
import sys
import time
from collections import deque

from PyQt5 import QtCore, QtGui, QtWidgets      # before pyqtgraph: it uses the Qt binding imported first (else PySide6)
import pyqtgraph as pg  # noqa: E402

import json

from dyno_core import (ANGLE_TABLE_N, DEFAULT_SPEED_LIMIT_RPM, DEFAULT_TORQUE_LIMIT_NM, FIELD_LIMITS, GATE_NAMES, LIMIT_SPECS,
                        LIVE_PARAMS, LOAD_KINDS, MOTOR_PROFILE_LABELS, PRESET_COUNT, PROFILE_LABELS, QEI_ERROR_NAMES, QEI_FAULT_BIT, CsvLog, Limits, Profile,
                        default_preset, encoder_text, find_dyno, list_serial_ports, load_angle_csv, open_link,
                        preset_details, ref_limit_key)
from dyno_cli import add_connection_args, add_profile_args, build_profile
from dyno_tune_dialog import TuneDialog
from dyno_boot_dialog import FirmwareDialog
from dyno_ipe_dialog import IpeDialog
from dyno_angle_editor import AngleEditorDialog
from dyno_torque import PEAK_FACTOR, TS_BAUD, SimTorqueSensor, TorqueSensor, list_sensor_ports
from dyno_torque_dialog import SIM_PORT, TorqueSensorDialog

DEFAULT_LIMITS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "limits.json")
DEFAULT_ELF = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "dyno_hurst300.X",
                                            "out", "dyno_hurst300", "dyno_hurst300.elf"))

# (attribute, label, unit, min, max, step, decimals, kinds that show it)
ALL = ("const", "trap", "fan", "constload", "angle")
# (attribute, label, unit, step, decimals, kinds that show it); min / max come from the limits (limits.json, File menu):
# dyno_core.FIELD_LIMITS, level / low / high per kind and mode (dyno_core.ref_limit_key)
PARAMS = [
    ("level", "Level", "", 0.01, 4, ("const", "constload", "curve")),
    ("low", "Low", "", 0.01, 4, ("trap",)),
    ("high", "High", "", 0.01, 4, ("trap",)),
    ("t_delay", "Delay at low", "s", 0.5, 2, ("trap",)),
    ("t_rise", "Rising ramp", "s", 0.5, 2, ("trap",)),
    ("t_high", "Hold high", "s", 0.5, 2, ("trap",)),
    ("t_fall", "Falling ramp", "s", 0.5, 2, ("trap",)),
    ("t_low", "Hold low", "s", 0.5, 2, ("trap",)),
    ("repeat", "Repeat (0 = forever)", "", 1, 0, ("trap",)),
    ("t0", "Constant part T0", "Nm", 0.005, 4, ("fan",)),
    ("fan_k", "Fan load at 1000 rpm", "Nm", 0.001, 4, ("fan",)),
    # angle: the load over the angle comes from a CSV file (Profile box: CSV file / CSV profile)
    ("blend_rpm", "Sign blend (load models)", "rpm", 10, 0, ("fan", "constload", "angle")),
    ("load_max_nm", "Load limit", "Nm", 0.01, 3, ("fan", "constload", "angle")),
    ("torque_limit_nm", "Torque limit", "Nm", 0.01, 3, ALL),
    ("torque_slew_nmps", "Torque slew (0 = none)", "Nm/s", 0.1, 2, ALL),
    ("speed_limit_rpm", "Speed limit in torque mode", "rpm", 100, 0, ALL),
    ("active_rpm", "Activation speed (0 = always on)", "rpm", 10, 0, ALL),      # torque control only
    ("active_ramp_s", "Torque ramp at activation", "s", 0.1, 2, ALL),           # torque control only
    ("no_load_rpm", "No-load speed (torque 0)", "rpm", 50, 0, ("curve",)),
]
DYNO_ONLY = ("active_rpm", "blend_rpm")         # motor operation: no activation gate, the drive torque has no load sign
TORQUE_ONLY = ("active_rpm", "active_ramp_s")

# motor operation: (attribute, label, unit, limit key, step, decimals, default, controls that show it)
MOTOR_PARAMS = [
    ("speed", "Speed setpoint", "rpm", "speed_rpm", 50, 0, 1000, ("speed",)),
    ("speed_ramp", "Speed ramp (0 = max)", "rpm/s", "speed_ramp_rpmps", 100, 0, 1000, ("speed",)),
    ("torque", "Torque setpoint", "Nm", "torque_nm", 0.005, 4, 0.02, ("torque",)),
    ("torque_ramp", "Torque ramp (0 = none)", "Nm/s", "torque_slew_nmps", 0.05, 3, 0.1, ("torque",)),
    ("torque_limit", "Torque limit", "Nm", "torque_limit_nm", 0.01, 3, DEFAULT_TORQUE_LIMIT_NM, ("speed", "torque")),
    ("speed_limit", "Speed limit (torque fades out)", "rpm", "speed_limit_rpm", 100, 0, 3000, ("torque",)),
]
# sliders under fields: field -> (profile kinds that show it, name in the tool tip)
FIELD_SLIDERS = {"level": (("const",), "Level of the constant reference"),
                 "fan_k": (("fan",), "Fan load at 1000 rpm")}
FIELD_SLIDER_MS = 50                                # live writes at most every 50 ms while dragging
FIELD_SLIDER_RES = {"Nm": 0.0005, "rpm": 5.0}       # slider resolution per unit of the field
FIELD_SLIDER_SNAP = 0.03                            # drag within +-3 % of the range around 0: snaps to 0
MODE_BUTTON_STYLE = ("QPushButton{padding:10px;font-weight:bold;font-size:12pt}"
                     "QPushButton:checked{background:#1565c0;color:white}")


KT_NM_PER_A = 0.0696                                # Hurst DMA0204024B101 (dyno_core LIMIT_SPECS)
VDC_METER_MAX = 56.0                                # V, the firmware's overvoltage threshold (MCF_VDC_OVERVOLTAGE)
STATE_COLORS = {"INIT": "#9e9e9e", "STOPPED": "#78909c", "STARTING": "#f9a825", "RUNNING": "#2e7d32",
                "STOPPING": "#f9a825", "FAULT": "#c62828"}


class Meter(QtWidgets.QWidget):
    """Small round meter with the value text in the middle.
    kind 'arc': 270 deg scale lo ... hi, filled from 0 (bipolar: from the top) to the value, min / max ticks;
    kind 'quadrant': the four torque / speed quadrants, the active one filled;
    kind 'status': a full ring in the colour of the state."""

    TRACK = QtGui.QColor("#e0e0e0")
    OVER = QtGui.QColor("#c62828")

    def __init__(self, color="#1f77b4", lo=-1.0, hi=1.0, kind="arc", unit="", parent=None):
        super().__init__(parent)
        self.kind, self.unit = kind, unit
        self.color = QtGui.QColor(color)
        self.lo, self.hi = lo, hi
        self.value = None
        self.marks = None
        self.text = "--"
        self.fg = self.bg = None                    # text colour / text background (alerts), None: default
        self.setMinimumSize(96, 104)
        self.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)

    def sizeHint(self):
        return QtCore.QSize(150, 112)

    def setText(self, text):
        if text != self.text:
            self.text = text
            self.update()

    def setValue(self, v):
        try:
            v = float(v)
        except (TypeError, ValueError):
            v = None
        if v is not None and not math.isfinite(v):
            v = None
        if v != self.value:
            self.value = v
            self.update()

    def setRange(self, lo, hi):
        if hi > lo and (lo, hi) != (self.lo, self.hi):
            self.lo, self.hi = lo, hi
            self.update()

    def setMarks(self, marks):
        """(min, max) seen, drawn as ticks on the scale; None: none"""
        if marks != self.marks:
            self.marks = None if marks is None else tuple(marks)
            self.update()

    def setRingColor(self, color):
        c = QtGui.QColor(color)
        if c != self.color:
            self.color = c
            self.update()

    def setColors(self, fg=None, bg=None):
        """text colour and a background behind the text (alerts); None = default"""
        self.fg, self.bg = fg, bg
        self.update()

    def _frac(self, v):
        return min(1.0, max(0.0, (v - self.lo) / (self.hi - self.lo)))

    @staticmethod
    def _angle(f):                                  # scale fraction -> Qt angle [deg]: 225 (lower left) ... -45
        return 225.0 - 270.0 * f

    def paintEvent(self, _):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        r = self.contentsRect()
        d = min(r.width(), r.height()) - 2
        pw = max(5.0, d * 0.1)
        ring = QtCore.QRectF(r.center().x() - d / 2 + pw / 2, r.center().y() - d / 2 + pw / 2, d - pw, d - pw)
        if self.kind == "quadrant":
            self._paint_quadrant(p, ring, pw)
        else:
            self._paint_arc(p, ring, pw)
        self._paint_text(p, ring, pw)
        p.end()

    def _paint_arc(self, p, ring, pw):
        status = self.kind == "status"
        pen = QtGui.QPen(self.color if status else self.TRACK, pw)
        pen.setCapStyle(QtCore.Qt.FlatCap)
        p.setPen(pen)
        p.drawArc(ring, int(225 * 16), int(-270 * 16))
        if status or self.value is None:
            return
        f0 = self._frac(0.0) if self.lo < 0.0 < self.hi else 0.0
        fv = self._frac(self.value)
        over = not (self.lo <= self.value <= self.hi)
        pen.setColor(self.OVER if over else self.color)
        p.setPen(pen)
        a0, a1 = self._angle(f0), self._angle(fv)
        if abs(a1 - a0) > 0.2:
            p.drawArc(ring, int(a0 * 16), int((a1 - a0) * 16))
        if self.marks:                              # min / max ticks across the ring
            c = ring.center()
            rad = ring.width() / 2
            p.setPen(QtGui.QPen(QtGui.QColor("#424242"), 2))
            for m in self.marks:
                a = math.radians(self._angle(self._frac(m)))
                dx, dy = math.cos(a), -math.sin(a)
                p.drawLine(QtCore.QPointF(c.x() + dx * (rad - pw / 2), c.y() + dy * (rad - pw / 2)),
                           QtCore.QPointF(c.x() + dx * (rad + pw / 2), c.y() + dy * (rad + pw / 2)))

    def _paint_quadrant(self, p, ring, pw):
        # Q1: +speed +torque (upper right), Q2 upper left, Q3 lower left, Q4 lower right
        active = int(self.value) if self.value else 0
        outer = ring.adjusted(-pw / 2, -pw / 2, pw / 2, pw / 2)
        p.setPen(QtGui.QPen(QtGui.QColor("white"), 2))
        for q, start in ((1, 0), (2, 90), (3, 180), (4, 270)):
            p.setBrush(self.color if q == active else self.TRACK)
            p.drawPie(outer, start * 16, 90 * 16)
        p.setPen(QtCore.Qt.NoPen)
        p.setBrush(QtGui.QColor("white"))
        inner = ring.width() * 0.62
        p.drawEllipse(ring.center(), inner / 2, inner / 2)

    def _paint_text(self, p, ring, pw):
        room = ring.width() - pw * 1.2                  # inside the ring
        f = QtGui.QFont(self.font())
        f.setBold(True)
        size = max(7.0, room * 0.22)
        f.setPointSizeF(size)
        while size > 6.0 and QtGui.QFontMetricsF(f).horizontalAdvance(self.text) > room * 0.92:
            size -= 0.5
            f.setPointSizeF(size)
        fm = QtGui.QFontMetricsF(f)
        tw, th = fm.horizontalAdvance(self.text), fm.height()
        c = ring.center()
        ty = c.y() - th / 2 - (th * 0.18 if self.unit else 0.0)
        box = QtCore.QRectF(c.x() - tw / 2 - 3, ty, tw + 6, th)
        if self.bg:
            p.setPen(QtCore.Qt.NoPen)
            p.setBrush(QtGui.QColor(self.bg))
            p.drawRoundedRect(box, 3, 3)
        p.setFont(f)
        p.setPen(QtGui.QColor(self.fg) if self.fg else self.palette().color(QtGui.QPalette.WindowText))
        p.drawText(box, QtCore.Qt.AlignCenter, self.text)
        if self.unit:
            fu = QtGui.QFont(self.font())
            fu.setPointSizeF(max(6.0, size * 0.5))
            p.setFont(fu)
            p.setPen(QtGui.QColor("#666"))
            p.drawText(QtCore.QRectF(c.x() - room / 2, ty + th * 0.92, room, th * 0.6), QtCore.Qt.AlignCenter, self.unit)


class SliderScale(QtWidgets.QWidget):
    """Scale under a horizontal QSlider: ticks and numbers at 'nice' values (slider value * res()), placed with the
    slider's own style geometry so they sit exactly under the handle centre; 0 is marked big and bold."""

    ZERO = QtGui.QColor("#1565c0")

    def __init__(self, slider, res, parent=None):
        super().__init__(parent)
        self.slider, self.res = slider, res             # res(): value of one slider step
        slider.rangeChanged.connect(lambda *_: self.update())
        f = QtGui.QFont(self.font())
        f.setPointSizeF(max(7.0, f.pointSizeF() - 1.0))
        self.setFont(f)
        self.setFixedHeight(QtGui.QFontMetrics(f).height() + 12)

    def _x(self, n):
        """x of slider value n (handle centre) in this widget"""
        sl = self.slider
        opt = QtWidgets.QStyleOptionSlider()
        opt.initFrom(sl)
        opt.orientation = QtCore.Qt.Horizontal
        opt.minimum, opt.maximum = sl.minimum(), sl.maximum()
        opt.sliderPosition = opt.sliderValue = sl.value()
        opt.tickPosition = sl.tickPosition()
        opt.subControls = QtWidgets.QStyle.SC_SliderGroove | QtWidgets.QStyle.SC_SliderHandle
        st = sl.style()
        groove = st.subControlRect(QtWidgets.QStyle.CC_Slider, opt, QtWidgets.QStyle.SC_SliderGroove, sl)
        handle = st.subControlRect(QtWidgets.QStyle.CC_Slider, opt, QtWidgets.QStyle.SC_SliderHandle, sl)
        span = groove.width() - handle.width()
        pos = QtWidgets.QStyle.sliderPositionFromValue(sl.minimum(), sl.maximum(), int(round(n)), span)
        return sl.x() - self.x() + groove.x() + handle.width() / 2.0 + pos

    @staticmethod
    def _fmt(v, dec):
        s = f"{v:.{dec}f}"
        return "0" if float(s) == 0.0 else s

    def paintEvent(self, _):
        sl, res = self.slider, self.res()
        n_lo, n_hi = sl.minimum(), sl.maximum()
        if n_hi <= n_lo or res <= 0:
            return
        lo, hi = n_lo * res, n_hi * res
        px = (self._x(n_hi) - self._x(n_lo)) / (hi - lo)           # pixels per unit
        fm = QtGui.QFontMetricsF(self.font())
        step = dec = None
        for e in range(-6, 7):                                      # the smallest nice step whose labels fit
            for m in (1.0, 2.0, 2.5, 5.0):
                s = m * 10.0 ** e
                d = max(0, -int(math.floor(math.log10(s) + 1e-9))) + (1 if m == 2.5 else 0)
                w = max(fm.horizontalAdvance(self._fmt(v, d)) for v in (lo, hi)) + 10
                if s * px >= w:
                    step, dec = s, d
                    break
            if step:
                break
        if not step:
            return
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        grey = QtGui.QColor("#555")
        minor = step / 2.0
        k = math.ceil(lo / minor - 1e-9)
        while k * minor <= hi + 1e-9:
            v = k * minor
            x = self._x(v / res)
            major = abs(v / step - round(v / step)) < 1e-6
            if abs(v) < minor * 1e-6:                               # 0: bigger, bold, coloured
                p.setPen(QtCore.Qt.NoPen)
                p.setBrush(self.ZERO)
                p.drawPolygon(QtGui.QPolygonF([QtCore.QPointF(x, 0), QtCore.QPointF(x - 5, 8), QtCore.QPointF(x + 5, 8)]))
                fb = QtGui.QFont(self.font())
                fb.setBold(True)
                p.setFont(fb)
                p.setPen(self.ZERO)
                p.drawText(QtCore.QRectF(x - 30, 9, 60, fm.height() + 2), QtCore.Qt.AlignHCenter | QtCore.Qt.AlignTop, "0")
                p.setFont(self.font())
            else:
                p.setPen(QtGui.QPen(grey, 1))
                p.drawLine(QtCore.QPointF(x, 0), QtCore.QPointF(x, 6 if major else 3))
                txt = self._fmt(v, dec)
                half = fm.horizontalAdvance(txt) / 2.0
                if major and x - half >= 0 and x + half <= self.width():      # no clipped numbers at the ends
                    p.drawText(QtCore.QRectF(x - 40, 8, 80, fm.height() + 2), QtCore.Qt.AlignHCenter | QtCore.Qt.AlignTop,
                               txt)
            k += 1
        p.end()


class ZeroMarkSlider(QtWidgets.QSlider):
    """horizontal slider with a bold mark across the groove at value 0 (drawn under the handle)"""

    def paintEvent(self, e):
        super().paintEvent(e)
        if not (self.minimum() < 0 < self.maximum()):
            return
        opt = QtWidgets.QStyleOptionSlider()
        self.initStyleOption(opt)
        st = self.style()
        groove = st.subControlRect(QtWidgets.QStyle.CC_Slider, opt, QtWidgets.QStyle.SC_SliderGroove, self)
        handle = st.subControlRect(QtWidgets.QStyle.CC_Slider, opt, QtWidgets.QStyle.SC_SliderHandle, self)
        x = groove.x() + handle.width() / 2.0 + QtWidgets.QStyle.sliderPositionFromValue(
            self.minimum(), self.maximum(), 0, groove.width() - handle.width())
        if abs(x - handle.center().x()) < handle.width() / 2.0 + 2:   # hidden by the handle (at / near 0)
            return
        p = QtGui.QPainter(self)
        p.setPen(QtGui.QPen(SliderScale.ZERO, 3))
        cy = self.rect().center().y()
        p.drawLine(QtCore.QPointF(x, cy - 7), QtCore.QPointF(x, cy + 7))
        p.end()


class FieldSlider(QtWidgets.QWidget):
    """Horizontal slider + scale bound to a QDoubleSpinBox: both always show the same value.  Moving the slider sets
    the spin box (-> its preview / live write): dragging at most every FIELD_SLIDER_MS, a click / key at once.
    A drag near 0 (the middle of the range if 0 is outside it) snaps to it; double click: 0.
    'label': the range text for the form row."""

    def __init__(self, spin, what, parent=None):
        super().__init__(parent)
        self.spin = spin
        self.label = QtWidgets.QLabel("")
        self.slider = ZeroMarkSlider(QtCore.Qt.Horizontal)
        self.slider.setTickPosition(QtWidgets.QSlider.NoTicks)      # ticks / numbers: the scale under it
        self.slider.setToolTip(f"{what}: drag, click or use the arrow keys / Page Up / Down.\n"
                               "While running, every move is written to the firmware at once (at most "
                               f"{1000 // FIELD_SLIDER_MS} times per second while dragging).\n"
                               "Dragging near 0 snaps to it. Double click: 0.")
        self.slider.mouseDoubleClickEvent = lambda _e: spin.setValue(0.0)
        self.scale = SliderScale(self.slider, self.res)
        vl = QtWidgets.QVBoxLayout(self)
        vl.setContentsMargins(0, 0, 0, 0)
        vl.setSpacing(0)
        vl.addWidget(self.slider)
        vl.addWidget(self.scale)
        self.pending = None
        self.timer = QtCore.QTimer(self)
        self.timer.setSingleShot(True)
        self.timer.setInterval(FIELD_SLIDER_MS)
        self.timer.timeout.connect(self.flush)
        self.slider.valueChanged.connect(self._moved)
        self.slider.sliderReleased.connect(self.flush)
        spin.valueChanged.connect(self.sync)

    def res(self):
        return FIELD_SLIDER_RES.get(self.spin.suffix().strip(), FIELD_SLIDER_RES["Nm"])

    def setRowVisible(self, vis):
        self.label.setVisible(vis)
        self.setVisible(vis)

    def sync(self, *_):
        """range / position from the spin box (call after a range change with blocked signals)"""
        sp, sl, res = self.spin, self.slider, self.res()
        lo, hi = sp.minimum(), sp.maximum()
        n_lo, n_hi = math.ceil(lo / res - 1e-9), math.floor(hi / res + 1e-9)
        span = max(1, n_hi - n_lo)
        sl.blockSignals(True)
        sl.setRange(n_lo, n_hi)
        sl.setSingleStep(max(1, round(sp.singleStep() / res)))
        sl.setPageStep(max(1, span // 20))
        if not sl.isSliderDown():
            sl.setValue(round(sp.value() / res))
        sl.blockSignals(False)
        self.scale.update()                         # range / unit may have changed (rangeChanged was blocked)
        self.label.setText(f"{lo:g} ... {hi:g}{sp.suffix()}")

    def _moved(self, n):
        sl = self.slider
        lo, hi = sl.minimum(), sl.maximum()
        target = 0 if lo <= 0 <= hi else round((lo + hi) / 2)
        if sl.isSliderDown() and n != target and abs(n - target) <= FIELD_SLIDER_SNAP * (hi - lo):
            n = target
            sl.blockSignals(True)
            sl.setValue(target)
            sl.blockSignals(False)
        self.pending = n * self.res()
        if not sl.isSliderDown():
            self.flush()
        elif not self.timer.isActive():
            self.timer.start()

    def flush(self):
        """the pending slider value to the spin box"""
        self.timer.stop()
        v, self.pending = self.pending, None
        if v is not None:
            self.spin.setValue(v)


def meter_tile(title, unit, meters):
    """group box with one or more meters side by side and a unit line under them"""
    box = QtWidgets.QGroupBox(title)
    lay = QtWidgets.QVBoxLayout(box)
    lay.setSpacing(2)
    row = QtWidgets.QHBoxLayout()
    row.setSpacing(2)
    for m in meters:
        row.addWidget(m)
    lay.addLayout(row)
    u = QtWidgets.QLabel(unit)
    u.setAlignment(QtCore.Qt.AlignCenter)
    lay.addWidget(u)
    return box


# tiles with a min / max line: tile key -> [(value key, format, unit suffix), ...]
MINMAX_TILES = {
    "t": [("t", "{:+.4f}", "")],
    "n": [("n", "{:+.1f}", "")],
    "p": [("p", "{:+.2f}", "")],
    "pe": [("pe", "{:+.2f}", "")],
    "v": [("vdc", "{:.1f}", " V"), ("iq", "{:+.2f}", " A")],
    "ts": [("ts", "{:+.4f}", "")],
}


def minmax_label(lay):
    """Small grey 'min / max' line under a big value tile."""
    mm = QtWidgets.QLabel("min --   max --")
    f = mm.font()
    f.setPointSize(8)
    mm.setFont(f)
    mm.setStyleSheet("color:#666")
    mm.setAlignment(QtCore.Qt.AlignCenter)
    lay.addWidget(mm)
    return mm


COLORS = ["#1f77b4", "#d62728", "#2ca02c", "#ff7f0e", "#9467bd", "#8c564b", "#e377c2", "#17becf"]


class AngleCsvDialog(QtWidgets.QDialog):
    """Load an angle dependent load CSV and plot the selected profiles: load over angle and load over time."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Angle dependent load - CSV profiles")
        self.resize(1000, 700)
        self.profiles = {}
        root = QtWidgets.QHBoxLayout(self)
        left = QtWidgets.QVBoxLayout()
        root.addLayout(left, 0)
        b = QtWidgets.QPushButton("Load CSV...")
        b.clicked.connect(self._open)
        left.addWidget(b)
        self.lbl = QtWidgets.QLabel("no file")
        self.lbl.setWordWrap(True)
        self.lbl.setMaximumWidth(240)
        left.addWidget(self.lbl)
        left.addWidget(QtWidgets.QLabel("Profiles (multi-select):"))
        self.lst = QtWidgets.QListWidget()
        self.lst.setSelectionMode(QtWidgets.QAbstractItemView.ExtendedSelection)
        self.lst.setMaximumWidth(240)
        self.lst.itemSelectionChanged.connect(self._plot)
        left.addWidget(self.lst, 1)
        self.s_rpm = QtWidgets.QDoubleSpinBox()
        self.s_rpm.setRange(1, 7000)
        self.s_rpm.setValue(100)
        self.s_rpm.setSuffix(" rpm")
        self.s_rpm.valueChanged.connect(self._plot)
        form = QtWidgets.QFormLayout()
        form.addRow("Speed (for profiles without time column)", self.s_rpm)
        left.addLayout(form)
        self.info = QtWidgets.QLabel("")
        self.info.setWordWrap(True)
        self.info.setMaximumWidth(240)
        left.addWidget(self.info)

        pg.setConfigOptions(antialias=False, background="w", foreground="k")
        gl = pg.GraphicsLayoutWidget()
        root.addWidget(gl, 1)
        self.p_ang = gl.addPlot(row=0, col=0)
        self.p_ang.setLabel("bottom", "mechanical angle", "deg")
        self.p_ang.setLabel("left", "load torque", "Nm")
        self.p_ang.showGrid(x=True, y=True)
        self.p_ang.addLegend()
        self.p_t = gl.addPlot(row=1, col=0)
        self.p_t.setLabel("bottom", "time", "s")
        self.p_t.setLabel("left", "load torque", "Nm")
        self.p_t.showGrid(x=True, y=True)
        self.p_t.addLegend()

    def _open(self):
        p, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Angle dependent load CSV", "", "CSV files (*.csv)")
        if not p:
            return
        try:
            self.profiles = load_angle_csv(p)
        except Exception as e:  # noqa: BLE001
            self.lbl.setText(f"load failed: {e}")
            return
        self.lbl.setText(p)
        self.lst.blockSignals(True)
        self.lst.clear()
        self.lst.addItems(list(self.profiles))
        self.lst.selectAll()
        self.lst.blockSignals(False)
        self._plot()

    def _plot(self, *_):
        self.p_ang.clear()
        self.p_t.clear()
        notes = []
        for i, item in enumerate(self.lst.selectedItems()):
            pr = self.profiles[item.text()]
            pen = pg.mkPen(COLORS[i % len(COLORS)], width=2)
            self.p_ang.plot(pr.angle, pr.load, pen=pen, name=pr.name)
            if pr.time is not None:
                t = pr.time
                src = "time column"
            else:
                t = [a / (6.0 * self.s_rpm.value()) for a in pr.angle]      # deg / (deg/s)
                src = f"derived at {self.s_rpm.value():g} rpm"
            self.p_t.plot(t, pr.load, pen=pen, name=pr.name)
            notes.append(f"{pr.name}: {len(pr.angle)} pts, {min(pr.load):.4g} .. {max(pr.load):.4g} Nm, "
                         f"{pr.angle[0]:g}..{pr.angle[-1]:g} deg, t_end {t[-1]:.4g} s ({src})")
        self.info.setText("\n".join(notes))


class ScanThread(QtCore.QThread):
    """Runs find_dyno() in the background: opening some ports (Bluetooth) takes seconds."""
    progress = QtCore.pyqtSignal(str)
    result = QtCore.pyqtSignal(object, list)

    def __init__(self, baud, parent=None):
        super().__init__(parent)
        self.baud = baud

    def run(self):
        try:
            found, report = find_dyno(self.baud, self.progress.emit, self.isInterruptionRequested)
        except Exception as e:  # noqa: BLE001
            found, report = None, [f"port search failed: {e}"]
        self.result.emit(found, report)


class ConnectionDialog(QtWidgets.QDialog):
    """Port, ELF file, baud rate and simulator selection."""

    def __init__(self, port, elf, baud, sim, connected, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Connection settings")
        self.setMinimumWidth(520)
        f = QtWidgets.QFormLayout(self)
        self.c_port = QtWidgets.QComboBox()
        self._fill_ports(port)
        b_ref = QtWidgets.QPushButton("Refresh")
        b_ref.setAutoDefault(False)
        b_ref.clicked.connect(lambda: self._fill_ports(self.c_port.currentData()))
        port_row = QtWidgets.QHBoxLayout()
        port_row.addWidget(self.c_port, 1)
        port_row.addWidget(b_ref)
        self.e_elf = QtWidgets.QLineEdit(elf)
        b_elf = QtWidgets.QPushButton("...")
        b_elf.setMaximumWidth(30)
        b_elf.setAutoDefault(False)
        b_elf.clicked.connect(self._pick_elf)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.e_elf)
        row.addWidget(b_elf)
        self.s_baud = QtWidgets.QSpinBox()
        self.s_baud.setRange(1200, 4000000)
        self.s_baud.setValue(baud)
        self.c_sim = QtWidgets.QCheckBox("Simulator (no hardware)")
        self.c_sim.setChecked(sim)
        f.addRow("Port", port_row)
        f.addRow("ELF", row)
        f.addRow("Baud", self.s_baud)
        f.addRow(self.c_sim)
        if connected:
            f.addRow(QtWidgets.QLabel("Changes apply at the next connect."))
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        f.addRow(bb)

    def _fill_ports(self, selected):
        self.c_port.clear()
        self.c_port.addItem("Auto-detect (search all ports)", "")
        for dev, desc in list_serial_ports():
            self.c_port.addItem(desc if dev in desc else f"{dev}  -  {desc}", dev)
        if selected and self.c_port.findData(selected) < 0:
            self.c_port.addItem(f"{selected}  (not present)", selected)
        self.c_port.setCurrentIndex(max(0, self.c_port.findData(selected)))

    def _pick_elf(self):
        p, _ = QtWidgets.QFileDialog.getOpenFileName(self, "ELF", self.e_elf.text(), "ELF (*.elf);;all (*)")
        if p:
            self.e_elf.setText(p)

    def values(self):
        return self.c_port.currentData(), self.e_elf.text().strip(), self.s_baud.value(), self.c_sim.isChecked()


class Win(QtWidgets.QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.setWindowTitle("miniDyno 3.0")
        self.link = None
        self.log = None
        self.running = False
        self.t_run0 = 0.0                               # link time of the last START (graph t = 0)
        self.run_mode = "dyno"                          # what START started: 'dyno' (profile) | 'motor'
        self.run_engine = False                         # the run uses the firmware profile engine (dyno, motor profiles)
        self.paused = False
        self.win_s = 60.0
        self.port = args.port or ""                     # "" = auto-detect
        self.link_port = ""                             # port of the present connection ("" = none / simulator)
        self.link_ok = False                            # the ELF check of the present connection passed
        self.elf = args.elf or (DEFAULT_ELF if os.path.isfile(DEFAULT_ELF) else "")
        self.scan = None
        self.settings = QtCore.QSettings("miniDyno", "dyno_gui")
        self.baud, self.sim = args.baud, args.sim
        self.limits, self.limits_path, limits_note = self._initial_limits()
        self.buf = {k: deque() for k in ("t", "ref", "torque", "speed", "power", "elec", "ts_t", "ts_n")}
        # Magtrol TS torque sensor (own USB port, dyno_torque.py): its torque times ts_sign = machine convention
        self.ts = None
        self.ts_port = getattr(args, "ts_port", None) or self.settings.value("ts/port", "")
        self.ts_sign = -1 if int(self.settings.value("ts/sign", 1)) < 0 else 1
        self.ts_baud = int(getattr(args, "ts_baud", None) or self.settings.value("ts/baud", TS_BAUD))
        self._build()
        self._build_menu()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._poll)
        self.ts_timer = QtCore.QTimer(self)             # the sensor tile, also without the dyno connected
        self.ts_timer.timeout.connect(self._ts_show)
        self.ts_timer.start(100)
        if args.profile_file or any(getattr(args, k, None) is not None for k in ("kind", "level", "low", "high", "angle_csv")):
            try:
                self._to_ui(build_profile(args))
            except Exception as e:  # noqa: BLE001
                self._msg(f"profile: {e}")
        self._kind_changed()
        self._motor_control_changed()
        self._mode_switched()
        if limits_note:
            self._msg(limits_note)
        QtCore.QTimer.singleShot(0, self._fit_left_panel)    # once shown: the size hints are final
        if args.sim or (args.port and args.elf):
            QtCore.QTimer.singleShot(100, self._connect)
            if args.autostart:
                QtCore.QTimer.singleShot(600, self._start)
        elif not args.port and self.elf and self.a_auto_start.isChecked():
            QtCore.QTimer.singleShot(100, self._auto_connect)
        ts_arg = getattr(args, "ts_port", None)
        if ts_arg == "none":
            self.ts_port = ""
        elif ts_arg or self.a_ts_start.isChecked():
            QtCore.QTimer.singleShot(300, self._ts_auto_connect)

    # ---------------------------------------------------------------- UI
    def _build(self):
        # the whole window scrolls (horizontal scroll bar) when it is smaller than the input panel + the displays need
        outer = QtWidgets.QScrollArea()
        outer.setWidgetResizable(True)
        outer.setFrameShape(QtWidgets.QFrame.NoFrame)
        c = QtWidgets.QWidget()
        outer.setWidget(c)
        self.setCentralWidget(outer)
        root = QtWidgets.QHBoxLayout(c)

        # input panel | displays + graphs in a splitter: the panel is never narrower than its texts need
        # (_fit_left_panel); drag the splitter to make it wider
        root.setContentsMargins(4, 4, 4, 4)
        left = QtWidgets.QVBoxLayout()
        left_w = QtWidgets.QWidget()
        left_w.setLayout(left)
        self.left_w = left_w
        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(left_w)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAsNeeded)
        scroll.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAsNeeded)
        self.left_scroll = scroll
        right_w = QtWidgets.QWidget()
        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        split.addWidget(scroll)
        split.addWidget(right_w)
        split.setStretchFactor(0, 0)
        split.setStretchFactor(1, 1)
        split.setChildrenCollapsible(False)
        self.split = split
        root.addWidget(split)

        # ---- operating mode switch: dyno (profile engine, this machine is the load) / motor (plain drive) ----
        gm = QtWidgets.QGroupBox("Operating mode")
        hm = QtWidgets.QHBoxLayout(gm)
        self.b_dyno = QtWidgets.QPushButton("DYNO")
        self.b_dyno.setToolTip("Dynamometer: the profile engine in the firmware drives the machine as a load / reference")
        self.b_motor = QtWidgets.QPushButton("MOTOR")
        self.b_motor.setToolTip("Motor: plain speed or torque control with a ramp from 0 at START")
        self.mode_group = QtWidgets.QButtonGroup(self)
        for b in (self.b_dyno, self.b_motor):
            b.setCheckable(True)
            b.setStyleSheet(MODE_BUTTON_STYLE)
            self.mode_group.addButton(b)
            hm.addWidget(b)
        (self.b_motor if self.settings.value("op_mode", "dyno") == "motor" else self.b_dyno).setChecked(True)
        self.mode_group.buttonToggled.connect(self._mode_switched)
        left.addWidget(gm)

        # ---- motor operation ----
        self.g_motor = QtWidgets.QGroupBox("Motor")
        fm = QtWidgets.QFormLayout(self.g_motor)
        self.fm = fm
        self.c_mprof = QtWidgets.QComboBox()
        self.c_mprof.addItem("Constant setpoint (live)", "const")
        for k, v in MOTOR_PROFILE_LABELS.items():
            self.c_mprof.addItem(v, k)
        self.c_mprof.setToolTip("Constant setpoint: the fields below, changed live.  The other profiles run on the "
                                "firmware profile engine (Profile box below) and drive the shaft.")
        i = self.c_mprof.findData(self.settings.value("motor_profile", "const"))
        self.c_mprof.setCurrentIndex(max(0, i))
        self.c_mprof.currentIndexChanged.connect(self._motor_profile_changed)
        fm.addRow("Profile", self.c_mprof)
        self.c_mctl = QtWidgets.QComboBox()
        self.c_mctl.addItem("Speed control  (setpoint [rpm])", "speed")
        self.c_mctl.addItem("Torque control  (setpoint = machine torque [Nm])", "torque")
        self.c_mctl.currentIndexChanged.connect(self._motor_control_changed)
        fm.addRow("Control", self.c_mctl)
        self.mfields, self.mrows = {}, {}
        for key, label, unit, lkey, step, dec, default, ctls in MOTOR_PARAMS:
            sp = QtWidgets.QDoubleSpinBox()
            sp.setRange(*self.limits.range(lkey))
            sp.setSingleStep(step)
            sp.setDecimals(dec)
            sp.setSuffix(" " + unit)
            sp.setValue(default)
            sp.setKeyboardTracking(False)            # live writes only when a value is complete
            sp.valueChanged.connect(self._motor_live)
            lab = QtWidgets.QLabel(label)
            fm.addRow(lab, sp)
            self.mfields[key] = sp
            self.mrows[key] = (lab, sp, ctls)
        note = QtWidgets.QLabel("START: the encoder loop runs from standstill, the reference ramps from 0 to the "
                                "setpoint. Setpoint and ramp apply live while running.")
        note.setWordWrap(True)
        fm.addRow(note)
        self.l_mnote = note
        left.addWidget(self.g_motor)

        g = QtWidgets.QGroupBox("Profile")
        self.g_profile = g
        f = QtWidgets.QFormLayout(g)
        self.c_kind = QtWidgets.QComboBox()
        self._fill_kinds("dyno", "trap")                # motor mode: MOTOR_PROFILE_LABELS (_mode_switched)
        self.c_kind.currentIndexChanged.connect(self._kind_changed)
        self.c_mode = QtWidgets.QComboBox()
        self.c_mode.addItem("Torque control  (reference = machine torque [Nm])", "torque")
        self.c_mode.addItem("Speed control  (reference = speed [rpm])", "speed")
        self.c_mode.currentIndexChanged.connect(self._kind_changed)
        f.addRow("Kind", self.c_kind)
        f.addRow("Mode", self.c_mode)
        self.f_profile = f
        # ---- 4 presets of the selected kind: click = load (live while running), right click = save / rename / reset ----
        prow = QtWidgets.QGridLayout()
        prow.setSpacing(4)
        self.b_presets = []
        for i in range(PRESET_COUNT):
            b = QtWidgets.QPushButton()
            b.setMinimumHeight(30)
            b.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Fixed)   # long names are cut
            b.clicked.connect(lambda _=False, i=i: self._preset_load(i))
            b.setContextMenuPolicy(QtCore.Qt.CustomContextMenu)
            b.customContextMenuRequested.connect(lambda pos, i=i: self._preset_menu(i, pos))
            prow.addWidget(b, i // 2, i % 2)
            self.b_presets.append(b)
        f.addRow("Presets", prow)
        # ---- angle dependent load: one profile of a CSV file (only .csv files) ----
        self.angle_profiles = {}                    # name -> AngleLoad of the CSV file loaded last
        self.angle_cur = Profile(kind="angle")      # angle_csv / angle_name / angle_deg / angle_nm in use
        self.e_angle_file = QtWidgets.QLineEdit()
        self.e_angle_file.setReadOnly(True)
        self.e_angle_file.setPlaceholderText("no CSV file")
        self.b_angle_csv = QtWidgets.QPushButton("Load CSV...")
        self.b_angle_csv.setToolTip("CSV file with the load [Nm] over the mechanical angle [deg]: a column 'angle_deg' and one "
                                    "column per profile (or a 'profile' column), ';' ',' or tab, decimal comma allowed.\n"
                                    "The profile is resampled to the firmware table (128 points per revolution, linear, "
                                    "the last point joins the first one); 0 deg = encoder zero of the alignment.")
        self.b_angle_csv.clicked.connect(self._angle_load_csv)
        self.b_angle_edit = QtWidgets.QPushButton("Edit...")
        self.b_angle_edit.setToolTip("open the CSV profile in the angle load profile editor (File > Angle load profile "
                                     "editor): draw the load with the mouse, save it as CSV, use it here")
        self.b_angle_edit.clicked.connect(lambda: self._angle_editor(edit_current=True))
        w = QtWidgets.QWidget()
        hl = QtWidgets.QHBoxLayout(w)
        hl.setContentsMargins(0, 0, 0, 0)
        hl.addWidget(self.e_angle_file, 1)
        hl.addWidget(self.b_angle_csv)
        hl.addWidget(self.b_angle_edit)
        self.w_angle_file = w
        f.addRow("CSV file", w)
        self.c_angle = QtWidgets.QComboBox()
        self.c_angle.setToolTip("profile (column) of the CSV file; while running: applied live")
        self.c_angle.currentIndexChanged.connect(self._angle_selected)
        f.addRow("CSV profile", self.c_angle)
        self.l_angle_info = QtWidgets.QLabel("")
        self.l_angle_info.setWordWrap(True)
        self.l_angle_info.setStyleSheet("color:#555")
        f.addRow(self.l_angle_info)
        self.fields = {}
        self.rows = {}
        for key, label, unit, step, dec, kinds in PARAMS:
            sp = QtWidgets.QDoubleSpinBox()
            sp.setRange(*self.limits.range(FIELD_LIMITS.get(key, "torque_nm")))
            sp.setSingleStep(step)
            sp.setDecimals(dec)
            if unit:
                sp.setSuffix(" " + unit)
            sp.setKeyboardTracking(False)            # a typed value is taken (and written live) on Enter / focus out
            sp.valueChanged.connect(self._preview)
            sp.valueChanged.connect(lambda _v, k=key: self._profile_live(k))
            lab = QtWidgets.QLabel(label)
            f.addRow(lab, sp)
            self.fields[key] = sp
            self.rows[key] = (lab, sp, kinds)
        # ---- sliders under some fields (FIELD_SLIDERS; drag = live while running, at most every FIELD_SLIDER_MS) ----
        self.field_sliders = {}
        for key, (kinds, what) in FIELD_SLIDERS.items():
            fs = FieldSlider(self.fields[key], what)
            f.insertRow(f.getWidgetPosition(self.fields[key])[0] + 1, fs.label, fs)
            self.field_sliders[key] = fs
        self._set_fields(Profile(), quiet=True)       # start with the defaults of a profile (all times > 0)
        left.addWidget(g)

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

        # ---- encoder: alignment / check result ----
        ge = QtWidgets.QGroupBox("Encoder (QEI)")
        ve = QtWidgets.QVBoxLayout(ge)
        self.l_enc = QtWidgets.QLabel("Encoder: -")
        self.l_enc.setWordWrap(True)
        ve.addWidget(self.l_enc)
        self.b_align = QtWidgets.QPushButton("Re-align encoder")
        self.b_align.setToolTip("Motor stopped: hold the rotor at electrical zero, turn it one revolution forward and back "
                                "(counts / revolution, direction, lost counts), reset the QEI count to 0 at zero.\n"
                                "The firmware does this by itself after power-up.")
        self.b_align.clicked.connect(self._realign)
        ve.addWidget(self.b_align)
        left.addWidget(ge)

        self.status = QtWidgets.QLabel("disconnected")
        self.status.setWordWrap(True)
        left.addWidget(self.status)
        left.addStretch(1)

        # combo boxes as wide as their longest entry (the panel scrolls instead of cutting the text)
        for cb in left_w.findChildren(QtWidgets.QComboBox):
            cb.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToContents)

        right = QtWidgets.QVBoxLayout(right_w)
        right.setContentsMargins(4, 0, 0, 0)
        tiles = QtWidgets.QGridLayout()
        right.addLayout(tiles)
        specs = [("t", "Torque", "Nm"), ("n", "Speed", "rpm"), ("p", "Mechanical power", "W"),
                 ("pe", "Electrical power (dyno inverter)", "W"), ("q", "Quadrant (dyno machine)", ""),
                 ("v", "Bus voltage / Iq", ""), ("s", "State", ""), ("ts", "Torque sensor", "Nm  (not connected)")]
        self.val = {}
        self.mm_lbl = {}                            # tile key -> small min/max label
        # meters: tile key -> [Meter]; value key (min / max) -> Meter; ranges from the limits (_meter_ranges)
        self.m_vdc = Meter("#546e7a", 0.0, VDC_METER_MAX, unit="V")
        self.m_iq = Meter("#9467bd", unit="A")
        meters = {"t": [Meter("#1f77b4")], "n": [Meter("#2ca02c")], "p": [Meter("#c2185b")],
                  "pe": [Meter("#ff8c00")], "q": [Meter("#1565c0", kind="quadrant")],
                  "v": [self.m_vdc, self.m_iq], "s": [Meter(STATE_COLORS["INIT"], kind="status")],
                  "ts": [Meter("#00897b")]}
        self.meter_of = {"t": meters["t"][0], "n": meters["n"][0], "p": meters["p"][0], "pe": meters["pe"][0],
                         "vdc": self.m_vdc, "iq": self.m_iq, "ts": meters["ts"][0]}
        for i, (k, t, u) in enumerate(specs):
            box = meter_tile(t, u, meters[k])
            lab = meters[k][0]
            self.val[k] = (box, lab)
            if k == "ts":                           # unit line: model / rating; speed, angle, power: tool tip
                self.l_ts_unit = box.layout().itemAt(1).widget()
                self.ts_box = box
                self._ts_detail("")
            if k in MINMAX_TILES:
                self.mm_lbl[k] = minmax_label(box.layout())
            tiles.addWidget(box, i // 4, i % 4)
        self.mm = {}                                # value key -> [min, max]
        self.b_mm_reset = QtWidgets.QPushButton("Reset min / max")
        self.b_mm_reset.setToolTip("Clear the min / max values shown under the displays")
        self.b_mm_reset.clicked.connect(self._minmax_reset)
        tiles.addWidget(self.b_mm_reset, len(specs) // 4, len(specs) % 4)
        self._meter_ranges()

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
        self.c_ts = p1.plot(pen=pg.mkPen("#00897b", width=2), name="torque sensor", connect="finite")
        p2 = gl.addPlot(row=1, col=0)
        p2.setLabel("left", "Speed", "rpm")
        p2.showGrid(x=True, y=True)
        p2.addLegend()
        p2.setXLink(p1)
        self.c_sp = p2.plot(pen=pg.mkPen("g", width=2), name="speed")
        self.c_ref_s = p2.plot(pen=pg.mkPen("r", style=QtCore.Qt.DashLine), name="reference")
        self.c_ts_n = p2.plot(pen=pg.mkPen("#00897b", width=1), name="torque sensor", connect="finite")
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

    def _left_need(self):
        """width of the input panel with every text complete (plus room for its vertical scroll bar)"""
        return self.left_w.sizeHint().width() + self.left_scroll.verticalScrollBar().sizeHint().width() + 4

    def _fit_left_panel(self, restore=True):
        """The input panel never gets narrower than its contents need; at start-up the splitter position saved at the
        last close, else just that width.  Again after a mode switch (other fields, other texts)."""
        need = self._left_need()
        self.left_scroll.setMinimumWidth(need)
        state = self.settings.value("splitter") if restore else None
        if state is not None and self.split.restoreState(state):
            return
        sizes = self.split.sizes()
        if sizes[0] < need:
            self.split.setSizes([need, max(1, sum(sizes) - need)])

    # ---------------------------------------------------------------- menu
    def _action(self, menu, text, slot, shortcut=None):
        a = menu.addAction(text)
        a.triggered.connect(lambda _=False: slot())
        if shortcut:
            a.setShortcut(shortcut)
        return a

    def _build_menu(self):
        m = self.menuBar().addMenu("&File")
        self._action(m, "&Load profile...", self._load, "Ctrl+O")
        self._action(m, "&Save profile...", self._save, "Ctrl+S")
        m.addSeparator()
        self._action(m, "&Import limits (JSON)...", self._limits_import)
        self._action(m, "&Export limits (JSON)...", self._limits_export)
        self._action(m, "Show &limits...", self._limits_show)
        self._action(m, "Limits: &hardware range", self._limits_reset)
        m.addSeparator()
        self._action(m, "&Angle load CSV profiles...", self._angle_csv)
        self._action(m, "Angle load profile &editor...", self._angle_editor, "Ctrl+E")
        self.a_record = self._action(m, "&Record CSV...", self._record, "Ctrl+R")
        self.a_record.setCheckable(True)
        m.addSeparator()
        self._action(m, "&Firmware update (boot loader)...", self._firmware_update)
        m.addSeparator()
        self._action(m, "E&xit", self.close, "Ctrl+Q")

        m = self.menuBar().addMenu("&Settings")
        self.a_conn = self._action(m, "&Connect", self._toggle_connect, "Ctrl+K")
        self.a_auto = self._action(m, "&Auto-connect (search all ports)", self._auto_connect, "Ctrl+Shift+K")
        self.a_auto_start = m.addAction("Auto-connect at s&tartup")
        self.a_auto_start.setCheckable(True)
        self.a_auto_start.setChecked(self.settings.value("autoconnect", True, type=bool))
        self.a_auto_start.toggled.connect(lambda v: self.settings.setValue("autoconnect", v))
        m.addSeparator()
        self.a_settings = self._action(m, "Connection &settings...", self._connection_settings, "Ctrl+,")

        m.addSeparator()
        self._action(m, "Torque se&nsor (Magtrol TS)...", self._ts_dialog, "Ctrl+T")
        self.a_ts_start = m.addAction("Connect torque sensor at sta&rtup")
        self.a_ts_start.setCheckable(True)
        self.a_ts_start.setChecked(self.settings.value("ts/autoconnect", True, type=bool))
        self.a_ts_start.toggled.connect(lambda v: self.settings.setValue("ts/autoconnect", v))

        m.addSeparator()
        self._action(m, "Auto-&tune controllers...", self._auto_tune)
        m.addSeparator()
        self._action(m, "Program &boot loader (MPLAB IPE)...", self._ipe_program)

        m = self.menuBar().addMenu("&Help")
        self._action(m, "&Quick help", self._help, "F1")
        self._action(m, "&About", self._about)

        self.l_conn = QtWidgets.QLabel("not connected")
        self.statusBar().addPermanentWidget(self.l_conn)

    # ---------------------------------------------------------------- torque sensor (Magtrol TS, dyno_torque.py)
    def _ts_dialog(self):
        if not hasattr(self, "ts_dlg"):
            self.ts_dlg = TorqueSensorDialog(self)
        self.ts_dlg.show()
        self.ts_dlg.raise_()

    def _ts_sim_source(self):
        """simulator: the shaft torque / speed of the simulated dyno (machine convention)"""
        last = self.link.last if self.link else None
        return (last.get("dyno.torqueNm", 0.0), last.get("dyno.speedRpm", 0.0)) if last else (0.0, 0.0)

    def ts_connect(self, port, baud=None):
        """connect the torque sensor on 'port' (SIM_PORT: simulator) at 'baud' (default: the one set last);
        '' or the error text"""
        self.ts_disconnect()
        baud = int(baud or self.ts_baud)
        try:
            self.ts = SimTorqueSensor(self._ts_sim_source) if port == SIM_PORT else TorqueSensor(port, baud)
        except Exception as e:  # noqa: BLE001
            self.ts = None
            return f"torque sensor on {port} @ {baud} not connected: {e}"
        self.ts_port, self.ts_baud = port, baud
        self.settings.setValue("ts/port", port)
        self.settings.setValue("ts/baud", baud)
        self.l_ts_unit.setText(f"Nm  ({self.ts.model}" + (f", {self.ts.rated_nm:g} Nm rated)" if self.ts.rated_nm else ")"))
        self._minmax_reset_key("ts")
        self._meter_ranges()
        if hasattr(self, "ts_dlg"):
            self.ts_dlg.refresh()
        return ""

    def ts_disconnect(self):
        if self.ts is not None:
            self.ts.close()
            self.ts = None
        self.l_ts_unit.setText("Nm  (not connected)")
        self._meter_ranges()
        if hasattr(self, "ts_dlg"):
            self.ts_dlg.refresh()

    def ts_set_sign(self, sign):
        self.ts_sign = -1 if sign < 0 else 1
        self.settings.setValue("ts/sign", self.ts_sign)
        self._minmax_reset_key("ts")

    def ts_value(self):
        """the newest sensor values in the machine convention (torque sign set in the dialog), None without data"""
        d = self.ts.latest() if self.ts is not None else None
        if d is not None:
            d["torque"] *= self.ts_sign
            d["power"] *= self.ts_sign
        return d

    def _ts_auto_connect(self):
        """at startup: the port used last (or given with --ts-port), else the first Magtrol port; simulator with --sim"""
        try:
            ports = [dev for dev, _ in list_sensor_ports()]
        except Exception:  # noqa: BLE001
            ports = []
        arg = getattr(self.args, "ts_port", None)
        if arg:
            port = arg
        elif self.ts_port in ports:
            port = self.ts_port
        elif ports:
            port = ports[0]
        elif self.sim:
            port = SIM_PORT
        else:
            return
        err = self.ts_connect(port)
        if err:
            self._msg(err)

    def _ts_show(self):
        """the torque sensor tile (10 Hz, also without the dyno)"""
        lab = self.val["ts"][1]
        if self.ts is None:
            lab.setText("--")
            lab.setValue(None)
            lab.setColors()
            self._ts_detail("")
            return
        d = self.ts_value()
        if d is None:
            lab.setText("no data")
            lab.setValue(None)
            lab.setColors("#c62828")
            self._ts_detail(self.ts.error or "waiting for the sensor")
            return
        tq = self._sgn_t() * d["torque"]
        lab.setText(f"{tq:+.4f}")
        lab.setValue(tq)
        rated = self.ts.rated_nm
        if d["bite"]:
            lab.setColors("#e65100")
            note = "  B.I.T.E. test"
        elif rated and abs(d["torque"]) > PEAK_FACTOR * rated:
            lab.setColors("white", "#c62828")
            note = f"  OVERLOAD > {PEAK_FACTOR * rated:g} Nm"
        elif rated and abs(d["torque"]) > rated:
            lab.setColors("#c62828")
            note = f"  above the rated {rated:g} Nm"
        else:
            lab.setColors()
            note = ""
        power = "" if d["bite"] else f"   {self._sgn_t() * d['power']:+.2f} W"
        self._ts_detail(f"{d['speed']:+.1f} rpm   {d['angle']:.1f} deg{power}{note}")
        if not d["bite"]:
            self._minmax_update({"ts": tq})

    def _ts_detail(self, text):
        """speed / angle / power or the error of the torque sensor: in the tool tip of its tile"""
        self.ts_box.setToolTip("Magtrol TS torque sensor on its own USB port (Settings > Torque sensor...): shaft torque "
                               "measured between DUT and dyno, shown in the same convention as 'Torque'"
                               + (f"\n\n{text.strip()}" if text else ""))

    def _sgn_t(self):
        """+1: machine convention, -1: DUT convention (checkbox; motor operation always the machine's own)"""
        motor = (self.run_mode if self.running else self._op_mode()) == "motor"
        return 1.0 if (motor or not self.c_dut.isChecked()) else -1.0

    def _auto_tune(self):
        if not self.link:
            QtWidgets.QMessageBox.information(self, "Auto-tune", "Connect to the dyno (or the simulator) first.")
            return
        if self.running:
            QtWidgets.QMessageBox.information(self, "Auto-tune", "Stop the running profile first.")
            return
        self.timer.stop()                           # the tuning thread is the only user of the link now
        try:
            TuneDialog(self.link, self).exec_()
        finally:
            if self.link:
                self.timer.start(50)

    def _connection_settings(self):
        dlg = ConnectionDialog(self.port, self.elf, self.baud, self.sim, self.link is not None, self)
        if dlg.exec_() != QtWidgets.QDialog.Accepted:
            return False
        self.port, self.elf, self.baud, self.sim = dlg.values()
        return True

    def _help(self):
        QtWidgets.QMessageBox.information(self, "Quick help", (
            "1. Settings > Connection settings: COM port (or auto-detect), ELF file and baud rate, or the simulator.\n"
            "2. Settings > Connect, or Auto-connect to search all COM ports for the dyno.\n"
            "3. Operating mode switch:\n"
            "   DYNO: pick a profile kind and its parameters, then press START.\n"
            "   MOTOR: speed or torque control; START runs the motor right away on the encoder and ramps the reference "
            "from 0 to the setpoint; setpoint and ramp apply live.\n"
            "   STOP lets the motor coast (both modes).\n\n"
            "Encoder: after power-up the firmware aligns the rotor to electrical zero, checks the encoder with one "
            "revolution forward and back (the motor moves!) and resets the QEI count to 0. 'Re-align encoder' repeats it.\n\n"
            "Settings > Torque sensor: the Magtrol TS torque sensor on its own USB port (needs 24 V on its M12 "
            "connector): tile 'Torque sensor', teal curves in the torque / speed graphs, CSV columns ts.*; sign, filter, "
            "tare, B.I.T.E. in the dialog.\n\n"
            "Settings > Auto-tune controllers: step response tuning of the current and speed controllers.\n\n"
            "File menu: load / save profiles (JSON), view angle load CSV profiles, record measurements to CSV.\n\n"
            "See README.md for profile definitions, sign conventions and safety notes."))

    def _about(self):
        QtWidgets.QMessageBox.about(self, "About miniDyno", "miniDyno 3.0\nControl GUI (PyQt5 + pyqtgraph + pyx2cscope)")

    # ---------------------------------------------------------------- helpers
    MSG_HOLD_S = 4.0                    # a user action's message stays this long before the poll status replaces it

    def _msg(self, text):
        """message of a user action (or an error): shown, and kept MSG_HOLD_S against the periodic status"""
        self.status.setText(text)
        self._msg_until = time.time() + self.MSG_HOLD_S

    def _status(self, text):
        """periodic status from the poll loop: does not overwrite a recent user message"""
        if time.time() >= getattr(self, "_msg_until", 0.0):
            self.status.setText(text)

    def _kind(self):
        return self.c_kind.currentData()

    def _fill_kinds(self, mode, select=None):
        """the profile kinds of the operating mode in the Kind combo (dyno: loads, motor: drive profiles)"""
        labels = MOTOR_PROFILE_LABELS if mode == "motor" else PROFILE_LABELS
        keep = select or self.c_kind.currentData()
        self.c_kind.blockSignals(True)
        self.c_kind.clear()
        for k, v in labels.items():
            self.c_kind.addItem(v, k)
        i = self.c_kind.findData(keep)
        self.c_kind.setCurrentIndex(i if i >= 0 else 0)
        self.c_kind.blockSignals(False)

    def _kind_changed(self, *_):
        k = self._kind()
        motor = self._op_mode() == "motor" if hasattr(self, "b_motor") else False
        loads = k in LOAD_KINDS
        if not motor and k:
            self.settings.setValue("dyno_kind", k)
        self.c_mode.setEnabled(not loads and not self.running)
        self._preset_refresh()
        torque = loads or self.c_mode.currentData() == "torque"
        for key, (lab, sp, kinds) in self.rows.items():
            vis = (k in kinds) and (torque or key not in TORQUE_ONLY)     # activation / ramp: torque control only
            vis = vis and not (motor and key in DYNO_ONLY)                 # motor: no activation gate, no load sign
            lab.setVisible(vis)
            sp.setVisible(vis)
        angle = k == "angle"                            # the load over the angle: a CSV profile
        for w in (self.w_angle_file, self.c_angle):
            w.setVisible(angle)
            self.f_profile.labelForField(w).setVisible(angle)
        self.l_angle_info.setVisible(angle)
        self.rows["level"][0].setText("Torque at standstill" if k == "curve" else "Level")
        self.rows["active_ramp_s"][0].setText("Torque ramp at the start" if motor else "Torque ramp at activation")
        unit = "rpm" if not torque else "Nm"
        rng = self.limits.range(ref_limit_key(k, self.c_mode.currentData()))
        for key in ("level", "low", "high"):
            sp = self.fields[key]
            sp.setSuffix(" " + unit)
            sp.blockSignals(True)
            sp.setRange(*rng)                       # speed or torque limits of the references
            sp.blockSignals(False)
        for key, fs in self.field_sliders.items():      # the sliders: only for their profile kinds (FIELD_SLIDERS)
            fs.setRowVisible(k in FIELD_SLIDERS[key][0] and not motor)
        self._field_sliders_sync()
        self._preview()
        QtCore.QTimer.singleShot(0, lambda: self._fit_left_panel(restore=False))   # other labels / fields: other width

    # ---------------------------------------------------------------- operating mode / motor operation
    def _op_mode(self):
        return "motor" if self.b_motor.isChecked() else "dyno"

    def _mode_switched(self, *_):
        motor = self._op_mode() == "motor"
        self.settings.setValue("op_mode", self._op_mode())
        self.g_motor.setVisible(motor)
        self.c_dut.setEnabled(not motor)                 # motor operation: always the machine's own torque / power
        self.setWindowTitle(f"miniDyno 3.0  -  {'MOTOR' if motor else 'DYNO'} mode")
        if motor:
            self._motor_profile_changed()                # Kind follows the motor profile selector
        else:
            self._fill_kinds("dyno", self.settings.value("dyno_kind", "trap"))
            self._profile_box(True, kind_row=True)
            self._kind_changed()
        self._preview()
        QtCore.QTimer.singleShot(0, lambda: self._fit_left_panel(restore=False))   # other fields: other width

    def _profile_box(self, visible, kind_row):
        self.g_profile.setVisible(visible)
        self.g_profile.setTitle("Profile" if kind_row else "Motor profile (firmware profile engine, drives the shaft)")
        self.c_kind.setVisible(kind_row)
        self.f_profile.labelForField(self.c_kind).setVisible(kind_row)

    def _motor_engine(self):
        """motor operation with a profile (trapezoid, pulsating torque, torque-speed curve) instead of the setpoint"""
        return self.c_mprof.currentData() != "const"

    def _motor_profile_changed(self, *_):
        kind = self.c_mprof.currentData()
        self.settings.setValue("motor_profile", kind)
        if self._op_mode() != "motor":
            return
        engine = kind != "const"
        for w in (self.c_mctl, self.fm.labelForField(self.c_mctl), self.l_mnote):
            w.setVisible(not engine)
        self._motor_control_changed()
        if engine:
            self._fill_kinds("motor", kind)
            self._kind_changed()
        self._profile_box(engine, kind_row=False)
        self._preview()

    def _motor_control(self):
        return self.c_mctl.currentData()

    def _motor_control_changed(self, *_):
        ctl = self._motor_control()
        engine = self._motor_engine()
        for lab, sp, ctls in self.mrows.values():
            lab.setVisible((ctl in ctls) and not engine)  # the setpoint fields: constant setpoint only
            sp.setVisible((ctl in ctls) and not engine)
        self._preview()

    def _motor_values(self):
        """(control, setpoint, ramp, torque limit [Nm], speed limit [rpm]) of the motor panel"""
        g = {k: sp.value() for k, sp in self.mfields.items()}
        if self._motor_control() == "speed":
            return "speed", g["speed"], g["speed_ramp"], g["torque_limit"], DEFAULT_SPEED_LIMIT_RPM
        return "torque", g["torque"], g["torque_ramp"], g["torque_limit"], g["speed_limit"]

    def _motor_live(self, *_):
        """a motor panel value changed: preview, and while the motor runs straight to the firmware"""
        self._preview()
        if not (self.link and self.running and self.run_mode == "motor" and not self.run_engine):
            return
        _, sp, ramp, tlim, slim = self._motor_values()
        try:
            self.link.set_motor_limits(tlim, slim)
            self.link.set_motor_ramp(ramp)
            self.link.set_motor_setpoint(sp)
        except Exception as e:  # noqa: BLE001
            self._msg(f"setpoint not written: {e}")

    def _set_running(self, on):
        self.running = on
        for w in (self.b_dyno, self.b_motor, self.c_mprof, self.c_mctl, self.c_kind, self.c_mode):
            w.setEnabled(not on)                         # no mode / control / profile kind switch while the motor runs
        if not on:
            self._kind_changed()                         # the mode combo stays disabled for the load models

    def _profile_live(self, key):
        """a profile value changed while a profile runs (dyno, or motor with a profile): to the firmware engine at once"""
        if not (self.link and self.running and self.run_engine):
            return
        label = self.rows[key][0].text()
        try:
            self.link.update_live(self._from_ui(), [key])
            self._msg(f"applied live: {label} = {self.fields[key].value():g}{self.fields[key].suffix()}")
        except Exception as e:  # noqa: BLE001
            self._msg(f"not applied: {label}: {e}")

    def _field_sliders_sync(self):
        """slider ranges / positions from their fields (ranges follow the limits and torque / speed control)"""
        for fs in self.field_sliders.values():
            fs.sync()

    def _realign(self):
        if not self.link:
            self._msg("not connected")
            return
        if self.running:
            self._msg("stop the motor first")
            return
        try:
            self.link.realign()
            self._msg("encoder alignment: the rotor is held and turns one revolution forward and back (about 3 s)")
        except Exception as e:  # noqa: BLE001
            self._msg(f"re-align: {e}")

    def _from_ui(self) -> Profile:
        g = {k: sp.value() for k, sp in self.fields.items()}
        p = Profile(mode=self.c_mode.currentData(), kind=self._kind())
        for k in ("level", "low", "high", "t_delay", "t_rise", "t_high", "t_fall", "t_low", "t0", "fan_k",
                  "blend_rpm", "load_max_nm", "torque_limit_nm", "torque_slew_nmps", "speed_limit_rpm",
                  "active_rpm", "active_ramp_s"):
            setattr(p, k, g[k])
        p.repeat = int(g["repeat"])
        p.no_load_rpm = g["no_load_rpm"]
        a = self.angle_cur                              # the CSV profile of the angle load (kept with every kind)
        p.angle_csv, p.angle_name, p.angle_deg, p.angle_nm = a.angle_csv, a.angle_name, list(a.angle_deg), list(a.angle_nm)
        if self._op_mode() == "motor":
            p.drive = True                              # the machine drives: no activation gate, no load sign
            p.active_rpm = 0.0
        return p

    def _to_ui(self, p: Profile):
        i = self.c_kind.findData(p.kind)
        if i < 0:
            raise ValueError(f"profile kind '{p.kind}' is not available in {self._op_mode()} mode")
        self.c_kind.setCurrentIndex(i)
        self.c_mode.setCurrentIndex(0 if p.mode == "torque" else 1)
        self._set_fields(p)
        self._kind_changed()

    def _set_fields(self, p: Profile, quiet: bool = False):
        """the value fields from a profile; quiet: without their signals (no preview / live write per field)"""
        vals = {k: float(getattr(p, k)) for k in (
            "level", "low", "high", "t_delay", "t_rise", "t_high", "t_fall", "t_low", "repeat", "t0", "fan_k",
            "blend_rpm", "load_max_nm", "torque_limit_nm", "torque_slew_nmps", "speed_limit_rpm",
            "active_rpm", "active_ramp_s", "no_load_rpm")}
        for k, v in vals.items():
            sp = self.fields[k]
            if quiet:
                sp.blockSignals(True)
            sp.setValue(v)
            if quiet:
                sp.blockSignals(False)
        self._field_sliders_sync()
        if p.kind == "angle" or not self.angle_cur.angle_nm:   # other kinds keep the CSV profile chosen last
            self._angle_set(p)

    # ---------------------------------------------------------------- angle dependent load (CSV)
    def _angle_path(self, path):
        """a relative CSV path (the default presets) is next to this program"""
        if path and not os.path.isabs(path):
            return os.path.join(os.path.dirname(os.path.abspath(__file__)), path)
        return path

    def _angle_set(self, p: Profile):
        """the angle load of a profile / preset (its stored points) into the CSV widgets; the file, when it is there,
        offers its other profiles"""
        a = self.angle_cur
        a.angle_csv, a.angle_name, a.angle_deg, a.angle_nm = p.angle_csv, p.angle_name, list(p.angle_deg), list(p.angle_nm)
        path = self._angle_path(p.angle_csv)
        try:
            self.angle_profiles = load_angle_csv(path) if path and os.path.isfile(path) else {}
        except Exception:  # noqa: BLE001 - the stored points are used anyway
            self.angle_profiles = {}
        names = list(self.angle_profiles)
        if p.angle_name and p.angle_name not in names:
            names.append(p.angle_name)                  # only stored in the preset / profile file
        self.c_angle.blockSignals(True)
        self.c_angle.clear()
        self.c_angle.addItems(names)
        if p.angle_name:
            self.c_angle.setCurrentIndex(names.index(p.angle_name))
        self.c_angle.blockSignals(False)
        self.e_angle_file.setText(os.path.basename(p.angle_csv) if p.angle_csv else "")
        self.e_angle_file.setToolTip(path or "")
        self._angle_info()

    def _angle_load_csv(self):
        start = self.settings.value("angle_csv_dir", "") or os.path.dirname(self._angle_path(self.angle_cur.angle_csv) or "")
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Angle dependent load - CSV file", start, "CSV files (*.csv)")
        if path:
            self._angle_open(path)

    def _angle_open(self, path, name=None, select_kind=False):
        """CSV file 'path' into the Profile box, profile 'name' (None: the one in use if the file has it, else the
        first); select_kind: also switch Kind to the angle load when nothing runs (the angle load editor)"""
        try:
            profiles = load_angle_csv(path)
        except Exception as e:  # noqa: BLE001
            QtWidgets.QMessageBox.warning(self, "Angle dependent load", f"{path}\n\nnot loaded:\n{e}")
            return
        if select_kind and not self.running:
            if self._op_mode() == "motor":
                i = self.c_mprof.findData("angle")
                if i >= 0:
                    self.c_mprof.setCurrentIndex(i)
            else:
                self.c_kind.setCurrentIndex(self.c_kind.findData("angle"))
        self.settings.setValue("angle_csv_dir", os.path.dirname(path))
        self.angle_profiles = profiles
        names = list(profiles)
        keep = name if name in profiles else (self.angle_cur.angle_name if self.angle_cur.angle_name in profiles
                                              else names[0])
        self.angle_cur.angle_csv = path
        self.e_angle_file.setText(os.path.basename(path))
        self.e_angle_file.setToolTip(path)
        self.c_angle.blockSignals(True)
        self.c_angle.clear()
        self.c_angle.addItems(names)
        self.c_angle.setCurrentIndex(names.index(keep))
        self.c_angle.blockSignals(False)
        self._angle_selected()
        self._msg(f"angle load CSV {os.path.basename(path)}: {len(names)} profile(s) - {', '.join(names)}")

    def _angle_selected(self, *_):
        name = self.c_angle.currentText()
        pr = self.angle_profiles.get(name)
        if pr is None:
            return                                      # the stored profile: its points stay
        a = self.angle_cur
        old = (a.angle_name, list(a.angle_deg), list(a.angle_nm))
        a.angle_name, a.angle_deg, a.angle_nm = name, list(pr.angle), list(pr.load)
        self._angle_info()
        self._preview()
        if (self.link and self.running and self.run_engine and self._kind() == "angle"
                and (a.angle_name, a.angle_deg, a.angle_nm) != old):
            p = self._from_ui()
            if not self._within_limits(p, f"CSV profile '{name}'"):
                return
            try:
                self.link.update_live(p, ["angle_table"])
                self._msg(f"applied live: angle load = CSV profile '{name}'")
            except Exception as e:  # noqa: BLE001
                self._msg(f"not applied: angle load: {e}")

    def _angle_info(self):
        a = self.angle_cur
        if not a.angle_nm:
            self.l_angle_info.setText("no CSV profile - Load CSV...")
            self.l_angle_info.setStyleSheet("color:#c62828")
            return
        span = max(a.angle_deg) - min(a.angle_deg)
        stored = "" if a.angle_name in self.angle_profiles else "  (points stored in the preset / profile file)"
        fold = "\nangles beyond one revolution are folded into 0 ... 360 deg" if span > 360.0 + 1e-9 else ""
        self.l_angle_info.setText(f"{len(a.angle_nm)} points, {min(a.angle_deg):g} ... {max(a.angle_deg):g} deg, "
                                  f"{min(a.angle_nm):.4g} ... {max(a.angle_nm):.4g} Nm; firmware table "
                                  f"{ANGLE_TABLE_N} points ({360.0 / ANGLE_TABLE_N:.2f} deg){stored}{fold}")
        self.l_angle_info.setStyleSheet("color:#555")

    # ---------------------------------------------------------------- limits (min / max of every setting)
    def _initial_limits(self):
        """the limits file used last (settings), else limits.json next to the program, else the hardware range"""
        for path in (self.settings.value("limits_file", ""), DEFAULT_LIMITS):
            if path and os.path.isfile(path):
                try:
                    return Limits.load(path), path, ""
                except Exception as e:  # noqa: BLE001
                    return Limits(), "", f"limits file {path} not used ({e}): hardware range"
        return Limits(), "", ""

    def _apply_limits(self):
        """the spin box ranges from the limits (Qt moves a value outside the new range to the nearest end)"""
        for key, sp in self.fields.items():
            if key in ("level", "low", "high"):
                lk = ref_limit_key(self._kind(), self.c_mode.currentData())
            else:
                lk = FIELD_LIMITS[key]
            sp.blockSignals(True)
            sp.setRange(*self.limits.range(lk))
            sp.blockSignals(False)
        for key, _, _, lk, *_ in MOTOR_PARAMS:
            sp = self.mfields[key]
            sp.blockSignals(True)
            sp.setRange(*self.limits.range(lk))
            sp.blockSignals(False)
        self._preset_refresh()                          # presets outside the new limits are marked
        self._field_sliders_sync()
        self._preview()
        self._meter_ranges()
        if hasattr(self, "angle_ed"):
            self.angle_ed.refresh_limits()

    def _meter_ranges(self):
        """meter scales: torque / speed from the limits, power = their product, Iq = torque / Kt;
        the torque sensor: its rated torque (when known)"""
        tq = max(abs(x) for x in self.limits.range("torque_nm")) or DEFAULT_TORQUE_LIMIT_NM
        n = max(abs(x) for x in self.limits.range("speed_rpm")) or DEFAULT_SPEED_LIMIT_RPM
        pw = tq * n * 2.0 * math.pi / 60.0
        for key, lim in (("t", tq), ("n", n), ("p", pw), ("pe", pw), ("iq", tq / KT_NM_PER_A)):
            self.meter_of[key].setRange(-lim, lim)
        rated = self.ts.rated_nm if self.ts is not None and self.ts.rated_nm else tq
        self.meter_of["ts"].setRange(-rated, rated)
    def _limits_import(self):
        if self.running:
            self._msg("stop the motor before changing the limits")
            return
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Import limits", self.limits_path or DEFAULT_LIMITS,
                                                        "JSON (*.json)")
        if not path:
            return
        try:
            self.limits = Limits.load(path)
        except Exception as e:  # noqa: BLE001
            QtWidgets.QMessageBox.warning(self, "Import limits", f"{path}\n\nnot imported:\n{e}")
            return
        self.limits_path = path
        self.settings.setValue("limits_file", path)
        self._apply_limits()
        self._msg(f"limits imported from {path}")

    def _limits_export(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Export limits", self.limits_path or "limits.json",
                                                        "JSON (*.json)")
        if path:
            try:
                self.limits.save(path)
                self._msg(f"limits exported to {path}")
            except OSError as e:
                self._msg(f"export failed: {e}")

    def _limits_reset(self):
        if self.running:
            self._msg("stop the motor before changing the limits")
            return
        self.limits, self.limits_path = Limits(), ""
        self.settings.remove("limits_file")
        self._apply_limits()
        self._msg("limits: hardware range (no limits file)")

    def _limits_show(self):
        rows = "".join(f"<tr><td>{k}</td><td align=right>{lo:g}</td><td align=right>{hi:g}</td><td>{LIMIT_SPECS[k][1]}</td>"
                       f"<td>{LIMIT_SPECS[k][0]}</td></tr>" for k, (lo, hi) in self.limits.v.items())
        src = self.limits_path or "hardware range (no limits file)"
        QtWidgets.QMessageBox.information(self, "Limits", f"<b>{src}</b><table cellspacing=6><tr><th>key</th><th>min</th>"
                                          f"<th>max</th><th></th><th></th></tr>{rows}</table>")

    def _within_limits(self, p: Profile, what: str) -> bool:
        bad = self.limits.violations(p)
        if bad:
            self._msg(f"{what} not used - outside the limits: " + "; ".join(bad[:4]) + (" ..." if len(bad) > 4 else ""))
            return False
        return True

    # ---------------------------------------------------------------- presets
    def _preset_key(self, kind, slot):
        """settings key of a preset: dyno presets as before, motor presets separately"""
        return f"presets/motor/{kind}/{slot}" if self._op_mode() == "motor" else f"presets/{kind}/{slot}"

    def _preset(self, kind, slot):
        """(name, Profile) of a preset: the user's (settings), else the default"""
        raw = self.settings.value(self._preset_key(kind, slot), "")
        if raw:
            try:
                d = json.loads(raw)
                p = Profile.from_dict(d["profile"])
                if p.kind == kind:
                    return str(d["name"]), p
            except (ValueError, KeyError, TypeError):
                pass                                    # damaged / from an older version: the default
        return default_preset(kind, slot, motor=self._op_mode() == "motor")

    def _preset_store(self, kind, slot, name, p: Profile):
        self.settings.setValue(self._preset_key(kind, slot), json.dumps({"name": name, "profile": p.to_dict()}))

    def _preset_refresh(self):
        kind = self._kind()
        for i, b in enumerate(self.b_presets):
            name, p = self._preset(kind, i)
            bad = self.limits.violations(p)
            b.setText(f"{i + 1}  {name}" + ("  (!)" if bad else ""))
            b.setToolTip(f"Preset {i + 1}: {name}\n{preset_details(p)}\n"
                         + (f"\nOUTSIDE THE LIMITS - not usable: {'; '.join(bad)}\n" if bad else "")
                         + "\nClick: load this complete load profile (while running: applied live)\n"
                           "Right click: save the present settings here / rename / reset")

    def _preset_load(self, slot):
        kind = self._kind()
        name, p = self._preset(kind, slot)
        if not self._within_limits(p, f"preset {slot + 1} '{name}'"):
            return
        if not (self.running and self.run_engine):
            self._to_ui(p)                              # the complete load profile: kind, control, every value
            self._msg(f"preset {slot + 1} '{name}' loaded - START to run it")
            return
        if p.torque_mode != self._from_ui().torque_mode:
            self._msg(f"preset {slot + 1} '{name}' uses {'torque' if p.torque_mode else 'speed'} control: stop first")
            return
        self._set_fields(p, quiet=True)                 # one write of all values instead of one per field
        try:
            self.link.update_live(self._from_ui(), list(LIVE_PARAMS))
            self._msg(f"preset {slot + 1} '{name}' applied live")
        except Exception as e:  # noqa: BLE001
            self._msg(f"preset {slot + 1} not applied: {e}")
        self._preview()

    def _preset_menu(self, slot, pos):
        kind = self._kind()
        name, _ = self._preset(kind, slot)
        m = QtWidgets.QMenu(self)
        a_save = m.addAction(f"Save the present values to preset {slot + 1}...")
        a_ren = m.addAction("Rename...")
        m.addSeparator()
        a_def = m.addAction(f"Reset to the default ('{default_preset(kind, slot, self._op_mode() == 'motor')[0]}')")
        a = m.exec_(self.b_presets[slot].mapToGlobal(pos))
        if a is a_save:
            try:
                p = self._from_ui()
                p.validate()
            except Exception as e:  # noqa: BLE001
                self._msg(f"not saved: {e}")
                return
            new, ok = QtWidgets.QInputDialog.getText(
                self, f"Preset {slot + 1}", f"All present settings are stored:\n\n{preset_details(p)}\n\nName:", text=name)
            if ok:
                self._preset_store(kind, slot, new.strip() or name, p)
                self._msg(f"preset {slot + 1} '{new.strip() or name}' saved (complete load profile)")
        elif a is a_ren:
            new, ok = QtWidgets.QInputDialog.getText(self, f"Preset {slot + 1}", "Name:", text=name)
            if ok and new.strip():
                self._preset_store(kind, slot, new.strip(), self._preset(kind, slot)[1])
        elif a is a_def:
            self.settings.remove(self._preset_key(kind, slot))
            self._msg(f"preset {slot + 1} reset to the default")
        self._preset_refresh()

    def _preview(self, *_):
        if not hasattr(self, "c_pv"):
            return                                  # called while the window is still being built
        if self._op_mode() == "motor" and not self._motor_engine():   # the ramp from 0 to the setpoint after START
            ctl, sp, ramp, _, _ = self._motor_values()
            t_r = abs(sp) / ramp if ramp > 0 else 0.0
            self.pv.setLabel("bottom", "t after START [s]")
            self.pv.setLabel("left", f"reference [{'rpm' if ctl == 'speed' else 'Nm'}]")
            self.pv.setTitle("Motor reference: ramp from 0 to the setpoint", size="9pt")
            self.c_pv.setData([0.0, t_r, max(1.0, 2.0 * t_r)], [0.0, sp, sp])
            return
        try:
            xl, yl, x, y = self._from_ui().preview()
        except Exception:  # noqa: BLE001
            return
        self.pv.setLabel("bottom", xl)
        self.pv.setLabel("left", yl)
        self.pv.setTitle("Profile preview", size="9pt")
        self.c_pv.setData(x, y)

    def _angle_csv(self):
        if not hasattr(self, "angle_dlg"):
            self.angle_dlg = AngleCsvDialog(self)
        self.angle_dlg.show()
        self.angle_dlg.raise_()

    def _angle_editor(self, edit_current=False):
        """File > Angle load profile editor (edit_current: open the CSV profile of the Profile box in it)"""
        fresh = not hasattr(self, "angle_ed")
        if fresh:
            self.angle_ed = AngleEditorDialog(self)
        a = self.angle_cur
        path = self._angle_path(a.angle_csv)
        if (edit_current or fresh) and path and os.path.isfile(path) and not self.angle_ed.dirty \
                and (os.path.normcase(os.path.abspath(path)) != os.path.normcase(os.path.abspath(self.angle_ed.path or "."))
                     or a.angle_name != self.angle_ed.e_name.text()):
            self.angle_ed.open_file(path, a.angle_name)
        self.angle_ed.show()
        self.angle_ed.raise_()
        self.angle_ed.activateWindow()

    def _load(self):
        if self.running:
            self._msg("stop the motor before loading a profile (values can be changed live in the fields)")
            return
        p, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Load profile", "", "JSON (*.json)")
        if p:
            try:
                prof = Profile.load(p)
                if self._within_limits(prof, f"profile {os.path.basename(p)}"):
                    self._to_ui(prof)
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
        else:
            p, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Record CSV", "dyno_log.csv", "CSV (*.csv)")
            if p:
                self.log = CsvLog(p)
                self._msg(f"recording to {p} (File > Record CSV to stop)")
        self.a_record.setChecked(self.log is not None)

    # ---------------------------------------------------------------- link
    def _toggle_connect(self):
        if self.link:
            self._disconnect()
        else:
            self._connect()

    def _have_elf(self):
        if not self.elf and (not self._connection_settings() or not (self.elf or self.sim)):
            self._msg("not connected: select the ELF file of the firmware")
            return False
        return True

    def _auto_connect(self):
        if self.link or self.scan or not self._have_elf():
            return
        self._set_scanning(True)
        self.scan = ScanThread(self.baud, self)
        self.scan.progress.connect(self._msg)
        self.scan.result.connect(self._scan_done)
        self.scan.start()

    def _set_scanning(self, on):
        for a in (self.a_conn, self.a_auto, self.a_settings):
            a.setEnabled(not on)
        self.l_conn.setText("searching..." if on else "not connected")

    def _scan_done(self, found, report):
        self.scan.wait()
        self.scan = None
        self._set_scanning(False)
        if found:
            self._connect(*found, sim=False)
        else:
            self._msg("dyno not found (is it powered and flashed?)\n" + "\n".join(report or ["no COM ports present"]))

    def _connect(self, port=None, baud=None, sim=None):
        sim = self.sim if sim is None else sim
        port, baud = port or self.port, baud or self.baud
        if not sim:
            if not self._have_elf():
                return
            sim, port = self.sim, port or self.port             # the dialog may have changed them
            if not sim and not port:
                self._auto_connect()
                return
        try:
            self.link = open_link(port or None, self.elf or None, baud, self.args.motor, sim)
        except Exception as e:  # noqa: BLE001
            self._msg(f"connection failed: {e}")
            self.link = None
            return
        try:
            mismatch = self.link.check_firmware()
        except Exception as e:  # noqa: BLE001
            mismatch = f"check failed: {e}"
        if mismatch:
            box = QtWidgets.QMessageBox(QtWidgets.QMessageBox.Warning, "ELF file does not match the firmware",
                                        "The ELF file does not fit the firmware running on the board:\n"
                                        f"{mismatch}\n\nThe variables sit at other addresses: every value shown is wrong "
                                        "and every write changes some other variable.\n\nLoad the firmware built with "
                                        "this ELF into the board (Firmware update...), or select the matching ELF."
                                        f"\n\nELF: {self.elf}", parent=self)
            b_disc = box.addButton("Disconnect", QtWidgets.QMessageBox.AcceptRole)
            b_fw = box.addButton("Firmware update...", QtWidgets.QMessageBox.ActionRole)
            box.addButton("Continue anyway", QtWidgets.QMessageBox.RejectRole)
            box.setDefaultButton(b_disc)
            box.exec_()
            if box.clickedButton() is b_disc:
                self.link.close()
                self.link = None
                self._msg(f"not connected: ELF does not match the firmware ({mismatch})")
                return
            if box.clickedButton() is b_fw:                 # the boot request works without the matching ELF
                QtCore.QTimer.singleShot(0, self._firmware_update)
            self._msg(f"WARNING: ELF does not match the firmware ({mismatch})")
        self.link_port = "" if sim else port
        self.link_ok = not mismatch                     # False: no writes through this link's variable addresses
        self.a_conn.setText("Dis&connect")
        self.a_conn.setShortcut("Ctrl+K")
        self.l_conn.setText("connected: simulator" if sim else f"connected: {port} @ {baud}")
        if not mismatch:
            self._msg("connected")
        self.timer.start(50)

    # ---------------------------------------------------------------- min / max of the displays
    def _minmax_update(self, vals):
        for k, v in vals.items():
            try:
                v = float(v)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(v):
                continue
            mm = self.mm.get(k)
            if mm is None:
                self.mm[k] = [v, v]
            else:
                mm[0] = min(mm[0], v)
                mm[1] = max(mm[1], v)
        self._minmax_show()

    def _minmax_show(self):
        for tile, items in MINMAX_TILES.items():
            lo, hi = [], []
            for k, fmt, suf in items:
                mm = self.mm.get(k)
                lo.append(fmt.format(mm[0]) + suf if mm else "--")
                hi.append(fmt.format(mm[1]) + suf if mm else "--")
            self.mm_lbl[tile].setText(f"min {' / '.join(lo)}   max {' / '.join(hi)}")
        for k, m in self.meter_of.items():
            m.setMarks(self.mm.get(k))

    def _minmax_reset(self):
        self.mm.clear()
        self._minmax_show()

    def _minmax_reset_key(self, key):
        self.mm.pop(key, None)
        self._minmax_show()

    def _disconnect(self):
        self.timer.stop()
        if self.link:
            self._stop()
            self.link.close()
        self.link = None
        self.link_port = ""
        self.a_conn.setText("&Connect")
        self.a_conn.setShortcut("Ctrl+K")
        self.l_conn.setText("not connected")
        self._msg("disconnected")

    # ---------------------------------------------------------------- firmware update (boot loader)
    def _firmware_update(self):
        if self.running:
            QtWidgets.QMessageBox.information(self, "Firmware update", "Stop the motor first.")
            return
        if not hasattr(self, "fw_dlg"):
            self.fw_dlg = FirmwareDialog(self)
        self.fw_dlg.show()
        self.fw_dlg.raise_()

    def _ipe_program(self):
        """first installation / recovery: boot loader (+ firmware) with a programmer through MPLAB X IPE"""
        if self.running:
            QtWidgets.QMessageBox.information(self, "Program boot loader", "Stop the motor first.")
            return
        if not hasattr(self, "ipe_dlg"):
            self.ipe_dlg = IpeDialog(self)
        self.ipe_dlg.show()
        self.ipe_dlg.raise_()

    def fw_take_link(self):
        """for the boot request: the link to the running firmware (None if not connected); polling stops, the GUI
        counts as disconnected from here on"""
        if self.running:
            raise RuntimeError("the motor runs: stop it first")
        if self.scan:
            raise RuntimeError("the port search is still running")
        if self.link is not None and self.link_port == "":
            raise RuntimeError("connected to the simulator: disconnect first")
        link = self.link
        self.timer.stop()
        if link is not None and self.link_ok:           # an ELF that does not match: no writes to its addresses
            try:
                link.stop()                             # run commands off, heartbeat supervision off
            except Exception:  # noqa: BLE001
                pass
        self.link, self.link_port = None, ""
        self.a_conn.setText("&Connect")
        self.a_conn.setShortcut("Ctrl+K")
        self.l_conn.setText("firmware update ...")
        self._msg("firmware update running - the GUI connects again afterwards")
        return link

    def fw_updated(self, info, port, baud):
        """after a successful update: the ELF of the image, then connect (the new firmware first starts up)"""
        if info is not None and info.elf:
            self.elf = info.elf
        self.port, self.baud, self.sim = port, baud, False
        self._msg(f"firmware {info.version if info else ''} loaded - connecting in 3 s")
        QtCore.QTimer.singleShot(3000, lambda: self._connect(port, baud, sim=False))

    def _start(self):
        if not self.link:
            self._msg("not connected")
            return
        try:
            if self._op_mode() == "motor" and not self._motor_engine():
                ctl, sp, ramp, tlim, slim = self._motor_values()
                self.link.apply_motor(ctl, sp, ramp, tlim, slim)
                self.t_run0 = self.link.last.get("t", 0.0) if self.link.last else 0.0
                for v in self.buf.values():
                    v.clear()
                self.link.start_motor()
                self.run_mode, self.run_engine = "motor", False
                self._msg_until = 0.0                  # the live status (gate, ramp) follows at once
                self._status(f"motor running: {ctl} control")
            else:
                p = self._from_ui()                     # dyno, or a motor profile (drive = 1, no activation gate)
                if not self._within_limits(p, "profile"):
                    return
                self.link.apply(p)
                self.t_run0 = self.link.last.get("t", 0.0) if self.link.last else 0.0
                for v in self.buf.values():
                    v.clear()
                self.link.start()
                self.run_mode, self.run_engine = self._op_mode(), True
                self._msg_until = 0.0                  # the live status (gate, ramp) follows at once
                self._status("running")
            self._set_running(True)
        except Exception as e:  # noqa: BLE001
            self._msg(f"start failed: {e}")

    def _stop(self):
        if self.link:
            try:
                self.link.stop()
                if self.running:
                    self._msg("stopped (motor coasts)")
            except Exception as e:  # noqa: BLE001
                self._msg(f"stop failed: {e}")
        self._set_running(False)

    def _poll(self):
        try:
            d = self.link.sample()
        except Exception as e:  # noqa: BLE001
            self._msg(f"communication error: {e}")
            return
        tsd = self.ts_value()                       # torque sensor (machine convention), None without one / data
        nan = float("nan")
        d["ts.torqueNm"] = tsd["torque"] if tsd and not tsd["bite"] else nan
        d["ts.speedRpm"] = tsd["speed"] if tsd else nan
        d["ts.angleDeg"] = tsd["angle"] if tsd else nan
        d["ts.powerW"] = tsd["power"] if tsd and not tsd["bite"] else nan
        if self.log:
            self.log.add(d)
        motor = (self.run_mode if self.running else self._op_mode()) == "motor"
        # DUT convention = minus the machine's; motor operation always shows the machine's own torque / power
        sgn_t = self._sgn_t()
        tq = sgn_t * d["dyno.torqueNm"]
        pw = sgn_t * d["dyno.powerW"]
        engine = self.run_engine if self.running else (not motor or self._motor_engine())
        if motor and not engine:                    # constant setpoint: the ramped references of the firmware
            torque_ref_mode = self._motor_control() == "torque"
            if not (self.running and "motor.speedRefRpm" in d):
                ref = 0.0
            elif torque_ref_mode:
                ref = d["motor.torqueRefNm"]
            else:
                ref = d["motor.speedRefRpm"]
        else:
            ref = d["dyno.refOut"]
            torque_ref_mode = self._from_ui().torque_mode
        enc, enc_ok = encoder_text(d)
        aligning = self.link.busy_aligning(d)
        self.l_enc.setText(enc)
        self.l_enc.setStyleSheet("color:#2e7d32" if enc_ok else ("color:#e65100" if aligning else "color:#c62828"))
        self.b_align.setEnabled((not self.running) and (not aligning) and int(d.get("sys.state", 0)) == 1)
        b = self.buf
        if self.running:                            # the graph records only between START and STOP (t = 0 at START)
            t = d["t"] - self.t_run0
            b["t"].append(t)
            b["torque"].append(tq)
            b["speed"].append(d["dyno.speedRpm"])
            b["power"].append(pw)
            b["elec"].append(d["dyno.elecPowerW"])
            b["ref"].append(ref)
            b["ts_t"].append(sgn_t * d["ts.torqueNm"])
            b["ts_n"].append(d["ts.speedRpm"])
            while b["t"] and t - b["t"][0] > self.win_s:
                for v in b.values():
                    v.popleft()
        self.val["t"][1].setText(f"{tq:+.4f}")
        self.val["n"][1].setText(f"{d['dyno.speedRpm']:+.1f}")
        self.val["p"][1].setText(f"{pw:+.2f}")
        self.val["pe"][1].setText(f"{d['dyno.elecPowerW']:+.2f}")
        self.val["q"][1].setText("Q%d" % d["dyno.quadrant"] if d["dyno.quadrant"] else "-")
        self.m_vdc.setText(f"{d['meas.vdc']:.1f}")
        self.m_iq.setText(f"{d['meas.idq.q']:+.2f}")
        self.val["s"][1].setText(d["state_name"])
        for key, v in (("t", tq), ("n", d["dyno.speedRpm"]), ("p", pw), ("pe", d["dyno.elecPowerW"]),
                       ("vdc", d["meas.vdc"]), ("iq", d["meas.idq.q"])):
            self.meter_of[key].setValue(v)
        self.val["q"][1].setValue(d["dyno.quadrant"])
        faulted = self.link.faulted(d)
        self.val["s"][1].setRingColor(STATE_COLORS["FAULT"] if faulted else
                                      STATE_COLORS.get(d["state_name"], STATE_COLORS["INIT"]))
        self._minmax_update({"t": tq, "n": d["dyno.speedRpm"], "p": pw, "pe": d["dyno.elecPowerW"],
                             "vdc": d["meas.vdc"], "iq": d["meas.idq.q"]})
        regen =" | REGEN LIMITED" if d.get("dyno.regenLimited") else ""
        if faulted:
            self.val["s"][1].setColors("red")
            faults = int(d["sys.faults"])
            why = ""
            if faults & QEI_FAULT_BIT:
                why = f" - encoder: {QEI_ERROR_NAMES.get(int(d.get('qei.error', 0)), '?')}"
            elif int(d["dyno.fault"]) & 1:
                why = " - host heartbeat lost"
            self._msg(f"FAULT sys.faults=0x{faults:04X} dyno.fault={int(d['dyno.fault'])}{why}  (Clear fault)")
        else:
            self.val["s"][1].setColors()
            if aligning:
                self._status("encoder alignment running: the rotor is held and turns one revolution forward and back")
            elif self.running and motor and not engine:
                unit = "Nm" if torque_ref_mode else "rpm"
                self._status(f"motor running ({'torque' if torque_ref_mode else 'speed'} control): ramped reference "
                             f"{ref:+.4g} {unit}{regen}")
            elif self.running and int(d.get("dyno.gate", 0)) == 1:
                self._status(f"started - waiting for the DUT: |speed| below {self.fields['active_rpm'].value():g} rpm, "
                             f"all transistors off")
            elif self.running and int(d.get("dyno.gate", 0)) == 2 and d.get("dyno.rampFrac", 1.0) < 0.999:
                self._status(f"{'motor profile' if motor else 'active'} - torque ramp {100.0 * d['dyno.rampFrac']:.0f} %{regen}")
            elif self.running:
                self._status(f"{'motor profile ' if motor else ''}running  phase={int(d['dyno.phase'])} cycles={int(d['dyno.cycles'])}  t={d['dyno.tProfile']:.1f}s{regen}")
        if (self.running and engine and self._from_ui().kind == "trap" and self._from_ui().repeat
                and self.link.done(d)):
            self._stop()
            self._msg("profile finished")
        if self.paused or not self.running:         # after STOP the last run stays on the screen
            return
        ts = list(b["t"])
        self.c_tq.setData(ts, list(b["torque"]))
        # the reference is a machine torque in torque mode (shown in the selected convention), a speed in speed mode
        self.c_ref_t.setData(ts, [sgn_t * r for r in b["ref"]] if torque_ref_mode else [])
        self.c_sp.setData(ts, list(b["speed"]))
        self.c_ref_s.setData(ts, [] if torque_ref_mode else list(b["ref"]))
        self.c_pw.setData(ts, list(b["power"]))
        self.c_pe.setData(ts, list(b["elec"]))
        have_ts = any(math.isfinite(v) for v in b["ts_n"])
        self.c_ts.setData(ts if have_ts else [], list(b["ts_t"]) if have_ts else [])
        self.c_ts_n.setData(ts if have_ts else [], list(b["ts_n"]) if have_ts else [])

    def closeEvent(self, e):
        if self.scan:
            self.scan.result.disconnect()
            self.scan.requestInterruption()
            self.scan.wait()
        self.settings.setValue("splitter", self.split.saveState())
        self._disconnect()
        self.ts_timer.stop()
        self.ts_disconnect()
        if self.log:
            self.log.close()
        e.accept()


def main():
    ap = argparse.ArgumentParser(description="miniDyno GUI (same options as dyno_cli.py)")
    add_connection_args(ap)
    add_profile_args(ap)
    ap.add_argument("--autostart", action="store_true", help="connect and start the profile right away")
    ap.add_argument("--ts-port", help="COM port of the Magtrol TS torque sensor ('none': do not connect it; default: "
                                      "the port used last / the first Magtrol USB port)")
    ap.add_argument("--ts-baud", type=int, help=f"baud rate of the torque sensor (default: the one set last, "
                                                f"else {TS_BAUD})")
    a = ap.parse_args()
    app = QtWidgets.QApplication(sys.argv[:1])
    w = Win(a)
    w.resize(1400, 900)
    w.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
