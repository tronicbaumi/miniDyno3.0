"""dyno_angle_editor.py -- File > Angle load profile editor...: draw an angle dependent load profile with the mouse in a
0 ... 360 deg graph and load / save it as a CSV file with one value per degree (0 ... 359 deg).

Mouse: left click = new point (an existing point at that angle gets the new value), drag a point = move it,
right click or double click on a point = delete it.  The curve through the points wraps around (359 deg joins 0 deg):
'linear' or 'smooth' (periodic cubic Hermite).  The CSV file is the format of dyno_core.load_angle_csv
(angle_deg;<name>), so the Profile box (Load CSV...) reads it; a comment line keeps the editor points, so a saved
file opens again with the same points."""
import math
import os

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
import pyqtgraph as pg

from dyno_core import load_angle_csv

EDITOR_N = 360                                  # CSV rows: 0, 1, ... 359 deg (360 deg = 0 deg)
EDITOR_TAG = "# editor:"                        # comment line with the editor points (load_angle_csv skips '#')
HIT_PX = 10                                     # mouse distance [px] that grabs a point
X_PAD = 5.0                                     # deg shown beyond 0 / 360 (the wrapped points, the edge labels)


def sample_curve(points, smooth, angles):
    """load at 'angles' [deg] of the periodic curve through points [(angle, load)] (angles in 0 ... 360)"""
    angles = np.asarray(angles, dtype=float) % 360.0
    if not points:
        return np.zeros_like(angles)
    pts = sorted(points)
    xs = np.array([a for a, _ in pts])
    ys = np.array([v for _, v in pts])
    if len(pts) == 1:
        return np.full_like(angles, ys[0])
    if not smooth:
        return np.interp(angles, xs, ys, period=360.0)
    # periodic cubic Hermite: two wrapped points on each side, tangents from the neighbours (Catmull-Rom like)
    X = np.concatenate([xs[-2:] - 360.0, xs, xs[:2] + 360.0])
    Y = np.concatenate([ys[-2:], ys, ys[:2]])
    M = np.zeros_like(Y)
    M[1:-1] = (Y[2:] - Y[:-2]) / (X[2:] - X[:-2])
    j = np.clip(np.searchsorted(X, angles, side="right") - 1, 1, len(X) - 3)
    h = X[j + 1] - X[j]
    t = (angles - X[j]) / h
    t2, t3 = t * t, t * t * t
    return ((2 * t3 - 3 * t2 + 1) * Y[j] + (t3 - 2 * t2 + t) * h * M[j]
            + (-2 * t3 + 3 * t2) * Y[j + 1] + (t3 - t2) * h * M[j + 1])


def simplify_linear(points, tol=1e-7):
    """drop the points the linear curve through their neighbours already passes (a 1 deg file -> its corners)"""
    pts = sorted(points)
    changed = True
    while changed and len(pts) > 2:
        changed = False
        for i in range(len(pts)):
            rest = pts[:i] + pts[i + 1:]
            if abs(sample_curve(rest, False, [pts[i][0]])[0] - pts[i][1]) <= tol:
                pts = rest
                changed = True
                break
    return pts


class _EditViewBox(pg.ViewBox):
    """view box that hands clicks / drags to the editor instead of panning / zooming"""

    def __init__(self, editor):
        super().__init__(enableMenu=False)
        self.editor = editor
        self.setMouseEnabled(False, False)

    def mouseClickEvent(self, ev):
        self.editor._click(ev)

    def mouseDragEvent(self, ev, axis=None):
        self.editor._drag(ev)

    def wheelEvent(self, ev, axis=None):
        ev.ignore()


class AngleEditorDialog(QtWidgets.QDialog):
    """'win' (main window): win.limits (angle_load_nm), win.settings, win._angle_open(path, name) for 'Use in profile'."""

    def __init__(self, win):
        super().__init__(win)
        self.win = win
        self.setWindowTitle("Angle dependent load - profile editor")
        self.resize(1000, 620)
        self.points = []                        # [(angle 0 ... 359.x, load Nm)]
        self.undo = []
        self.path = ""
        self.dirty = False
        self.drag_i = None
        v = QtWidgets.QVBoxLayout(self)

        top = QtWidgets.QHBoxLayout()
        top.addWidget(QtWidgets.QLabel("Profile name"))
        self.e_name = QtWidgets.QLineEdit("profile")
        self.e_name.setToolTip("column name in the CSV file = the name in the Profile box (CSV profile)")
        self.e_name.setMaximumWidth(180)
        self.e_name.textEdited.connect(lambda *_: self._set_dirty())
        top.addWidget(self.e_name)
        top.addSpacing(12)
        top.addWidget(QtWidgets.QLabel("Curve"))
        self.c_curve = QtWidgets.QComboBox()
        self.c_curve.addItem("Linear", False)
        self.c_curve.addItem("Smooth", True)
        self.c_curve.setToolTip("linear: straight lines between the points; smooth: a rounded curve through them "
                                "(may overshoot between points, clipped to the limits)")
        self.c_curve.currentIndexChanged.connect(lambda *_: (self._set_dirty(), self._redraw()))
        top.addWidget(self.c_curve)
        top.addSpacing(12)
        top.addWidget(QtWidgets.QLabel("Snap angle"))
        self.s_snap_a = QtWidgets.QDoubleSpinBox()
        self.s_snap_a.setRange(1, 90)
        self.s_snap_a.setDecimals(0)
        self.s_snap_a.setSuffix(" deg")
        self.s_snap_a.setValue(float(win.settings.value("angle_editor/snap_deg", 5)))
        self.s_snap_a.valueChanged.connect(lambda x: win.settings.setValue("angle_editor/snap_deg", x))
        top.addWidget(self.s_snap_a)
        top.addWidget(QtWidgets.QLabel("Snap load"))
        self.s_snap_v = QtWidgets.QDoubleSpinBox()
        self.s_snap_v.setRange(0.0, 0.1)
        self.s_snap_v.setDecimals(4)
        self.s_snap_v.setSingleStep(0.0005)
        self.s_snap_v.setSuffix(" Nm")
        self.s_snap_v.setSpecialValueText("off")
        self.s_snap_v.setValue(float(win.settings.value("angle_editor/snap_nm", 0.005)))
        self.s_snap_v.valueChanged.connect(lambda x: win.settings.setValue("angle_editor/snap_nm", x))
        top.addWidget(self.s_snap_v)
        top.addStretch(1)
        v.addLayout(top)

        self.vb = _EditViewBox(self)
        self.pw = pg.PlotWidget(viewBox=self.vb, background="w")
        p = self.pw.getPlotItem()
        p.setLabel("bottom", "mechanical angle", "deg")
        p.setLabel("left", "load torque", "Nm")
        p.showGrid(x=True, y=True, alpha=0.3)
        p.hideButtons()
        p.getAxis("bottom").setTicks([[(a, f"{a}") for a in range(0, 361, 30)],
                                      [(a, "") for a in range(0, 361, 10)]])
        p.getAxis("bottom").enableAutoSIPrefix(False)
        p.getAxis("left").enableAutoSIPrefix(False)
        p.addItem(pg.InfiniteLine(0.0, angle=0, pen=pg.mkPen("#1565c0", width=1)))
        self.lim_lines = [pg.InfiniteLine(0.0, angle=0, pen=pg.mkPen("#c62828", style=QtCore.Qt.DashLine))
                          for _ in range(2)]
        for ln in self.lim_lines:
            p.addItem(ln)
        self.c_line = p.plot(pen=pg.mkPen("#1f77b4", width=2), antialias=True)
        self.c_pts = pg.ScatterPlotItem(size=11, pen=pg.mkPen("#0d47a1", width=1.5), brush=pg.mkBrush("#90caf9"))
        p.addItem(self.c_pts)
        self.c_ghost = pg.ScatterPlotItem(size=9, pen=pg.mkPen("#90a4ae", width=1), brush=pg.mkBrush("#eceff1"))
        p.addItem(self.c_ghost)                 # the points near 0 / 360 deg once more on the other edge (wrap)
        self.cursor = pg.TextItem("", color="#333", anchor=(0, 1))
        p.addItem(self.cursor)
        self.pw.scene().sigMouseMoved.connect(self._hover)
        v.addWidget(self.pw, 1)

        self.l_info = QtWidgets.QLabel("")
        self.l_info.setStyleSheet("color:#555")
        v.addWidget(self.l_info)
        hint = QtWidgets.QLabel("Left click: new point  -  drag a point: move it  -  right click / double click on a "
                                "point: delete it  -  Ctrl+Z: undo.  The curve wraps around: 359 deg joins 0 deg.")
        hint.setStyleSheet("color:#777")
        v.addWidget(hint)

        bb = QtWidgets.QHBoxLayout()
        for text, slot, tip in (
                ("New", self._new, "start again with no points (load 0)"),
                ("Load CSV...", self._load, "open a CSV file (any angle load CSV; several profiles: choose one)"),
                ("Save CSV", self._save, f"save to the file in use ({EDITOR_N} rows, 0 ... {EDITOR_N - 1} deg)"),
                ("Save CSV as...", self._save_as, f"save to a new file ({EDITOR_N} rows, 0 ... {EDITOR_N - 1} deg)"),
                ("Use in profile", self._use, "save, then load this file / profile in the Profile box "
                                              "(Kind: Angle dependent load; while running: applied live)")):
            b = QtWidgets.QPushButton(text)
            b.setAutoDefault(False)
            b.setToolTip(tip)
            b.clicked.connect(slot)
            bb.addWidget(b)
        bb.addStretch(1)
        b = QtWidgets.QPushButton("Close")
        b.setAutoDefault(False)
        b.clicked.connect(self.close)
        bb.addWidget(b)
        v.addLayout(bb)
        QtWidgets.QShortcut(QtGui.QKeySequence.Undo, self, self._undo)
        self.refresh_limits()
        self._redraw()

    # ---------------------------------------------------------------- state
    def _lims(self):
        return self.win.limits.range("angle_load_nm")

    def refresh_limits(self):
        lo, hi = self._lims()
        for ln, y in zip(self.lim_lines, (lo, hi)):
            ln.setValue(y)
        pad = 0.06 * (hi - lo)
        self.vb.setRange(xRange=(-X_PAD, 360 + X_PAD), yRange=(lo - pad, hi + pad), padding=0)
        self.points = [(a, min(hi, max(lo, val))) for a, val in self.points]
        self._redraw()

    def _smooth(self):
        return bool(self.c_curve.currentData())

    def _set_dirty(self, on=True):
        self.dirty = on
        name = os.path.basename(self.path) if self.path else "not saved"
        self.setWindowTitle(f"Angle dependent load - profile editor  -  {name}{' *' if on else ''}")

    def _push_undo(self):
        self.undo.append(list(self.points))
        del self.undo[:-100]

    def _undo(self):
        if self.undo:
            self.points = self.undo.pop()
            self._set_dirty()
            self._redraw()

    def table(self):
        """the CSV values: load at 0, 1, ... 359 deg, clipped to the limits"""
        lo, hi = self._lims()
        return np.clip(sample_curve(self.points, self._smooth(), np.arange(EDITOR_N) * 360.0 / EDITOR_N), lo, hi)

    def _redraw(self):
        lo, hi = self._lims()
        x = np.linspace(-X_PAD, 360.0 + X_PAD, 741)
        self.c_line.setData(x, np.clip(sample_curve(self.points, self._smooth(), x), lo, hi))
        self.c_pts.setData([a for a, _ in self.points], [val for _, val in self.points])
        ghost = [(a + 360.0, val) for a, val in self.points if a <= X_PAD] + \
                [(a - 360.0, val) for a, val in self.points if a >= 360.0 - X_PAD]
        self.c_ghost.setData([a for a, _ in ghost], [val for _, val in ghost])
        t = self.table()
        self.l_info.setText(f"{len(self.points)} points   -   CSV: {EDITOR_N} values, {t.min():+.4f} ... {t.max():+.4f} Nm, "
                            f"mean {t.mean():+.4f} Nm   -   limits {lo:g} ... {hi:g} Nm (File > Import limits)")

    # ---------------------------------------------------------------- mouse
    def _snap(self, a, val):
        sa, sv = self.s_snap_a.value(), self.s_snap_v.value()
        a = (round(a / sa) * sa) % 360.0
        if sv > 0:
            val = round(val / sv) * sv
        lo, hi = self._lims()
        return a, round(min(hi, max(lo, val)), 6)

    def _hit(self, scene_pos):
        """index of the point under the mouse (scene coordinates), None"""
        best, best_d = None, HIT_PX
        for i, (a, val) in enumerate(self.points):
            for aa in (a, a + 360.0, a - 360.0):            # a point at 0 deg also grabs at the 360 deg edge
                sp = self.vb.mapViewToScene(QtCore.QPointF(aa, val))
                d = math.hypot(sp.x() - scene_pos.x(), sp.y() - scene_pos.y())
                if d < best_d:
                    best, best_d = i, d
        return best

    def _click(self, ev):
        i = self._hit(ev.scenePos())
        if ev.button() == QtCore.Qt.RightButton or (ev.double() and ev.button() == QtCore.Qt.LeftButton):
            ev.accept()
            if i is not None:
                self._push_undo()
                del self.points[i]
                self._set_dirty()
                self._redraw()
            return
        if ev.button() != QtCore.Qt.LeftButton or i is not None:
            ev.accept()
            return
        ev.accept()
        pos = self.vb.mapSceneToView(ev.scenePos())
        a, val = self._snap(pos.x(), pos.y())
        self._push_undo()
        self.points = [pt for pt in self.points if abs(pt[0] - a) > 1e-9] + [(a, val)]
        self.points.sort()
        self._set_dirty()
        self._redraw()

    def _drag(self, ev):
        if ev.button() != QtCore.Qt.LeftButton:
            ev.ignore()
            return
        ev.accept()
        if ev.isStart():
            self.drag_i = self._hit(ev.buttonDownScenePos())
            if self.drag_i is not None:
                self._push_undo()
            return
        if self.drag_i is None:
            return
        pos = self.vb.mapSceneToView(ev.scenePos())
        a, val = self._snap(min(360.0, max(0.0, pos.x())), pos.y())
        others = [pt for k, pt in enumerate(self.points) if k != self.drag_i]
        if any(abs(pt[0] - a) < 1e-9 for pt in others):     # no two points at one angle: keep the old angle
            a = self.points[self.drag_i][0]
        self.points[self.drag_i] = (a, val)
        if ev.isFinish():
            self.points.sort()
            self.drag_i = None
        self._set_dirty()
        self._redraw()
        self._hover(ev.scenePos())

    def _hover(self, scene_pos):
        if not self.vb.sceneBoundingRect().contains(scene_pos):
            self.cursor.setText("")
            return
        pos = self.vb.mapSceneToView(scene_pos)
        a, val = self._snap(pos.x(), pos.y())
        cur = float(self.table()[int(round(pos.x())) % EDITOR_N]) if 0 <= pos.x() <= 360 else float("nan")
        self.cursor.setText(f"{a:g} deg  {val:+.4f} Nm   (curve {cur:+.4f})")
        self.cursor.setPos(pos.x(), pos.y())

    # ---------------------------------------------------------------- files
    def _ask_discard(self):
        if not self.dirty:
            return True
        r = QtWidgets.QMessageBox.question(self, "Angle load editor", "The profile has unsaved changes. Save them?",
                                           QtWidgets.QMessageBox.Save | QtWidgets.QMessageBox.Discard
                                           | QtWidgets.QMessageBox.Cancel)
        if r == QtWidgets.QMessageBox.Save:
            return self._save()
        return r == QtWidgets.QMessageBox.Discard

    def _new(self):
        if not self._ask_discard():
            return
        self.points, self.undo, self.path = [], [], ""
        self.e_name.setText("profile")
        self._set_dirty(False)
        self._redraw()

    def _start_dir(self):
        return self.win.settings.value("angle_csv_dir", "") or os.path.dirname(os.path.abspath(__file__))

    def _load(self):
        if not self._ask_discard():
            return
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, "Angle load profile - open CSV", self._start_dir(),
                                                        "CSV files (*.csv)")
        if path:
            self.open_file(path)

    def open_file(self, path, name=None):
        """load profile 'name' of a CSV file (None: the only one / ask); False if not loaded"""
        try:
            profiles = load_angle_csv(path)
        except Exception as e:  # noqa: BLE001
            QtWidgets.QMessageBox.warning(self, "Angle load editor", f"{path}\n\nnot loaded:\n{e}")
            return False
        names = list(profiles)
        if name not in profiles:
            name = names[0]
            if len(names) > 1:
                name, ok = QtWidgets.QInputDialog.getItem(self, "Angle load editor", "Profile of the CSV file:", names,
                                                          0, False)
                if not ok:
                    return False
        pr = profiles[name]
        stored = self._editor_points(path, name)
        if stored is not None:                          # saved by this editor: its points and curve
            pts, smooth = stored
        else:                                           # any other file: its points (folded into 0 ... 360 deg)
            fold = {}
            for a, val in zip(pr.angle, pr.load):
                fold.setdefault(round(a % 360.0, 6), val)
            pts, smooth = simplify_linear(list(fold.items())), False
        lo, hi = self._lims()
        self.points = sorted((a, min(hi, max(lo, val))) for a, val in pts)
        self.c_curve.blockSignals(True)
        self.c_curve.setCurrentIndex(1 if smooth else 0)
        self.c_curve.blockSignals(False)
        self.e_name.setText(name)
        self.path, self.undo = path, []
        self.win.settings.setValue("angle_csv_dir", os.path.dirname(path))
        self._set_dirty(False)
        self._redraw()
        return True

    @staticmethod
    def _editor_points(path, name):
        """(points, smooth) from the editor comment of a file saved by this editor for profile 'name', else None"""
        try:
            with open(path, "r", encoding="utf-8-sig") as f:
                for ln in f:
                    if not ln.startswith(EDITOR_TAG):
                        continue
                    kv = dict(part.strip().split("=", 1) for part in ln[len(EDITOR_TAG):].split(";") if "=" in part)
                    if kv.get("name") != name:
                        return None
                    pts = [tuple(float(x) for x in p.split(":")) for p in kv.get("points", "").split()]
                    return pts, kv.get("curve") == "smooth"
        except (OSError, ValueError):
            return None
        return None

    def _save(self):
        if not self.path:
            return self._save_as()
        return self._write(self.path)

    def _save_as(self):
        start = self.path or os.path.join(self._start_dir(), f"{self.e_name.text().strip() or 'profile'}.csv")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Angle load profile - save CSV", start, "CSV files (*.csv)")
        if not path:
            return False
        if not path.lower().endswith(".csv"):
            path += ".csv"
        return self._write(path)

    def _write(self, path):
        name = self.e_name.text().strip().replace(";", "_") or "profile"
        self.e_name.setText(name)
        t = self.table()
        pts = " ".join(f"{a:g}:{val:.6g}" for a, val in sorted(self.points))
        try:
            with open(path, "w", encoding="utf-8", newline="") as f:
                f.write("# miniDyno angle dependent load profile: load [Nm] over the mechanical angle [deg], "
                        f"{EDITOR_N} values (0 ... {EDITOR_N - 1} deg, {EDITOR_N - 1} deg joins 0 deg)\n")
                f.write(f"{EDITOR_TAG} name={name}; curve={'smooth' if self._smooth() else 'linear'}; points={pts}\n")
                f.write(f"angle_deg;{name}\n")
                for i, val in enumerate(t):
                    f.write(f"{i * 360 // EDITOR_N};{val:.6f}\n")
        except OSError as e:
            QtWidgets.QMessageBox.warning(self, "Angle load editor", f"{path}\n\nnot saved:\n{e}")
            return False
        self.path = path
        self.win.settings.setValue("angle_csv_dir", os.path.dirname(path))
        self._set_dirty(False)
        self.win._msg(f"angle load profile '{name}' saved: {path}")
        return True

    def _use(self):
        if (self.dirty or not self.path) and not self._save():
            return
        self.win._angle_open(self.path, self.e_name.text().strip(), select_kind=True)

    def closeEvent(self, ev):
        if self._ask_discard():
            ev.accept()
        else:
            ev.ignore()
