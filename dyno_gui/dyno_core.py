"""dyno_core.py -- shared core of the miniDyno GUI and CLI.

Talks to the dyno firmware (mcf.motor[k].dyno.* / .cmd.* / .pwr.*) through pyx2cscope.  The profile
engine itself runs IN THE FIRMWARE (1 kHz); this module only writes its parameters, starts / stops it
and polls the numbers.  A python port of the engine (ProfileEngine) is used for the GUI preview and for the
built-in simulator (--sim), so that GUI and CLI can be tried without hardware.

Sign conventions (see mcf_dyno.h):  machine torque + accelerates in the positive direction; a load on the
DUT has the opposite sign of the rotation.  DUT torque / power = minus the dyno machine's.
"""
from __future__ import annotations

import csv
import dataclasses
import json
import math
import os
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

PROFILE_IDS = {"idle": 0, "const": 1, "trap": 2, "fan": 3, "constload": 4, "angle": 5, "curve": 6}
PROFILE_LABELS = {                       # dyno operation: the machine is the load of the DUT
    "const": "Constant reference",
    "trap": "Trapezoid (low / high, ramps)",
    "fan": "Fan load  (T ~ speed^2)",
    "constload": "Constant load (opposes rotation)",
    "angle": "Angle dependent load",
}
# motor operation: the machine drives (profile engine with drive = 1, no activation gate).  The constant setpoint is the
# motor panel itself; fan / constant load only brake and need something else turning the shaft - not offered.
MOTOR_PROFILE_LABELS = {
    "trap": "Trapezoid (speed or torque cycles)",
    "angle": "Pulsating torque (over the shaft angle)",
    "curve": "Torque-speed curve (T falls to 0 at the no-load speed)",
}
LOAD_KINDS = ("fan", "constload", "angle", "curve")      # always torque control
STATE_NAMES = {0: "INIT", 1: "STOPPED", 2: "STARTING", 3: "RUNNING", 4: "STOPPING", 5: "FAULT"}
# quadrature encoder (mcf_types.h: MCF_QEI_STATE, MCF_QEI_ERR_*)
QEI_STATE_NAMES = {0: "idle", 1: "aligning (90 deg el)", 2: "aligning (0 deg el)", 3: "running",
                   4: "checking (sweep forward)", 5: "checking (sweep back)"}
QEI_ERROR_NAMES = {0: "", 1: "counts/rev or pole pairs not usable", 2: "no encoder input in the binding",
                   3: "no movement (encoder signals, wiring, supply)", 4: "counts the wrong way (dir / A-B swap)",
                   5: "counts/rev mismatch", 6: "no counts while driving (encoder lost / rotor blocked)",
                   7: "lost counts after one revolution back (noise)", 8: "encoder angle does not follow the field"}
QEI_FAULT_BIT = 0x0200
MOTOR_CONTROLS = ("speed", "torque")
FAULT_BITS = {}  # filled by the user from mcf_types.h if wanted; the raw mask is shown otherwise

# motor limits of the Hurst DMA0204024B101 build (Kt = 0.0696 Nm/A, 4.53 A): the firmware clamps anyway
DEFAULT_TORQUE_LIMIT_NM = 0.31
DEFAULT_SPEED_LIMIT_RPM = 6000.0

# angle dependent load: points of the firmware table per revolution (mcf_dyno.h MCF_DYNO_ANGLE_N), 0 = encoder count 0
ANGLE_TABLE_N = 128
# keys of older profile files / presets (harmonic angle load), ignored when reading
LEGACY_PROFILE_KEYS = ("amp", "ph", "angle_offset_deg")
LEGACY_LIMIT_KEYS = ("angle_amp_nm", "angle_phase_rad", "angle_offset_deg")


def resample_angle(deg: List[float], nm: List[float], n: int = ANGLE_TABLE_N) -> List[float]:
    """Load points over the mechanical angle -> n values at i * 360 / n deg, linear and periodic (the last point joins
    the first one of the next revolution).  Angles are taken modulo 360 (360 = 0; of equal angles the later point
    wins); one point = a constant load."""
    pts = {}
    for a, v in zip(deg, nm):
        pts[round(float(a) % 360.0, 9) % 360.0] = float(v)
    if not pts:
        return []
    xs = sorted(pts)
    ys = [pts[x] for x in xs]
    if len(xs) == 1:
        return [ys[0]] * n
    out = []
    k = 0
    for i in range(n):
        x = 360.0 * i / n
        while k < len(xs) and xs[k] <= x:
            k += 1
        # segment around x: (point k-1, point k), wrapping over 360 deg at both ends
        x0, y0 = (xs[k - 1], ys[k - 1]) if k > 0 else (xs[-1] - 360.0, ys[-1])
        x1, y1 = (xs[k], ys[k]) if k < len(xs) else (xs[0] + 360.0, ys[0])
        out.append(y0 + (y1 - y0) * (x - x0) / (x1 - x0))
    return out


@dataclass
class Profile:
    """Everything the firmware profile engine needs.  Units: rpm, Nm, s, deg."""
    mode: str = "torque"            # 'speed' | 'torque' (const / trap); the load models always use torque control
    kind: str = "trap"              # key of PROFILE_IDS
    level: float = 0.05             # const reference, or constant load [Nm]
    low: float = 0.0
    high: float = 0.1
    t_delay: float = 0.0
    t_rise: float = 2.0
    t_high: float = 3.0
    t_fall: float = 2.0
    t_low: float = 3.0
    repeat: int = 0                 # 0 = forever
    t0: float = 0.0                 # fan: constant part of the load [Nm]
    fan_k: float = 0.005            # fan: load at 1000 rpm [Nm]
    # angle dependent load: one profile of a CSV file, load [Nm] over the mechanical angle [deg].  The points are kept
    # in the profile (presets and profile files work without the CSV); the firmware gets them resampled to
    # ANGLE_TABLE_N points over one revolution (angle_table()).  angle_csv / angle_name: where they came from.
    angle_csv: str = ""
    angle_name: str = ""
    angle_deg: List[float] = field(default_factory=list)
    angle_nm: List[float] = field(default_factory=list)
    blend_rpm: float = 100.0
    load_max_nm: float = DEFAULT_TORQUE_LIMIT_NM
    speed_limit_rpm: float = DEFAULT_SPEED_LIMIT_RPM
    torque_limit_nm: float = DEFAULT_TORQUE_LIMIT_NM
    torque_slew_nmps: float = 0.0   # 0 = none
    active_rpm: float = 100.0       # torque control: transistors off below this |speed| (DUT not turning), 0 = always on
    active_ramp_s: float = 1.0      # torque setpoint ramp from 0 at every activation [s]
    drive: bool = False             # motor operation: the angle torque drives instead of loading (curve: always drives)
    no_load_rpm: float = 2000.0     # curve: speed at which the torque has fallen to 0 [rpm]; level = torque at standstill

    # -- helpers --
    @property
    def torque_mode(self) -> bool:
        return self.kind in LOAD_KINDS or self.mode == "torque"

    def validate(self) -> None:
        if self.kind not in PROFILE_IDS or self.kind == "idle":
            raise ValueError(f"unknown profile '{self.kind}'")
        if self.mode not in ("speed", "torque"):
            raise ValueError("mode must be 'speed' or 'torque'")
        for n in ("t_delay", "t_rise", "t_high", "t_fall", "t_low"):
            if getattr(self, n) < 0:
                raise ValueError(f"{n} must be >= 0")
        if self.kind == "trap" and (self.t_rise + self.t_high + self.t_fall + self.t_low) <= 0:
            raise ValueError("trapezoid needs a cycle time > 0")
        if self.repeat < 0 or int(self.repeat) != self.repeat:
            raise ValueError("repeat must be a non-negative integer")
        if len(self.angle_deg) != len(self.angle_nm):
            raise ValueError("angle load: angle_deg and angle_nm need the same number of points")
        if not all(math.isfinite(v) for v in list(self.angle_deg) + list(self.angle_nm)):
            raise ValueError("angle load: the CSV profile has values that are not numbers")
        if self.kind == "angle" and not self.angle_deg:
            raise ValueError("angle dependent load: no CSV profile selected (GUI: Load CSV..., CLI: --angle-csv)")
        if self.kind in ("trap", "const") and self.mode == "speed":
            for v in (self.level, self.low, self.high):
                if abs(v) > DEFAULT_SPEED_LIMIT_RPM:
                    raise ValueError(f"speed reference {v} rpm beyond +-{DEFAULT_SPEED_LIMIT_RPM:.0f}")
        if self.torque_limit_nm < 0 or self.load_max_nm < 0:
            raise ValueError("limits must be >= 0")
        if self.active_rpm < 0 or self.active_ramp_s < 0:
            raise ValueError("activation speed and ramp must be >= 0")
        if self.kind == "curve" and self.no_load_rpm <= 0:
            raise ValueError("torque-speed curve: the no-load speed must be > 0")

    def to_dict(self) -> dict:
        return dataclasses.asdict(self)

    def angle_table(self, n: int = 0) -> List[float]:
        """the angle load resampled to n (default ANGLE_TABLE_N) points at i * 360 / n deg, as written to the firmware"""
        return resample_angle(self.angle_deg, self.angle_nm, n or ANGLE_TABLE_N)

    @classmethod
    def from_dict(cls, d: dict) -> "Profile":
        d = {k: v for k, v in d.items() if k not in LEGACY_PROFILE_KEYS}   # older files / presets
        known = {f.name for f in dataclasses.fields(cls)}
        bad = set(d) - known
        if bad:
            raise ValueError(f"unknown profile keys: {sorted(bad)}")
        return cls(**d)

    def save(self, path: str) -> None:
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(), f, indent=2)

    @classmethod
    def load(cls, path: str) -> "Profile":
        with open(path, "r", encoding="utf-8") as f:
            return cls.from_dict(json.load(f))

    # -- preview curve for the GUI: (x label, y label, x, y) --
    def preview(self, n: int = 400) -> Tuple[str, str, List[float], List[float]]:
        if self.kind == "trap":
            cyc = self.t_rise + self.t_high + self.t_fall + self.t_low
            ncyc = self.repeat if self.repeat else 2
            total = self.t_delay + cyc * min(ncyc, 3) + 1e-9
            eng = ProfileEngine(self)
            ts, ys = [], []
            dt = total / n
            eng.reset()
            for i in range(n + 1):
                ts.append(i * dt)
                ys.append(eng.trap(dt if i else 0.0))
            unit = "rpm" if self.mode == "speed" else "Nm"
            return "t [s]", f"reference [{unit}]", ts, ys
        if self.kind == "const":
            unit = "rpm" if self.mode == "speed" else "Nm"
            return "t [s]", f"reference [{unit}]", [0.0, 10.0], [self.level, self.level]
        if self.kind == "fan":
            xs = [i * DEFAULT_SPEED_LIMIT_RPM / n for i in range(n + 1)]
            ys = [min(self.load_max_nm, self.t0 + self.fan_k * (x / 1000.0) ** 2) for x in xs]
            return "speed [rpm]", "load torque [Nm]", xs, ys
        if self.kind == "constload":
            return "speed [rpm]", "load torque [Nm]", [0.0, DEFAULT_SPEED_LIMIT_RPM], [self.level] * 2
        if self.kind == "angle":                # what the firmware uses: the resampled table, clamped to the load limit
            tbl = self.angle_table() if self.angle_deg else []
            if not tbl:
                return "mechanical angle [deg]", "no CSV profile", [], []
            xs = [360.0 * i / len(tbl) for i in range(len(tbl) + 1)]
            ys = [max(-self.load_max_nm, min(self.load_max_nm, v)) for v in tbl + tbl[:1]]
            return "mechanical angle [deg]", ("drive" if self.drive else "load") + " torque [Nm]", xs, ys
        if self.kind == "curve":
            n0 = max(self.no_load_rpm, 1.0)
            xs = [1.25 * n0 * i / n for i in range(n + 1)]
            ys = [self.level * max(0.0, min(1.0, 1.0 - x / n0)) for x in xs]
            return "speed in the torque direction [rpm]", "drive torque [Nm]", xs, ys
        return "", "", [], []


# --------------------------------------------------------------------------------------------------
# presets: 4 per profile kind (the GUI stores the user's versions; these are the defaults)
# --------------------------------------------------------------------------------------------------
PRESET_COUNT = 4


def _p(kind: str, **kw) -> Profile:
    return Profile(kind=kind, **kw)


# angle load defaults: the two profiles of angle_load_example.csv (kept here: the presets work without the file)
_EXAMPLE_ANGLE = {
    name: dict(angle_csv="angle_load_example.csv", angle_name=name, angle_deg=[0.0, 90.0, 180.0, 270.0, 360.0],
               angle_nm=nm)
    for name, nm in (("soft", [0.02, 0.05, 0.0, -0.04, 0.02]), ("hard", [0.05, 0.1, -0.05, -0.1, 0.05]))
}
EMPTY_ANGLE_PRESET = "(empty)"            # Load CSV..., then right click > save


PRESET_DEFAULTS: Dict[str, List[Tuple[str, Profile]]] = {
    "const": [
        ("0.02 Nm", _p("const", mode="torque", level=0.02)),
        ("0.05 Nm", _p("const", mode="torque", level=0.05)),
        ("0.10 Nm", _p("const", mode="torque", level=0.10)),
        ("1000 rpm", _p("const", mode="speed", level=1000.0)),
    ],
    "trap": [
        ("0..0.05 Nm", _p("trap", mode="torque", low=0.0, high=0.05, t_rise=2, t_high=3, t_fall=2, t_low=3)),
        ("0..0.10 Nm", _p("trap", mode="torque", low=0.0, high=0.10, t_rise=2, t_high=3, t_fall=2, t_low=3)),
        ("500..1500 rpm", _p("trap", mode="speed", low=500.0, high=1500.0, t_rise=1, t_high=3, t_fall=1, t_low=2)),
        ("+-1000 rpm", _p("trap", mode="speed", low=-1000.0, high=1000.0, t_rise=2, t_high=2, t_fall=2, t_low=2)),
    ],
    "fan": [
        ("fan light", _p("fan", t0=0.002, fan_k=0.002)),
        ("fan medium", _p("fan", t0=0.002, fan_k=0.005)),
        ("fan heavy", _p("fan", t0=0.002, fan_k=0.010)),
        ("fan very heavy", _p("fan", t0=0.002, fan_k=0.020)),
    ],
    "constload": [
        ("0.01 Nm", _p("constload", level=0.01)),
        ("0.02 Nm", _p("constload", level=0.02)),
        ("0.05 Nm", _p("constload", level=0.05)),
        ("0.10 Nm", _p("constload", level=0.10)),
    ],
    "angle": [
        ("example soft", _p("angle", **_EXAMPLE_ANGLE["soft"])),
        ("example hard", _p("angle", **_EXAMPLE_ANGLE["hard"])),
        (EMPTY_ANGLE_PRESET, _p("angle")),
        (EMPTY_ANGLE_PRESET, _p("angle")),
    ],
}


def _m(kind: str, **kw) -> Profile:
    """a motor operation profile: drives, no activation gate, speed limit below the 24 V limit (about 2800 rpm)"""
    kw.setdefault("speed_limit_rpm", 2500.0)
    return Profile(kind=kind, drive=True, active_rpm=0.0, **kw)


MOTOR_PRESET_DEFAULTS: Dict[str, List[Tuple[str, Profile]]] = {
    "trap": [
        ("0..1500 rpm", _m("trap", mode="speed", low=0.0, high=1500.0, t_rise=2, t_high=3, t_fall=2, t_low=2)),
        ("500..2500 rpm", _m("trap", mode="speed", low=500.0, high=2500.0, t_rise=1, t_high=3, t_fall=1, t_low=3)),
        ("+-1000 rpm", _m("trap", mode="speed", low=-1000.0, high=1000.0, t_rise=2, t_high=2, t_fall=2, t_low=2)),
        ("0..0.03 Nm", _m("trap", mode="torque", low=0.0, high=0.03, t_rise=1, t_high=3, t_fall=1, t_low=3,
                          speed_limit_rpm=1500.0)),
    ],
    "angle": [
        ("example soft", _m("angle", speed_limit_rpm=1500.0, **_EXAMPLE_ANGLE["soft"])),
        ("example hard", _m("angle", speed_limit_rpm=1500.0, **_EXAMPLE_ANGLE["hard"])),
        (EMPTY_ANGLE_PRESET, _m("angle", speed_limit_rpm=1500.0)),
        (EMPTY_ANGLE_PRESET, _m("angle", speed_limit_rpm=1500.0)),
    ],
    "curve": [
        ("0.05 Nm / 1000 rpm", _m("curve", level=0.05, no_load_rpm=1000.0)),
        ("0.05 Nm / 2000 rpm", _m("curve", level=0.05, no_load_rpm=2000.0)),
        ("0.10 Nm / 2500 rpm", _m("curve", level=0.10, no_load_rpm=2500.0)),
        ("reverse 0.05 / 1500", _m("curve", level=-0.05, no_load_rpm=1500.0)),
    ],
}


def default_preset(kind: str, slot: int, motor: bool = False) -> Tuple[str, Profile]:
    name, p = (MOTOR_PRESET_DEFAULTS if motor else PRESET_DEFAULTS)[kind][slot]
    return name, Profile.from_dict(p.to_dict())          # a copy: the caller may change it


def preset_summary(p: Profile) -> str:
    """one line describing the values of a preset (tooltips)"""
    u = "rpm" if p.mode == "speed" else "Nm"
    if p.kind == "const":
        return f"{'speed' if p.mode == 'speed' else 'torque'} {p.level:g} {u}"
    if p.kind == "trap":
        rep = f", {p.repeat}x" if p.repeat else ", forever"
        return (f"{'speed' if p.mode == 'speed' else 'torque'} {p.low:g} -> {p.high:g} {u}; delay/rise/high/fall/low "
                f"{p.t_delay:g}/{p.t_rise:g}/{p.t_high:g}/{p.t_fall:g}/{p.t_low:g} s{rep}")
    if p.kind == "fan":
        return f"load {p.t0:g} Nm + {p.fan_k:g} Nm x (rpm/1000)^2"
    if p.kind == "constload":
        return f"load {p.level:g} Nm against the rotation"
    if p.kind == "angle":
        if not p.angle_nm:
            return "no CSV profile"
        src = f" of {os.path.basename(p.angle_csv)}" if p.angle_csv else ""
        return (f"{'drive' if p.drive else 'load'}: CSV profile '{p.angle_name}'{src}, {len(p.angle_nm)} points, "
                f"{min(p.angle_nm):g} ... {max(p.angle_nm):g} Nm")
    if p.kind == "curve":
        return f"drive {p.level:g} Nm at standstill, falling to 0 at {p.no_load_rpm:g} rpm"
    return p.kind


def preset_details(p: Profile) -> str:
    """all settings of a preset, several lines (tooltips, save confirmation)"""
    ctl = "torque" if p.torque_mode else "speed"
    label = (MOTOR_PROFILE_LABELS if p.drive else PROFILE_LABELS).get(p.kind, p.kind)
    if p.drive:
        start = f"\ntorque ramp at the start {p.active_ramp_s:g} s" if p.torque_mode else ""
    else:
        start = (f"\nactivation: transistors off below {p.active_rpm:g} rpm, torque ramp {p.active_ramp_s:g} s"
                 if p.torque_mode else "")
    return (f"{'MOTOR' if p.drive else 'DYNO'}: {label}, {ctl} control\n{preset_summary(p)}\n"
            f"torque limit {p.torque_limit_nm:g} Nm, slew {p.torque_slew_nmps:g} Nm/s, speed limit {p.speed_limit_rpm:g} rpm"
            + (f", load limit {p.load_max_nm:g} Nm" if p.kind in ("fan", "constload", "angle") else "")
            + (f", sign blend {p.blend_rpm:g} rpm" if p.kind in ("fan", "constload", "angle") and not p.drive else "")
            + start)


# --------------------------------------------------------------------------------------------------
# limits: min / max of every setting, from a JSON file (import / export); never beyond the hardware range
# --------------------------------------------------------------------------------------------------
# key: (description, unit, hardware min, hardware max).  Hardware: Hurst DMA0204024B101 build, 4.53 A * 0.0696 Nm/A
# = 0.315 Nm, firmware speed limit 6000 rpm (MCF_SPEED_MAX_RPM), overspeed fault 7800 rpm.
LIMIT_SPECS: Dict[str, Tuple[str, str, float, float]] = {
    "torque_nm": ("torque references: const / trapezoid torque, constant load, motor torque setpoint", "Nm",
                  -DEFAULT_TORQUE_LIMIT_NM, DEFAULT_TORQUE_LIMIT_NM),
    "speed_rpm": ("speed references: const / trapezoid speed, motor speed setpoint", "rpm",
                  -DEFAULT_SPEED_LIMIT_RPM, DEFAULT_SPEED_LIMIT_RPM),
    "time_s": ("trapezoid times: delay, rise, hold high, fall, hold low", "s", 0.0, 3600.0),
    "repeat": ("trapezoid repeat count (0 = forever)", "", 0.0, 100000.0),
    "load_t0_nm": ("fan load: constant part T0", "Nm", -DEFAULT_TORQUE_LIMIT_NM, DEFAULT_TORQUE_LIMIT_NM),
    "fan_k_nm": ("fan load at 1000 rpm", "Nm", 0.0, DEFAULT_TORQUE_LIMIT_NM),
    "angle_load_nm": ("angle load: values of the CSV profile", "Nm", -DEFAULT_TORQUE_LIMIT_NM, DEFAULT_TORQUE_LIMIT_NM),
    "blend_rpm": ("load models: sign blend around 0 rpm", "rpm", 1.0, 2000.0),
    "load_max_nm": ("load models: load limit", "Nm", 0.0, DEFAULT_TORQUE_LIMIT_NM),
    "torque_limit_nm": ("torque (current) limit", "Nm", 0.0, DEFAULT_TORQUE_LIMIT_NM),
    "torque_slew_nmps": ("torque slew / motor torque ramp (0 = none)", "Nm/s", 0.0, 100.0),
    "speed_limit_rpm": ("speed limit of torque control (torque fades out above)", "rpm", 0.0, DEFAULT_SPEED_LIMIT_RPM),
    "speed_ramp_rpmps": ("motor speed ramp (0 = maximum)", "rpm/s", 0.0, 20000.0),
    "active_rpm": ("dyno activation speed: transistors off below (0 = always on)", "rpm", 0.0, 3000.0),
    "active_ramp_s": ("torque setpoint ramp at every activation / at the start", "s", 0.0, 10.0),
    "no_load_rpm": ("torque-speed curve: no-load speed (torque 0)", "rpm", 1.0, DEFAULT_SPEED_LIMIT_RPM),
}
# Profile attribute -> limit key (level / low / high depend on kind and mode: ref_limit_key)
FIELD_LIMITS = {
    "t_delay": "time_s", "t_rise": "time_s", "t_high": "time_s", "t_fall": "time_s", "t_low": "time_s",
    "repeat": "repeat", "t0": "load_t0_nm", "fan_k": "fan_k_nm",
    "blend_rpm": "blend_rpm", "load_max_nm": "load_max_nm",
    "torque_limit_nm": "torque_limit_nm", "torque_slew_nmps": "torque_slew_nmps", "speed_limit_rpm": "speed_limit_rpm",
    "active_rpm": "active_rpm", "active_ramp_s": "active_ramp_s", "no_load_rpm": "no_load_rpm",
}
LIMITS_FORMAT = "miniDyno limits"


def ref_limit_key(kind: str, mode: str) -> str:
    """limit of level / low / high: a speed [rpm] for const / trap in speed control, else a torque [Nm]"""
    return "speed_rpm" if (kind in ("const", "trap") and mode == "speed") else "torque_nm"


def _profile_value(p: Profile, key: str) -> float:
    return float(getattr(p, key))


class Limits:
    """min / max per limit key; starts at the hardware range, narrowed by a limits JSON file"""

    def __init__(self, values: Optional[Dict[str, Tuple[float, float]]] = None):
        self.v = {k: (s[2], s[3]) for k, s in LIMIT_SPECS.items()}
        for k, (lo, hi) in (values or {}).items():
            self.set(k, lo, hi)

    def set(self, key: str, lo: float, hi: float) -> None:
        if key not in LIMIT_SPECS:
            raise ValueError(f"unknown limit '{key}' (known: {', '.join(LIMIT_SPECS)})")
        desc, unit, hw_lo, hw_hi = LIMIT_SPECS[key]
        lo, hi = float(lo), float(hi)
        if not (math.isfinite(lo) and math.isfinite(hi)) or lo > hi:
            raise ValueError(f"{key}: min {lo:g} must not be above max {hi:g}")
        if lo < hw_lo - 1e-9 or hi > hw_hi + 1e-9:
            raise ValueError(f"{key}: {lo:g} ... {hi:g} {unit} is beyond the hardware range {hw_lo:g} ... {hw_hi:g} {unit}")
        self.v[key] = (lo, hi)

    def range(self, key: str) -> Tuple[float, float]:
        return self.v[key]

    def violations(self, p: Profile) -> List[str]:
        """every value of the profile outside its limit (only the values the profile kind uses for level / low / high)"""
        out = []
        checks = [(k, lk) for k, lk in FIELD_LIMITS.items()]
        refs = {"const": ("level",), "trap": ("low", "high"), "constload": ("level",), "curve": ("level",)}.get(p.kind, ())
        checks += [(k, ref_limit_key(p.kind, p.mode)) for k in refs]
        for k, lk in checks:
            lo, hi = self.v[lk]
            x = _profile_value(p, k)
            if x < lo - 1e-9 or x > hi + 1e-9:
                out.append(f"{k} = {x:g} not in {lo:g} ... {hi:g} {LIMIT_SPECS[lk][1]}".rstrip())
        if p.kind == "angle" and p.angle_nm:
            lo, hi = self.v["angle_load_nm"]
            a, b = min(p.angle_nm), max(p.angle_nm)
            if a < lo - 1e-9 or b > hi + 1e-9:
                out.append(f"angle load {a:g} ... {b:g} Nm not in {lo:g} ... {hi:g} Nm")
        return out

    def check(self, p: Profile) -> None:
        bad = self.violations(p)
        if bad:
            raise ValueError("outside the limits: " + "; ".join(bad))

    def to_dict(self) -> dict:
        return {"format": LIMITS_FORMAT, "version": 1,
                "limits": {k: {"min": lo, "max": hi, "unit": LIMIT_SPECS[k][1], "description": LIMIT_SPECS[k][0]}
                           for k, (lo, hi) in self.v.items()}}

    def save(self, path: str) -> None:
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.to_dict(), f, indent=2)
            f.write("\n")

    @classmethod
    def load(cls, path: str) -> "Limits":
        """read a limits file; keys that are missing keep the hardware range; any bad entry rejects the whole file"""
        with open(path, "r", encoding="utf-8") as f:
            d = json.load(f)
        if not isinstance(d, dict) or d.get("format") != LIMITS_FORMAT or not isinstance(d.get("limits"), dict):
            raise ValueError(f"not a {LIMITS_FORMAT} file (needs \"format\": \"{LIMITS_FORMAT}\" and a \"limits\" object)")
        lim = cls()
        for k, e in d["limits"].items():
            if k in LEGACY_LIMIT_KEYS:                  # harmonic angle load of older versions: no longer used
                continue
            if not isinstance(e, dict) or "min" not in e or "max" not in e:
                raise ValueError(f"{k}: needs \"min\" and \"max\"")
            lim.set(k, e["min"], e["max"])
        return lim


# --------------------------------------------------------------------------------------------------
# angle dependent load tables from CSV
# --------------------------------------------------------------------------------------------------
@dataclass
class AngleLoad:
    """One angle dependent load profile: load [Nm] over mechanical angle [deg], optional time stamps [s]."""
    name: str
    angle: List[float]
    load: List[float]
    time: Optional[List[float]] = None


def _num(s: str) -> float:
    return float(s.strip().replace(",", "."))      # accept decimal comma (Excel, de/at)


def load_angle_csv(path: str) -> Dict[str, AngleLoad]:
    """Read angle dependent load profiles from a CSV file.

    Wide format (one angle column, one column per profile):
        angle_deg;time_s;profile_a;profile_b
        0;0.000;0.02;0.05
    Long format (a 'profile' column selects the profile):
        profile,angle_deg,load_nm[,time_s]
    Column names are matched case-insensitively: angle* / deg* = angle, time* / t_s / t = time, profile* /
    name = profile name; every other numeric column is a load profile in Nm.  ',' ';' or tab delimiters.
    If there is no time column, the time of a point has to be derived from a speed (AngleLoad.time is None).
    Only .csv files are accepted.
    """
    if os.path.splitext(path)[1].lower() != ".csv":
        raise ValueError(f"not a .csv file: {os.path.basename(path)}")
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        text = f.read()
    lines = [ln for ln in text.splitlines() if ln.strip() and not ln.lstrip().startswith("#")]
    if len(lines) < 2:
        raise ValueError("CSV needs a header and at least one data row")
    delim = max((";", "\t", ","), key=lambda d: lines[0].count(d))
    rows = list(csv.reader(lines, delimiter=delim))
    head = [h.strip() for h in rows[0]]
    low = [h.lower() for h in head]

    def find(*prefixes, exact=()):
        for i, h in enumerate(low):
            if h in exact or any(h.startswith(p) for p in prefixes):
                return i
        return None

    ia = find("angle", "deg", "winkel")
    if ia is None:
        raise ValueError("no angle column (name it 'angle_deg')")
    it = find("time", exact=("t", "t_s", "t[s]", "zeit"))
    ip = find("profile", "name")
    out: Dict[str, AngleLoad] = {}

    def add(name, a, v, t):
        p = out.setdefault(name, AngleLoad(name, [], [], [] if t is not None else None))
        p.angle.append(a)
        p.load.append(v)
        if p.time is not None and t is not None:
            p.time.append(t)

    try:
        if ip is not None:                                      # long format
            iv = next((i for i in range(len(head)) if i not in (ia, it, ip)), None)
            if iv is None:
                raise ValueError("no load column")
            for r in rows[1:]:
                add(r[ip].strip(), _num(r[ia]), _num(r[iv]), _num(r[it]) if it is not None else None)
        else:                                                   # wide format
            cols = [i for i in range(len(head)) if i not in (ia, it)]
            if not cols:
                raise ValueError("no load column")
            for r in rows[1:]:
                a = _num(r[ia])
                t = _num(r[it]) if it is not None else None
                for i in cols:
                    add(head[i] or f"col{i + 1}", a, _num(r[i]), t)
    except (ValueError, IndexError) as e:
        raise ValueError(f"bad CSV data: {e}") from e
    for p in out.values():                                      # sort by angle (time follows)
        order = sorted(range(len(p.angle)), key=p.angle.__getitem__)
        p.angle = [p.angle[i] for i in order]
        p.load = [p.load[i] for i in order]
        if p.time is not None:
            p.time = [p.time[i] for i in order]
    return out


class ProfileEngine:
    """Python port of the firmware trapezoid / load engine (preview and simulator)."""

    def __init__(self, p: Profile):
        self.p = p
        self.reset()

    def reset(self):
        self.phase = 0
        self.phase_t = 0.0
        self.cycles = 0

    def _len(self, ph: int) -> float:
        p = self.p
        return (p.t_delay, p.t_rise, p.t_high, p.t_fall, p.t_low)[ph]

    def trap(self, dt: float) -> float:
        p = self.p
        self.phase_t += dt
        for _ in range(8):
            if self.phase >= 5:
                break
            ln = self._len(self.phase)
            if self.phase_t < ln:
                break
            # as the firmware: carry the fraction of the last step; a time shortened live below the time already spent
            # in the phase ends it now and the next phase starts from its beginning
            self.phase_t = 0.0 if (self.phase_t - ln) > dt else (self.phase_t - ln)
            if self.phase < 4:
                self.phase += 1
            else:
                self.cycles += 1
                self.phase = 5 if (p.repeat and self.cycles >= p.repeat) else 1
        if self.phase >= 5:
            return p.low
        span = p.high - p.low
        if self.phase == 1:
            return p.low + span * self.phase_t / p.t_rise
        if self.phase == 2:
            return p.high
        if self.phase == 3:
            return p.high - span * self.phase_t / p.t_fall
        return p.low

    def load(self, rpm: float, angle_deg: float) -> float:
        p = self.p
        if p.kind == "fan":
            v = p.t0 + p.fan_k * (rpm / 1000.0) ** 2
        elif p.kind in ("constload", "curve"):
            v = p.level
        else:                                       # angle: the firmware table, linearly interpolated (mcf_dyno.c)
            key = (id(p.angle_deg), id(p.angle_nm), len(p.angle_nm))
            if getattr(self, "_tbl_key", None) != key:
                self._tbl, self._tbl_key = p.angle_table(), key
            if not self._tbl:
                return 0.0
            f = (angle_deg % 360.0) / 360.0 * len(self._tbl)
            i = int(f) % len(self._tbl)
            j = (i + 1) % len(self._tbl)
            v = self._tbl[i] + (f - int(f)) * (self._tbl[j] - self._tbl[i])
        return max(-p.load_max_nm, min(p.load_max_nm, v))

    def machine_torque(self, rpm: float, angle_deg: float) -> float:
        p = self.p
        if p.kind == "curve":                       # drive characteristic (mcf_dyno.c MCF_DYNO_P_CURVE)
            n_dir = rpm if p.level >= 0 else -rpm
            return p.level * (max(0.0, min(1.0, 1.0 - n_dir / p.no_load_rpm)) if p.no_load_rpm > 0 else 1.0)
        if p.drive and p.kind == "angle":           # drive torque, no sign of the rotation
            return self.load(rpm, angle_deg)
        s = max(-1.0, min(1.0, rpm / max(p.blend_rpm, 1.0)))
        return -s * self.load(rpm, angle_deg)


# --------------------------------------------------------------------------------------------------
# link to the target
# --------------------------------------------------------------------------------------------------
FAST = ("dyno.speedRpm", "dyno.torqueNm", "dyno.powerW", "dyno.elecPowerW", "dyno.refOut")
MOTOR_FAST = ("ctl.omegaCmd", "ctl.torqueCmdNm")         # motor operation: the ramped references of the firmware
SLOW = ("sys.state", "sys.faults", "meas.vdc", "meas.idq.q", "dyno.quadrant", "dyno.phase", "dyno.cycles",
        "dyno.fault", "dyno.regenLimited", "dyno.tProfile", "dyno.gate", "dyno.rampFrac",
        "qei.state", "qei.error", "qei.zeroOk", "qei.cpr", "qei.cprMeas", "qei.backErr", "qei.sweepErrMax")
# value parameters that may change while a profile runs: GUI / Profile key -> (firmware variable, value of the Profile,
# angle table must be rebuilt).  Same conversions as DynoLink.apply().
LIVE_PARAMS = {
    "level": ("dyno.level", lambda p: p.level, False),
    "low": ("dyno.low", lambda p: p.low, False),
    "high": ("dyno.high", lambda p: p.high, False),
    "t_delay": ("dyno.tDelay", lambda p: p.t_delay, False),
    "t_rise": ("dyno.tRise", lambda p: max(p.t_rise, 1e-3), False),
    "t_high": ("dyno.tHigh", lambda p: p.t_high, False),
    "t_fall": ("dyno.tFall", lambda p: max(p.t_fall, 1e-3), False),
    "t_low": ("dyno.tLow", lambda p: p.t_low, False),
    "repeat": ("dyno.repeat", lambda p: int(p.repeat), False),
    "t0": ("dyno.t0", lambda p: p.t0, False),
    "fan_k": ("dyno.fanK", lambda p: p.fan_k, False),
    "angle_table": ("dyno.angTbl", lambda p: p.angle_table(), True),      # the CSV profile, ANGLE_TABLE_N values
    "blend_rpm":("dyno.blendRpm", lambda p: p.blend_rpm, False),
    "load_max_nm": ("dyno.loadMaxNm", lambda p: p.load_max_nm, True),      # the table is clamped to it
    "torque_limit_nm": ("cmd.torqueLimitNm", lambda p: p.torque_limit_nm, False),
    "torque_slew_nmps": ("cmd.torqueSlewNmps", lambda p: p.torque_slew_nmps, False),
    "speed_limit_rpm": ("dyno.speedLimitRpm", lambda p: p.speed_limit_rpm, False),
    "active_rpm": ("dyno.activeRpm", lambda p: p.active_rpm, False),
    "active_ramp_s": ("dyno.activeRampS", lambda p: p.active_ramp_s, False),
    "no_load_rpm": ("dyno.noLoadRpm", lambda p: p.no_load_rpm, False),
}
GATE_NAMES = {0: "", 1: "waiting for the DUT (transistors off)", 2: "active"}
POLE_PAIRS_DEFAULT = 5                                  # Hurst DMA0204024B101 (mcf_config_m1.h MCF_POLE_PAIRS)


def encoder_text(d: Dict[str, float]) -> Tuple[str, bool]:
    """One line about the encoder from a sample, and whether it is OK (aligned, no error)."""
    if "qei.state" not in d:
        return "Encoder: -", False
    st, err = int(d.get("qei.state", 0)), int(d.get("qei.error", 0))
    cpr, meas = int(d.get("qei.cpr", 0)), int(d.get("qei.cprMeas", 0))
    check = (f"{meas} counts/rev measured (set {cpr}), back {int(d.get('qei.backErr', 0)):+d} counts, "
             f"max {math.degrees(d.get('qei.sweepErrMax', 0.0)):.0f} deg el")
    if err:
        hint = f" - set qei.cpr / MCF_QEI_CPR to {meas}?" if err == 5 and meas else ""
        return f"Encoder ERROR: {QEI_ERROR_NAMES.get(err, err)}{hint}\n{check}", False
    if st in (1, 2, 4, 5):
        return f"Encoder: {QEI_STATE_NAMES[st]} ... (the motor turns one revolution)", False
    if int(d.get("qei.zeroOk", 0)):
        return f"Encoder: aligned, zero at count 0\n{check}", True
    return "Encoder: not aligned (Re-align, or START aligns first)", False


class DynoLink:
    """Variable access + dyno control on a real target (pyx2cscope)."""

    def __init__(self, port: str, elf: str, baud: int = 460800, motor: int = 0, hb_timeout_ms: int = 1000):
        from pyx2cscope.x2cscope import X2CScope  # imported late: --sim and --help work without hardware
        self.prefix = f"mcf.motor[{motor}]."
        self.motor = motor
        self.hb_timeout_ms = hb_timeout_ms
        self._vars = {}
        self._hb = 0
        self._n = 0
        self.motor_mode = False                  # True after apply_motor(): plain motor operation, False: dyno profiles
        self.control = "speed"                   # motor operation: 'speed' | 'torque'
        self.x2c = X2CScope(port=port, baud_rate=baud, elf_file=elf)
        self.last: Dict[str, float] = {}
        self.t_start = time.time()
        self.rpm_per_rad_el = 30.0 / math.pi / POLE_PAIRS_DEFAULT

    # -- raw access --
    def var(self, name: str):
        v = self._vars.get(name)
        if v is None:
            # pyx2cscope (0.7) lists members of a struct array with the index at the end: mcf.motor.sys.state[0];
            # try that first (a miss is logged as an error by pyx2cscope), then the C notation mcf.motor[0].sys.state
            v = self.x2c.get_variable(f"mcf.motor.{name}[{self.motor}]")
            if v is None:
                v = self.x2c.get_variable(self.prefix + name)
            if v is None:
                raise KeyError(f"variable '{self.prefix + name}' not in the ELF (is the firmware built with the dyno code?)")
            self._vars[name] = v
        return v

    def write(self, name: str, value) -> None:
        self.var(name).set_value(value)

    def read(self, name: str) -> float:
        v = self.var(name).get_value()
        if v is None:                         # pyx2cscope: no / broken reply on the serial line
            raise IOError(f"no reply from the target reading '{name}'")
        return v

    def check_firmware(self) -> str:
        """'' when the ELF file matches the firmware running on the target, else what does not fit.  With an ELF of
        another build the variables sit at other addresses: every value read is wrong and every write changes some
        other variable (e.g. after a rebuild that was not loaded into the board)."""
        bad = []
        try:
            mc = self.x2c.get_variable("mcf.sys.mainCount")          # main loop counter: always counting
            if mc is not None:
                a = mc.get_value()
                time.sleep(0.05)
                if a is not None and mc.get_value() == a:
                    bad.append("mcf.sys.mainCount does not count")
        except Exception:  # noqa: BLE001 - older firmware without it: the plausibility checks below
            pass
        plausible = (("sys.state", lambda v: 0 <= v <= 5), ("qei.enable", lambda v: v in (0, 1)),
                     ("qei.dir", lambda v: v in (-1, 1)), ("qei.cpr", lambda v: 4 <= v <= 65535),
                     ("dyno.hbTimeoutMs", lambda v: 0 <= v <= 60000))
        for name, ok in plausible:
            try:
                v = self.read(name)
            except KeyError:                  # firmware without that part
                continue
            if not ok(v):
                bad.append(f"{name} = {v:g}")
        return ", ".join(bad)

    def close(self) -> None:
        try:
            self.x2c.disconnect()
        except Exception:  # noqa: BLE001
            pass

    # -- control --
    def apply(self, p: Profile) -> None:
        """Write all profile parameters.  The motor is not started."""
        p.validate()
        w = self.write
        w("dyno.run", 0)
        w("dyno.enable", 0)
        w("cmd.remote", 1)
        w("cmd.torqueLimitNm", p.torque_limit_nm)
        w("cmd.torqueSlewNmps", p.torque_slew_nmps)
        w("cmd.speedRampRpmps", 0.0)          # a ramp left from motor operation must not slow the speed profiles
        w("dyno.profile", PROFILE_IDS[p.kind])
        w("dyno.target", 1 if p.mode == "torque" else 0)
        w("dyno.level", p.level)
        w("dyno.low", p.low)
        w("dyno.high", p.high)
        w("dyno.tDelay", p.t_delay)
        w("dyno.tRise", max(p.t_rise, 1e-3))
        w("dyno.tHigh", p.t_high)
        w("dyno.tFall", max(p.t_fall, 1e-3))
        w("dyno.tLow", p.t_low)
        w("dyno.repeat", int(p.repeat))
        w("dyno.t0", p.t0)
        w("dyno.fanK", p.fan_k)
        if p.kind == "angle":
            self.write_angle_table(p.angle_table())
        w("dyno.blendRpm", p.blend_rpm)
        w("dyno.loadMaxNm", p.load_max_nm)
        w("dyno.speedLimitRpm", p.speed_limit_rpm)
        w("dyno.activeRpm", p.active_rpm)
        w("dyno.activeRampS", p.active_ramp_s)
        w("dyno.drive", 1 if p.drive else 0)
        w("dyno.noLoadRpm", p.no_load_rpm)
        self._commit_angle_table()                # the table in use, clamped to the new loadMaxNm
        w("dyno.fault", 0)
        w("dyno.hb", self._next_hb())
        w("dyno.hbTimeoutMs", self.hb_timeout_ms)
        self.motor_mode = False

    def update_live(self, p: Profile, keys) -> List[str]:
        """While the profile runs: write the changed value parameters 'keys' (Profile attribute names; 'angle_table'
        = the CSV profile of the angle load).  The firmware engine reads them every 1 ms tick: levels and times act at
        once (a shorter time than already elapsed in the present phase moves to the next phase), a new angle table
        replaces the old one within one tick.  Profile kind and speed / torque target cannot change while running.
        Returns the variables written."""
        p.validate()
        written, dirty = [], False
        for k in keys:
            spec = LIVE_PARAMS.get(k)
            if spec is None:
                continue
            var, get, rebuild = spec
            if k == "angle_table":
                if p.kind != "angle":
                    continue
                self.write_angle_table(get(p))
            else:
                self.write(var, get(p))
            written.append(var)
            dirty = dirty or rebuild
        if dirty:
            self._commit_angle_table()
            written.append("dyno.angleDirty")
        return written

    def _commit_angle_table(self, timeout_s: float = 0.3) -> None:
        """dyno.angleDirty = 1: the firmware replaces the table in use from dyno.angTbl within 1 ms and sets it back
        to 0 - waited for, so a table that was not taken over is reported"""
        self.write("dyno.angleDirty", 1)
        t_end = time.time() + timeout_s
        while time.time() < t_end:
            if int(self.read("dyno.angleDirty")) == 0:
                return
            time.sleep(0.01)
        raise IOError("angle table: the firmware did not take it over (dyno.angleDirty stays 1 - old firmware?)")

    def write_angle_table(self, values: List[float]) -> None:
        """dyno.angTbl[ANGLE_TABLE_N] (one 4-byte RAM write per value: the target's X2Cscope ignores longer put-RAM
        frames; 128 values take about 0.1 s), read back in one frame and compared.  The firmware takes the table over
        with dyno.angleDirty = 1, written by the caller afterwards."""
        import struct
        if len(values) != ANGLE_TABLE_N:
            raise ValueError(f"angle table needs {ANGLE_TABLE_N} values, not {len(values)}")
        v = self.var("dyno.angTbl")
        if len(v) != ANGLE_TABLE_N:
            raise KeyError(f"dyno.angTbl has {len(v)} elements in the ELF, expected {ANGLE_TABLE_N} (old firmware?)")
        for i, x in enumerate(values):
            v.l_net.put_ram(v.info.address + 4 * i, 4, bytearray(struct.pack("<f", float(x))))
        back = v.get_value()
        if back is None or len(back) != ANGLE_TABLE_N or max(abs(a - b) for a, b in zip(back, values)) > 1e-6:
            raise IOError("angle table: read back does not match what was written")

    def _next_hb(self) -> int:
        self._hb = (self._hb + 1) & 0xFFFF
        return self._hb

    def start(self) -> None:
        """Enable the engine, start the motor, start the profile (profile time 0)."""
        time.sleep(0.05)                      # the angle table is rebuilt in the background (8 ms)
        self.write("dyno.enable", 1)
        self.write("cmd.runRemote", 1)
        self.write("dyno.run", 1)

    # -- plain motor operation (no profile engine) --
    def apply_motor(self, control: str, setpoint: float, ramp: float, torque_limit_nm: float,
                    speed_limit_rpm: float) -> None:
        """Motor operation: speed control (setpoint [rpm], ramp [rpm/s]) or torque control (setpoint [Nm],
        ramp = torque slew [Nm/s]).  The firmware ramps the reference from 0 at the start.  The motor is not started."""
        if control not in MOTOR_CONTROLS:
            raise ValueError(f"control must be one of {MOTOR_CONTROLS}")
        if control == "speed" and abs(setpoint) > DEFAULT_SPEED_LIMIT_RPM:
            raise ValueError(f"speed setpoint {setpoint} rpm beyond +-{DEFAULT_SPEED_LIMIT_RPM:.0f}")
        if ramp < 0 or torque_limit_nm < 0 or speed_limit_rpm < 0:
            raise ValueError("ramp and limits must be >= 0")
        w = self.write
        w("dyno.run", 0)
        w("dyno.enable", 0)                   # the profile engine does not touch the references
        w("cmd.remote", 1)
        w("dyno.fault", 0)
        self.set_motor_limits(torque_limit_nm, speed_limit_rpm)
        w("cmd.speedRefRpmRemote", 0.0)
        w("cmd.torqueRefNm", 0.0)
        w("cmd.mode", 1 if control == "torque" else 0)
        self.control = control
        self.set_motor_ramp(ramp)
        self.set_motor_setpoint(setpoint)
        w("dyno.hb", self._next_hb())
        w("dyno.hbTimeoutMs", self.hb_timeout_ms)
        self.motor_mode = True

    def set_motor_setpoint(self, value: float) -> None:
        """New setpoint while running (or before the start): the firmware ramps to it."""
        if self.control == "torque":
            self.write("cmd.torqueRefNm", float(value))
        else:
            self.write("cmd.speedRefRpmRemote", float(value))

    def set_motor_ramp(self, ramp: float) -> None:
        """speed: reference ramp [rpm/s]; torque: reference slew [Nm/s]; 0 = the motor's acceleration limit / no slew limit"""
        if self.control == "torque":
            self.write("cmd.torqueSlewNmps", float(ramp))
        else:
            self.write("cmd.speedRampRpmps", float(ramp))

    def set_motor_limits(self, torque_limit_nm: float, speed_limit_rpm: float) -> None:
        """torque (current) limit [Nm]; speed limit [rpm] above which the torque of torque control fades out"""
        self.write("cmd.torqueLimitNm", float(torque_limit_nm))
        self.write("dyno.speedLimitRpm", float(speed_limit_rpm))

    def start_motor(self) -> None:
        self.write("cmd.runRemote", 1)

    def realign(self) -> None:
        """Forget the encoder zero and align again now (the motor is held and turns one revolution forward and back).
        Only while the motor is stopped."""
        if int(self.read("sys.state")) not in (1, 5):
            raise RuntimeError("the motor must be stopped to align the encoder")
        self.write("qei.realign", 1)

    def stop(self) -> None:
        """Safe stop: profile off (reference 0), motor coasts."""
        # the run command first: the motor is released before the profile engine is switched off
        for name, val in (("cmd.runRemote", 0), ("dyno.run", 0), ("dyno.enable", 0), ("dyno.hbTimeoutMs", 0)):
            try:
                self.write(name, val)
            except Exception:  # noqa: BLE001 - keep trying the rest
                pass

    def hold_profile(self, run: bool) -> None:
        self.write("dyno.run", 1 if run else 0)

    def clear_fault(self) -> None:
        self.write("dyno.fault", 0)
        self.write("cmd.clearFault", 1)

    # -- polling --
    def sample(self) -> Dict[str, float]:
        """One sample.  The fast numbers every call, the slow ones every 5th.  Also feeds the heartbeat."""
        self._n += 1
        d = dict(self.last)
        for n in FAST + (MOTOR_FAST if self.motor_mode else ()):
            d[n] = float(self.read(n))
        if self._n % 5 == 1:
            for n in SLOW:
                try:
                    d[n] = float(self.read(n))
                except KeyError:              # firmware without the encoder check: leave the value out
                    pass
            self.write("dyno.hb", self._next_hb())
        if self.motor_mode:
            d["motor.speedRefRpm"] = d.get("ctl.omegaCmd", 0.0) * self.rpm_per_rad_el
            d["motor.torqueRefNm"] = d.get("ctl.torqueCmdNm", 0.0)
        d["t"] = time.time() - self.t_start
        d["dut_torque"] = -d["dyno.torqueNm"]
        d["dut_power"] = -d["dyno.powerW"]
        d["state_name"] = STATE_NAMES.get(int(d.get("sys.state", 0)), "?")
        self.last = d
        return d

    def done(self, d: Dict[str, float]) -> bool:
        """trapezoid with a repeat count has finished"""
        return d.get("dyno.phase", 0) >= 5 and d.get("dyno.cycles", 0) > 0

    def faulted(self, d: Dict[str, float]) -> bool:
        return int(d.get("sys.state", 0)) == 5 or int(d.get("dyno.fault", 0)) != 0

    def busy_aligning(self, d: Dict[str, float]) -> bool:
        """the encoder alignment / check runs (the motor is energised without a run command)"""
        return int(d.get("qei.state", 0)) in (1, 2, 4, 5)


# motor model of the simulator, as the firmware configuration (mcf_config_m1.h: 1.5 MCF_KE_MECH, MCF_RS)
SIM_KT_NM_PER_A = 0.0696
SIM_RS_OHM = 0.241


class SimLink(DynoLink):
    """Offline stand-in with the same interface: a DUT turning at a slowly varying speed, a first-order torque loop."""

    def __init__(self, *_, **__):
        self.prefix = ""
        self.hb_timeout_ms = 0
        self.t_start = time.time()
        self.last = {}
        self._n = 0
        self.prof: Optional[Profile] = None
        self.eng: Optional[ProfileEngine] = None
        self.running = False
        self.t_run = 0.0
        self.t_prev = time.time()
        self.rpm = 0.0
        self.torque = 0.0
        self.angle = 0.0
        self.ref = 0.0
        self.x2c = None
        self.motor_mode = False
        self.control = "speed"
        self.m_set = self.m_ramp = self.m_ref = 0.0
        self.m_tlim = DEFAULT_TORQUE_LIMIT_NM
        self.m_slim = DEFAULT_SPEED_LIMIT_RPM
        self.align_t = time.time()             # the firmware aligns the encoder right after power-up

    def apply(self, p: Profile) -> None:
        p.validate()
        self.prof = p
        self.eng = ProfileEngine(p)
        self.motor_mode = False

    def update_live(self, p: Profile, keys) -> List[str]:
        """new values for the running profile: the engine keeps its phase / time (as the firmware does)"""
        p.validate()
        self.prof = p
        if self.eng:
            self.eng.p = p
        return [LIVE_PARAMS[k][0] for k in keys if k in LIVE_PARAMS]

    def apply_motor(self, control: str, setpoint: float, ramp: float, torque_limit_nm: float,
                    speed_limit_rpm: float) -> None:
        if control not in MOTOR_CONTROLS:
            raise ValueError(f"control must be one of {MOTOR_CONTROLS}")
        self.control, self.m_set, self.m_ramp = control, setpoint, ramp
        self.m_tlim, self.m_slim = torque_limit_nm, speed_limit_rpm
        self.motor_mode = True

    def set_motor_setpoint(self, value: float) -> None:
        self.m_set = float(value)

    def set_motor_ramp(self, ramp: float) -> None:
        self.m_ramp = float(ramp)

    def set_motor_limits(self, torque_limit_nm: float, speed_limit_rpm: float) -> None:
        self.m_tlim, self.m_slim = float(torque_limit_nm), float(speed_limit_rpm)

    def start_motor(self) -> None:
        self.running = True
        self.m_ref = self.rpm if self.control == "speed" else 0.0
        self.t_prev = time.time()

    def realign(self) -> None:
        if self.running:
            raise RuntimeError("the motor must be stopped to align the encoder")
        self.align_t = time.time()

    def check_firmware(self) -> str:
        return ""

    def _motor_step(self, dt: float) -> None:
        """1 ms of the simulated motor operation: ramped reference, free shaft (inertia + friction)"""
        if self.control == "speed":
            rate = self.m_ramp if self.m_ramp > 0 else 19000.0
            self.m_ref += max(-rate * dt, min(rate * dt, self.m_set - self.m_ref))
            self.rpm += 0.02 * (self.m_ref - self.rpm)
            self.torque += 0.02 * (0.004 + 0.002 * self.rpm / 1000.0 - self.torque)
        else:
            lim = self.m_tlim if self.m_tlim > 0 else DEFAULT_TORQUE_LIMIT_NM
            tgt = max(-lim, min(lim, self.m_set))
            over = (self.rpm if tgt > 0 else -self.rpm) - self.m_slim
            if self.m_slim > 0 and over > 0:
                tgt *= max(0.0, 1.0 - over / 100.0)
            rate = self.m_ramp if self.m_ramp > 0 else 1e6
            self.m_ref += max(-rate * dt, min(rate * dt, tgt - self.m_ref))
            self.torque += 0.05 * (self.m_ref - self.torque)
            fric = 0.004 + 0.004 * abs(self.rpm) / 1000.0          # friction [Nm], opposes the rotation
            if abs(self.rpm) < 1.0 and abs(self.torque) <= fric:
                self.rpm = 0.0                                       # sticks
            else:
                self.rpm += 50000.0 * dt * (self.torque - math.copysign(fric, self.rpm or self.torque))

    def start(self) -> None:
        self.running = True
        self.t_run = 0.0
        self.t_dut = 0.0
        self.gate, self.gate_ms, self.ramp_t = 0, 0, 0.0
        self.eng.reset()
        self.t_prev = time.time()

    def _gate_step(self, p: Profile, dt: float) -> bool:
        """the firmware's activation gate (mcf_dyno.c MCF_DynoGate): True = energised"""
        if not p.torque_mode or p.active_rpm <= 0:
            if self.gate != 2:
                self.gate, self.ramp_t = 2, 0.0
        elif self.gate != 2:
            self.gate = 1
            self.gate_ms = self.gate_ms + 1 if abs(self.rpm) >= p.active_rpm else 0
            if self.gate_ms >= 20:
                self.gate, self.gate_ms, self.ramp_t = 2, 0, 0.0
        else:
            self.gate_ms = self.gate_ms + 1 if abs(self.rpm) < 0.8 * p.active_rpm else 0
            if self.gate_ms >= 200:
                self.gate, self.gate_ms = 1, 0
        if self.gate == 2:
            self.ramp_t += dt
            self.ramp = min(1.0, self.ramp_t / p.active_ramp_s) if p.active_ramp_s > 0 else 1.0
            return True
        self.ramp = 0.0
        return False

    def stop(self) -> None:
        self.running = False

    def hold_profile(self, run: bool) -> None:
        self.running = run

    def clear_fault(self) -> None:
        pass

    def close(self) -> None:
        pass

    def sample(self) -> Dict[str, float]:
        now = time.time()
        dt = min(now - self.t_prev, 0.2)
        self.t_prev = now
        p = self.prof
        if self.running and self.motor_mode:
            self.t_run += dt
            for _ in range(min(max(1, int(dt / 0.001)), 200)):
                self._motor_step(0.001)
                self.angle = (self.angle + self.rpm * 6.0 * 0.001) % 360.0
            self.ref = self.m_ref
        elif self.running and p:
            self.t_dut += dt
            # the "DUT" starts from standstill after 1 s, then drives the shaft at 1500 rpm +- 1000 rpm slowly swinging
            # (all four quadrants of the dyno are visited); the activation gate switches the dyno on above active_rpm
            spin = min(1.0, max(0.0, (self.t_dut - 1.0) / 3.0))
            dut = spin * (1500.0 + 1000.0 * math.sin(self.t_dut * 0.35)) if p.torque_mode else 0.0
            steps = max(1, int(dt / 0.001))
            for _ in range(min(steps, 200)):
                on = self._gate_step(p, 0.001)
                if on:
                    self.t_run += 0.001                  # the profile time is held while the gate waits
                if not on:
                    self.ref = 0.0
                elif p.kind == "trap":
                    self.ref = self.eng.trap(0.001)
                elif p.kind == "const":
                    self.ref = p.level
                else:
                    self.ref = self.eng.machine_torque(self.rpm, self.angle)
                if p.torque_mode:
                    self.ref *= self.ramp                # activation ramp
                    lim = p.torque_limit_nm if p.torque_limit_nm > 0 else DEFAULT_TORQUE_LIMIT_NM
                    tgt = max(-lim, min(lim, self.ref))
                    if p.drive and p.speed_limit_rpm > 0:   # run-away protection: fade above the speed limit
                        over = (self.rpm if tgt > 0 else -self.rpm) - p.speed_limit_rpm
                        if over > 0:
                            tgt *= max(0.0, 1.0 - over / 100.0)
                    self.torque += 0.02 * (tgt - self.torque) if on else -self.torque
                    if p.drive:                          # motor operation: the machine turns the free shaft itself
                        fric = 0.004 + 0.004 * abs(self.rpm) / 1000.0
                        if abs(self.rpm) < 1.0 and abs(self.torque) <= fric:
                            self.rpm = 0.0
                        else:
                            self.rpm += 50.0 * (self.torque - math.copysign(fric, self.rpm or self.torque))
                    else:
                        self.rpm += 0.003 * (dut - self.rpm)
                else:
                    self.rpm += 0.01 * (self.ref - self.rpm)
                    self.torque += 0.02 * (0.004 * self.rpm / 1000.0 - self.torque)
                self.angle = (self.angle + self.rpm * 6.0 * 0.001) % 360.0
        else:
            self.ref = 0.0
            self.torque *= 0.9
            self.rpm *= 0.98
        self._n += 1
        pmech = self.torque * self.rpm * math.pi / 30.0
        d = {
            "t": now - self.t_start,
            "dyno.speedRpm": self.rpm, "dyno.torqueNm": self.torque, "dyno.powerW": pmech,
            # as the firmware in steady state: mechanical power + copper loss 1.5 Rs iq^2 (id = 0, no inverter losses)
            "dyno.elecPowerW": pmech + 1.5 * SIM_RS_OHM * (self.torque / SIM_KT_NM_PER_A) ** 2, "dyno.refOut": self.ref,
            "sys.state": 3 if (self.running and (self.motor_mode or getattr(self, "gate", 2) == 2)) else 1, "sys.faults": 0, "meas.vdc": 24.0,
            "meas.idq.q": self.torque / SIM_KT_NM_PER_A,
            "dyno.quadrant": 0 if abs(self.rpm) < 20 or abs(self.torque) < 0.002 else
            (1 if self.rpm > 0 and self.torque > 0 else 2 if self.rpm < 0 and self.torque > 0 else 3 if self.rpm < 0 else 4),
            "dyno.phase": self.eng.phase if (self.eng and p and p.kind == "trap") else 0,
            "dyno.cycles": self.eng.cycles if self.eng else 0, "dyno.fault": 0, "dyno.regenLimited": 0,
            "dyno.tProfile": self.t_run,
            "dyno.gate": getattr(self, "gate", 0) if self.running and not self.motor_mode else 0,
            "dyno.rampFrac": getattr(self, "ramp", 0.0) if self.running and not self.motor_mode else 0.0,
        }
        ta = now - self.align_t                  # simulated encoder alignment: 0.3 + 0.3 + 1.15 + 1.3 s
        qst = 1 if ta < 0.3 else 2 if ta < 0.6 else 4 if ta < 1.75 else 5 if ta < 3.05 else (3 if self.running else 0)
        d.update({"qei.state": qst, "qei.error": 0, "qei.zeroOk": 0 if ta < 3.05 else 1, "qei.cpr": 1000,
                  "qei.cprMeas": 1000 if ta >= 1.75 else 0, "qei.backErr": 0, "qei.sweepErrMax": 0.17})
        if self.motor_mode:
            d["motor.speedRefRpm"] = self.m_ref if self.control == "speed" else self.rpm
            d["motor.torqueRefNm"] = self.m_ref if self.control == "torque" else self.torque
        d["dut_torque"] = -d["dyno.torqueNm"]
        d["dut_power"] = -d["dyno.powerW"]
        d["state_name"] = STATE_NAMES[int(d["sys.state"])]
        self.last = d
        return d


# --------------------------------------------------------------------------------------------------
# serial port discovery
# --------------------------------------------------------------------------------------------------
DYNO_PROCESSOR = "X2C_GENERIC_MICROCHIP_DSPIC33A"
DYNO_APP_VERSION = 0x0800           # X2C_APP_VERSION in the firmware's diagnostics.c
DYNO_BAUD_RATES = (460800, 115200)


def list_serial_ports() -> List[Tuple[str, str]]:
    """(device, description) of every serial port of the system."""
    from serial.tools import list_ports
    return [(p.device, p.description) for p in sorted(list_ports.comports())]


def probe_port(port: str, baud: int, timeout: float = 0.3) -> Optional[Tuple[str, int]]:
    """Ask for the X2Cscope device info (reads only).  (processor, application version) or None if nothing answers.
    Raises serial.SerialException if the port cannot be opened (e.g. used by another program)."""
    from mchplnet.interfaces.uart import LNetSerial
    from mchplnet.lnet import LNet
    itf = LNetSerial(port=port, baud_rate=baud)
    try:
        itf._open_port()
        itf.serial.timeout = timeout
        itf.serial.reset_input_buffer()
        try:
            info = LNet(itf, handshake=False).get_device_info()
        except Exception:  # noqa: BLE001 - silence or a foreign protocol
            return None
        return str(info.processor_id) if info.uc_width else "unknown", info.app_version
    finally:
        itf.stop()


def find_dyno(baud: int = 460800, progress=lambda text: None, cancelled=lambda: False):
    """Probe all serial ports for the dyno, 'baud' first.  Returns ((port, baud) or None, [one report line per port])."""
    from serial.tools import list_ports
    from dyno_torque import MAGTROL_VID
    report = []
    magtrol = {p.device for p in list_ports.comports() if p.vid == MAGTROL_VID}
    for port, _ in list_serial_ports():
        if port in magtrol:                 # the torque sensor (921600 baud, Mag.NET): not probed with X2Cscope
            report.append(f"{port}: Magtrol torque sensor (skipped)")
            continue
        found = "no answer"
        for b in dict.fromkeys((baud,) + DYNO_BAUD_RATES):
            if cancelled():
                return None, report
            progress(f"searching the dyno: {port} @ {b} ...")
            try:
                reply = probe_port(port, b)
            except Exception as e:  # noqa: BLE001
                found = f"cannot open ({e})"
                break
            if reply is None:
                continue
            if reply == (DYNO_PROCESSOR, DYNO_APP_VERSION):
                return (port, b), report + [f"{port}: dyno found @ {b}"]
            found = f"other X2Cscope target ({reply[0]}, application version 0x{reply[1]:04X})"
            break
        report.append(f"{port}: {found}")
    return None, report


def open_link(port: Optional[str], elf: Optional[str], baud: int, motor: int, sim: bool = False,
              hb_timeout_ms: int = 1000) -> DynoLink:
    if sim:
        return SimLink()
    if not port or not elf:
        raise ValueError("--port and --elf are required (or use --sim)")
    return DynoLink(port, elf, baud=baud, motor=motor, hb_timeout_ms=hb_timeout_ms)


CSV_FIELDS = ["t", "dyno.refOut", "dyno.speedRpm", "dyno.torqueNm", "dyno.powerW", "dut_torque", "dut_power",
              "dyno.elecPowerW", "meas.vdc", "meas.idq.q", "dyno.quadrant", "sys.state", "sys.faults", "dyno.fault",
              "motor.speedRefRpm", "motor.torqueRefNm", "qei.state", "qei.error",
              "ts.torqueNm", "ts.speedRpm", "ts.angleDeg", "ts.powerW"]       # Magtrol TS sensor (GUI), machine convention


class CsvLog:
    def __init__(self, path: str):
        self.f = open(path, "w", newline="", encoding="utf-8")
        self.w = csv.writer(self.f)
        self.w.writerow(CSV_FIELDS)

    def add(self, d: Dict[str, float]) -> None:
        self.w.writerow([d.get(k, "") for k in CSV_FIELDS])

    def close(self) -> None:
        self.f.close()
