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
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

PROFILE_IDS = {"idle": 0, "const": 1, "trap": 2, "fan": 3, "constload": 4, "angle": 5}
PROFILE_LABELS = {
    "const": "Constant reference",
    "trap": "Trapezoid (low / high, ramps)",
    "fan": "Fan load  (T ~ speed^2)",
    "constload": "Constant load (opposes rotation)",
    "angle": "Angle dependent load",
}
STATE_NAMES = {0: "INIT", 1: "STOPPED", 2: "STARTING", 3: "RUNNING", 4: "STOPPING", 5: "FAULT"}
FAULT_BITS = {}  # filled by the user from mcf_types.h if wanted; the raw mask is shown otherwise

# motor limits of the Hurst DMA0204024B101 build (Kt = 0.0696 Nm/A, 4.53 A): the firmware clamps anyway
DEFAULT_TORQUE_LIMIT_NM = 0.31
DEFAULT_SPEED_LIMIT_RPM = 6000.0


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
    t0: float = 0.0                 # fan / angle: constant part of the load [Nm]
    fan_k: float = 0.005            # fan: load at 1000 rpm [Nm]
    amp: List[float] = field(default_factory=lambda: [0.02, 0.0, 0.0])    # angle harmonics [Nm]
    ph: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])      # [rad]
    angle_offset_deg: float = 0.0
    blend_rpm: float = 100.0
    load_max_nm: float = DEFAULT_TORQUE_LIMIT_NM
    speed_limit_rpm: float = DEFAULT_SPEED_LIMIT_RPM
    torque_limit_nm: float = DEFAULT_TORQUE_LIMIT_NM
    torque_slew_nmps: float = 0.0   # 0 = none

    # -- helpers --
    @property
    def torque_mode(self) -> bool:
        return self.kind in ("fan", "constload", "angle") or self.mode == "torque"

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
        if len(self.amp) != 3 or len(self.ph) != 3:
            raise ValueError("amp / ph need 3 values")
        if self.kind in ("trap", "const") and self.mode == "speed":
            for v in (self.level, self.low, self.high):
                if abs(v) > DEFAULT_SPEED_LIMIT_RPM:
                    raise ValueError(f"speed reference {v} rpm beyond +-{DEFAULT_SPEED_LIMIT_RPM:.0f}")
        if self.torque_limit_nm < 0 or self.load_max_nm < 0:
            raise ValueError("limits must be >= 0")

    def to_dict(self) -> dict:
        return dataclasses.asdict(self)

    @classmethod
    def from_dict(cls, d: dict) -> "Profile":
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
        if self.kind == "angle":
            xs = [360.0 * i / n for i in range(n + 1)]
            ys = []
            for x in xs:
                a = math.radians(x + self.angle_offset_deg)
                v = self.t0 + sum(self.amp[h] * math.sin((h + 1) * a + self.ph[h]) for h in range(3))
                ys.append(max(-self.load_max_nm, min(self.load_max_nm, v)))
            return "mechanical angle [deg]", "load torque [Nm]", xs, ys
        return "", "", [], []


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
    """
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
            self.phase_t -= ln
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
        elif p.kind == "constload":
            v = p.level
        else:
            a = math.radians(angle_deg + p.angle_offset_deg)
            v = p.t0 + sum(p.amp[h] * math.sin((h + 1) * a + p.ph[h]) for h in range(3))
        return max(-p.load_max_nm, min(p.load_max_nm, v))

    def machine_torque(self, rpm: float, angle_deg: float) -> float:
        s = max(-1.0, min(1.0, rpm / max(self.p.blend_rpm, 1.0)))
        return -s * self.load(rpm, angle_deg)


# --------------------------------------------------------------------------------------------------
# link to the target
# --------------------------------------------------------------------------------------------------
FAST = ("dyno.speedRpm", "dyno.torqueNm", "dyno.powerW", "dyno.elecPowerW", "dyno.refOut")
SLOW = ("sys.state", "sys.faults", "meas.vdc", "meas.idq.q", "dyno.quadrant", "dyno.phase", "dyno.cycles",
        "dyno.fault", "dyno.regenLimited", "dyno.tProfile")


class DynoLink:
    """Variable access + dyno control on a real target (pyx2cscope)."""

    def __init__(self, port: str, elf: str, baud: int = 115200, motor: int = 0, hb_timeout_ms: int = 1000):
        from pyx2cscope.x2cscope import X2CScope  # imported late: --sim and --help work without hardware
        self.prefix = f"mcf.motor[{motor}]."
        self.motor = motor
        self.hb_timeout_ms = hb_timeout_ms
        self._vars = {}
        self._hb = 0
        self._n = 0
        self.x2c = X2CScope(port=port, baud_rate=baud, elf_file=elf)
        self.last: Dict[str, float] = {}
        self.t_start = time.time()

    # -- raw access --
    def var(self, name: str):
        v = self._vars.get(name)
        if v is None:
            v = self.x2c.get_variable(self.prefix + name)
            if v is None and self.motor == 0:
                # pyx2cscope lists members of a struct array with the index at the end: mcf.motor.sys.state[0]
                v = self.x2c.get_variable(f"mcf.motor.{name}[0]")
            if v is None:
                raise KeyError(f"variable '{self.prefix + name}' not in the ELF (is the firmware built with the dyno code?)")
            self._vars[name] = v
        return v

    def write(self, name: str, value) -> None:
        self.var(name).set_value(value)

    def read(self, name: str) -> float:
        return self.var(name).get_value()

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
        for h in range(3):
            w(f"dyno.amp{h + 1}", p.amp[h])
            w(f"dyno.ph{h + 1}", p.ph[h])
        w("dyno.angOffDeg", p.angle_offset_deg)
        w("dyno.blendRpm", p.blend_rpm)
        w("dyno.loadMaxNm", p.load_max_nm)
        w("dyno.speedLimitRpm", p.speed_limit_rpm)
        w("dyno.angleDirty", 1)
        w("dyno.fault", 0)
        w("dyno.hb", self._next_hb())
        w("dyno.hbTimeoutMs", self.hb_timeout_ms)

    def _next_hb(self) -> int:
        self._hb = (self._hb + 1) & 0xFFFF
        return self._hb

    def start(self) -> None:
        """Enable the engine, start the motor, start the profile (profile time 0)."""
        time.sleep(0.05)                      # the angle table is rebuilt in the background (8 ms)
        self.write("dyno.enable", 1)
        self.write("cmd.runRemote", 1)
        self.write("dyno.run", 1)

    def stop(self) -> None:
        """Safe stop: profile off (reference 0), motor coasts."""
        for name, val in (("dyno.run", 0), ("cmd.runRemote", 0), ("dyno.enable", 0), ("dyno.hbTimeoutMs", 0)):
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
        for n in FAST:
            d[n] = float(self.read(n))
        if self._n % 5 == 1:
            for n in SLOW:
                d[n] = float(self.read(n))
            self.write("dyno.hb", self._next_hb())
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

    def apply(self, p: Profile) -> None:
        p.validate()
        self.prof = p
        self.eng = ProfileEngine(p)

    def start(self) -> None:
        self.running = True
        self.t_run = 0.0
        self.eng.reset()
        self.t_prev = time.time()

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
        if self.running and p:
            self.t_run += dt
            # the "DUT" drives the shaft: 1500 rpm +- 1000 rpm slowly swinging (all four quadrants of the dyno are visited)
            dut = 1500.0 + 1000.0 * math.sin(self.t_run * 0.35) if p.torque_mode else 0.0
            steps = max(1, int(dt / 0.001))
            for _ in range(min(steps, 200)):
                if p.kind == "trap":
                    self.ref = self.eng.trap(0.001)
                elif p.kind == "const":
                    self.ref = p.level
                else:
                    self.ref = self.eng.machine_torque(self.rpm, self.angle)
                if p.torque_mode:
                    self.torque += 0.02 * (self.ref - self.torque)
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
            "dyno.elecPowerW": pmech * 1.1 + 2.0 + 20.0 * self.torque ** 2, "dyno.refOut": self.ref,
            "sys.state": 3 if self.running else 1, "sys.faults": 0, "meas.vdc": 24.0,
            "meas.idq.q": self.torque / 0.0696,
            "dyno.quadrant": 0 if abs(self.rpm) < 20 or abs(self.torque) < 0.002 else
            (1 if self.rpm > 0 and self.torque > 0 else 2 if self.rpm < 0 and self.torque > 0 else 3 if self.rpm < 0 else 4),
            "dyno.phase": self.eng.phase if (self.eng and p and p.kind == "trap") else 0,
            "dyno.cycles": self.eng.cycles if self.eng else 0, "dyno.fault": 0, "dyno.regenLimited": 0,
            "dyno.tProfile": self.t_run,
        }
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
DYNO_BAUD_RATES = (115200, 460800)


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


def find_dyno(baud: int = 115200, progress=lambda text: None, cancelled=lambda: False):
    """Probe all serial ports for the dyno, 'baud' first.  Returns ((port, baud) or None, [one report line per port])."""
    report = []
    for port, _ in list_serial_ports():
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
              "dyno.elecPowerW", "meas.vdc", "meas.idq.q", "dyno.quadrant", "sys.state", "sys.faults", "dyno.fault"]


class CsvLog:
    def __init__(self, path: str):
        self.f = open(path, "w", newline="", encoding="utf-8")
        self.w = csv.writer(self.f)
        self.w.writerow(CSV_FIELDS)

    def add(self, d: Dict[str, float]) -> None:
        self.w.writerow([d.get(k, "") for k in CSV_FIELDS])

    def close(self) -> None:
        self.f.close()
