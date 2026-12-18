"""dyno_torque.py -- Magtrol TS 100 series in-line torque sensor (here TS105, 2 Nm) over its USB CDC port (virtual COM).

Mag.NET commands (TS 100 manual, chapter 5): ASCII, upper case, a space before an argument, <cr><lf> after every command
and every reply, 921600 baud 8N1, no handshake.  CONF commands want ~50 ms before the next command, MEAS ~2 ms.

  *IDN?                        Magtrol,TS105,F-0141,<stator rev>,<rotor rev>   (rotor rev "--": no rotor communication)
  CONF:MEAS TORQUE,SPEED,QUADPOS   -> CONFIGURED      the values MEAS:CONF returns, in this order
  MEAS:CONF                    -> 0.052,200.0,123.25  (torque [Nm], speed [rpm], encoder position [deg] or counts)
  CONF:FILTER n / ?            torque filter (-3 dB): 0 1.5 kHz, 1 2 Hz, 2 5 Hz, 3 10 Hz, 4 20 Hz, 5 50 Hz (default), 6 100 Hz
  CONF:SPEED n / ?             speed method: 0 delta T 360 deg (default), 1 delta T 12 deg, 2 gated, 3 sum 1x / revolution
  CONF:GATETIME n / ?          gate time of the gated method: 1 0.2 s, 2 0.5 s, 3 1 s (default), 4 2 s, 5 5 s
  CONF:INVERT SPEED n / ?      0 absolute value (default), 1 signed, 2 signed inverted
  CONF:QUADOUT n / ?           QUADPOS as 0 0...360 deg, 1 0...65536 counts
  FUNC:TARE SET|SAVE|RESET     tare = present torque (RAM) | tare into the NVM | back to the calibrated zero
  FUNC:BITE                    built-in test: output 0 for 5.5 s, then +60 % of the rated torque for 5 s (no torque applied!)
  FUNC:QUADRESET ZERO|INDEX    encoder position 0 here | at the next index pulse
  FUNC:DATE ?                  calibration date YYYY-MM-DD
Errors: ERR:SYNTAX, ERR:NO COMMAND GROUP.

The USB does NOT power the sensor: it needs 12...32 V DC (24 V) on the M12 8-pole connector.  Without that the port is
there (the USB side is isolated and USB powered) but takes no data - writes time out.

A reader thread asks MEAS:CONF continuously (TorqueSensor.latest()); commands from the GUI share the port through a lock.
"""
from __future__ import annotations

import math
import random
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

MAGTROL_VID = 0x2BCF                         # USB vendor id of the Magtrol sensors (TS: product id 0x0030)
TS_BAUD = 921600                             # manual 5.1 (the USB CDC port: the value is passed on, the default works)
BAUD_RATES = (921600, 460800, 230400, 115200, 57600, 38400, 19200, 9600)
SIM_PORT = "<simulator>"                     # port name of SimTorqueSensor
CONF_DELAY_S = 0.05                          # manual 5.3: 50 ms after a CONF command
MEAS_LIST = "TORQUE,SPEED,QUADPOS"

# rated torque [Nm] per model (data sheet, "Nenndrehmoment"); peak 200 %, static without damage 300 %
RATED_NM = {"TS199": 0.02, "TS100": 0.05, "TS101": 0.1, "TS102": 0.2, "TS103": 0.5, "TS104": 1.0, "TS105": 2.0,
            "TS106": 5.0, "TS107": 10.0, "TS108": 10.0, "TS109": 20.0, "TS110": 50.0, "TS111": 100.0,
            "TS112": 200.0, "TS113": 500.0}
PEAK_FACTOR = 2.0                            # max. dynamic torque (peak) = 200 % of the rated torque
BITE_S = 10.5                                # B.I.T.E.: 5.5 s zero, then 60 % for 5 s
BITE_LEVEL = 0.6

FILTERS = {0: "1.5 kHz", 1: "2 Hz", 2: "5 Hz", 3: "10 Hz", 4: "20 Hz", 5: "50 Hz (default)", 6: "100 Hz"}
SPEED_METHODS = {0: "Delta T, mean of the last 360 deg (default)", 1: "Delta T, mean of the last 12 deg",
                 2: "Gated (gate time)", 3: "Sum of 360 pulses, once per revolution"}
GATE_TIMES = {1: "0.2 s", 2: "0.5 s", 3: "1.0 s (default)", 4: "2.0 s", 5: "5.0 s"}
SPEED_SIGNS = {0: "absolute value (default)", 1: "signed", 2: "signed, inverted"}
# setting key -> (query / set command, choices)
SETTINGS = {"filter": ("CONF:FILTER", FILTERS), "speed": ("CONF:SPEED", SPEED_METHODS),
            "gatetime": ("CONF:GATETIME", GATE_TIMES), "speed_sign": ("CONF:INVERT SPEED", SPEED_SIGNS)}

NOT_POWERED = ("the torque sensor takes no data on {port}: is it powered? (12 ... 32 V DC on the M12 8-pole connector - "
               "the USB does not power it)")


class SensorError(RuntimeError):
    pass


def list_sensor_ports() -> List[Tuple[str, str]]:
    """(device, description) of the serial ports of Magtrol sensors (USB vendor id 0x2BCF)."""
    from serial.tools import list_ports
    return [(p.device, f"{p.device}  -  Magtrol TS (serial {p.serial_number or '?'})")
            for p in sorted(list_ports.comports()) if p.vid == MAGTROL_VID]


def parse_idn(idn: str) -> Dict[str, str]:
    """'Magtrol,TS105,F-0141,B0,C0' -> maker, model, serial, stator, rotor"""
    parts = [s.strip() for s in idn.split(",")]
    parts += [""] * (5 - len(parts))
    return dict(zip(("maker", "model", "serial", "stator", "rotor"), parts[:5]))


def power_w(torque_nm: float, speed_rpm: float) -> float:
    return torque_nm * speed_rpm * math.pi / 30.0


class TorqueSensor:
    """One TS sensor on a COM port.  Opening asks *IDN?, the encoder output format and the settings, sets the MEAS:CONF
    list (torque, speed, position) and starts the reader thread."""

    def __init__(self, port: str, baud: int = TS_BAUD, period_s: float = 0.01, timeout_s: float = 0.3):
        import serial
        self.port = port
        self.baud = int(baud)
        self.period_s = period_s
        self.lock = threading.Lock()
        self.ser = serial.Serial(port, self.baud, timeout=timeout_s, write_timeout=0.5)
        self._last: Optional[Dict[str, float]] = None
        self.error = ""
        self.count = 0                        # measurements read
        self.bite_until = 0.0                 # time.time() until which the B.I.T.E. runs (the values are no torque)
        self._stop = threading.Event()
        self._thread = None
        try:
            self.idn = self.query("*IDN?")
            self.info = parse_idn(self.idn)
            if self.info["maker"].lower() != "magtrol":
                raise SensorError(f"{port}: not a Magtrol sensor (*IDN? '{self.idn}')")
            self.model = self.info["model"]
            self.serial_no = self.info["serial"]
            self.rated_nm = RATED_NM.get(self.model)
            self.cal_date = self._try("FUNC:DATE ?")
            self.quadout = int(float(self._try("CONF:QUADOUT ?") or 0))
            self.settings = self.read_settings()
            self.command(f"CONF:MEAS {MEAS_LIST}")
        except Exception:
            self.ser.close()
            raise
        self._thread = threading.Thread(target=self._reader, name=f"TS {port}", daemon=True)
        self._thread.start()

    # ---------------------------------------------------------------- port
    def _xfer(self, cmd: str) -> str:
        """one command and its reply line (caller holds the lock)"""
        import serial
        self.ser.reset_input_buffer()          # a late reply of an earlier command must not be taken for this one
        try:
            self.ser.write((cmd + "\r\n").encode("ascii"))
        except serial.SerialTimeoutException:
            self.ser.reset_output_buffer()
            raise SensorError(NOT_POWERED.format(port=self.port)) from None
        line = self.ser.read_until(b"\n")
        if not line.endswith(b"\n"):
            raise SensorError(f"no reply to '{cmd}'" + (f" (got {line!r})" if line else
                                                         " - " + NOT_POWERED.format(port=self.port)))
        r = line.decode("ascii", "replace").strip()
        if r.startswith("ERR"):
            raise SensorError(f"'{cmd}': {r}")
        return r

    def query(self, cmd: str) -> str:
        with self.lock:
            return self._xfer(cmd)

    def _try(self, cmd: str) -> str:
        try:
            return self.query(cmd)
        except SensorError:
            return ""

    def command(self, cmd: str) -> str:
        """a CONF / FUNC command that answers OK (CONF:MEAS: CONFIGURED); the port rests 50 ms afterwards"""
        with self.lock:
            r = self._xfer(cmd)
            time.sleep(CONF_DELAY_S)
        if r not in ("OK", "CONFIGURED"):
            raise SensorError(f"'{cmd}': unexpected reply '{r}'")
        return r

    # ---------------------------------------------------------------- measurement
    def measure(self) -> Dict[str, float]:
        """torque [Nm], speed [rpm], encoder angle [deg] right now (MEAS:CONF)"""
        r = self.query("MEAS:CONF")
        try:
            tq, n, pos = (float(x) for x in r.split(","))
        except ValueError:
            raise SensorError(f"MEAS:CONF: unexpected reply '{r}'") from None
        if self.quadout == 1:
            pos *= 360.0 / 65536.0
        return {"t": time.time(), "torque": tq, "speed": n, "angle": pos}

    def _reader(self):
        while not self._stop.is_set():
            try:
                d = self.measure()
                self._last = d
                self.count += 1
                self.error = ""
                wait = self.period_s
            except Exception as e:  # noqa: BLE001 - power lost, unplugged: keep trying, the GUI shows the error
                self.error = str(e)
                wait = 0.5
            self._stop.wait(wait)

    def latest(self, max_age_s: float = 0.5) -> Optional[Dict[str, float]]:
        """the newest measurement, None if there is none younger than max_age_s"""
        d = self._last
        if d is None or time.time() - d["t"] > max_age_s:
            return None
        d = dict(d)
        d["power"] = power_w(d["torque"], d["speed"])
        d["bite"] = time.time() < self.bite_until
        return d

    # ---------------------------------------------------------------- settings / functions
    def read_settings(self) -> Dict[str, Optional[int]]:
        out = {}
        for key, (cmd, _) in SETTINGS.items():
            r = self._try(f"{cmd} ?")
            try:
                out[key] = int(float(r))
            except ValueError:
                out[key] = None
        return out

    def set(self, key: str, value: int) -> None:
        cmd, choices = SETTINGS[key]
        if value not in choices:
            raise ValueError(f"{key}: {value} not in {sorted(choices)}")
        self.command(f"{cmd} {int(value)}")
        self.settings[key] = int(value)

    def tare(self, what: str = "SET") -> None:
        """SET: present torque = 0 (RAM, lost at power off), SAVE: the tare into the NVM, RESET: calibrated zero"""
        if what not in ("SET", "SAVE", "RESET"):
            raise ValueError(what)
        self.command(f"FUNC:TARE {what}")

    def bite(self) -> None:
        self.command("FUNC:BITE")
        self.bite_until = time.time() + BITE_S

    def encoder_zero(self, at_index: bool = False) -> None:
        self.command(f"FUNC:QUADRESET {'INDEX' if at_index else 'ZERO'}")

    def describe(self) -> str:
        rated = f"{self.rated_nm:g} Nm rated" if self.rated_nm else "rated torque unknown"
        rotor = "  (no communication with the rotor!)" if self.info.get("rotor", "").startswith("--") else ""
        return (f"Magtrol {self.model}, serial {self.serial_no}, {rated}, firmware stator {self.info['stator']} / rotor "
                f"{self.info['rotor']}{rotor}, calibrated {self.cal_date or '?'}, "
                + ("simulator" if self.port == SIM_PORT else f"{self.port} @ {self.baud}"))

    def close(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(1.0)
        try:
            self.ser.close()
        except Exception:  # noqa: BLE001
            pass


class SimTorqueSensor(TorqueSensor):
    """Offline stand-in (GUI --sim): the shaft torque / speed come from source() (the simulated dyno), plus noise."""

    def __init__(self, source: Callable[[], Tuple[float, float]], model: str = "TS105"):
        self.port = SIM_PORT
        self.baud = TS_BAUD
        self.source = source
        self.lock = threading.Lock()
        self.error = ""
        self.count = 0
        self.bite_until = 0.0
        self.bite_t0 = 0.0
        self.idn = f"Magtrol,{model},SIM-0000,SIM,SIM"
        self.info = parse_idn(self.idn)
        self.model, self.serial_no, self.rated_nm = model, "SIM-0000", RATED_NM.get(model)
        self.cal_date, self.quadout = "2026-01-01", 0
        self.settings = {"filter": 5, "speed": 0, "gatetime": 3, "speed_sign": 0}
        self.offset = 0.0005                  # zero offset, removed by the tare
        self.tare_nm = 0.0
        self.angle = 0.0
        self.t_prev = time.time()
        self._thread = None
        self._stop = threading.Event()

    def latest(self, max_age_s: float = 0.5) -> Optional[Dict[str, float]]:
        now = time.time()
        tq, n = self.source()
        self.angle = (self.angle + n * 6.0 * (now - self.t_prev)) % 360.0
        self.t_prev = now
        tq += self.offset - self.tare_nm + random.gauss(0.0, 0.0002)
        if now < self.bite_until:
            tq = 0.0 if now - self.bite_t0 < 5.5 else tq + BITE_LEVEL * (self.rated_nm or 1.0)
        if self.settings["speed_sign"] == 0:
            n = abs(n)
        elif self.settings["speed_sign"] == 2:
            n = -n
        self.count += 1
        return {"t": now, "torque": tq, "speed": n, "angle": self.angle, "power": power_w(tq, n),
                "bite": now < self.bite_until}

    def measure(self) -> Dict[str, float]:
        return self.latest()

    def set(self, key: str, value: int) -> None:
        if value not in SETTINGS[key][1]:
            raise ValueError(f"{key}: {value}")
        self.settings[key] = int(value)

    def tare(self, what: str = "SET") -> None:
        if what == "SET":
            self.tare_nm = self.tare_nm + self.latest()["torque"]
        elif what == "RESET":
            self.tare_nm = 0.0

    def bite(self) -> None:
        self.bite_t0 = time.time()
        self.bite_until = self.bite_t0 + BITE_S

    def encoder_zero(self, at_index: bool = False) -> None:
        self.angle = 0.0

    def close(self) -> None:
        pass
