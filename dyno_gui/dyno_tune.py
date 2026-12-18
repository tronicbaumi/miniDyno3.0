"""dyno_tune.py -- hardware-in-the-loop auto tuning of the d / q current PIs and the speed PI.

Every trial writes kp / ki to the target RAM, applies a reference step, records reference and feedback with the
X2Cscope on-target scope and scores the response.  A pattern search around the present gains keeps what scores better.
The gains of the target are restored at the end; the caller decides whether to write the tuned ones.

The excitation goes through the firmware's dyno engine (constant profile), so its heartbeat watchdog stays active.
The d-axis test needs dyno.idTestA (added to the firmware for this).
"""
from __future__ import annotations

import math
import random
import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

KT_NM_PER_A = 0.0696
POLE_PAIRS = 5.0
RAD_EL_PER_RPM = POLE_PAIRS * 2.0 * math.pi / 60.0
ISR_PERIOD_S = 50e-6            # X2Cscope_Update() is called by the 20 kHz control interrupt


@dataclass(frozen=True)
class Loop:
    key: str
    label: str
    pi: str                     # MCF_PI structure
    ref: str                    # recorded reference (also the scope trigger)
    meas: str                   # recorded feedback
    unit: str
    step: float                 # default step: A or rpm
    step_max: float
    prescaler: int
    analyse_s: float            # evaluated time after the step
    overshoot: float            # allowed overshoot (fraction)
    defines: Tuple[str, str]    # names in mcf_config_m1.h

    @property
    def raw_per_unit(self) -> float:
        return RAD_EL_PER_RPM if self.key == "speed" else 1.0


LOOPS: Dict[str, Loop] = {
    "id": Loop("id", "d-axis current", "ctl.piD", "dyno.idTestA", "meas.idq.d", "A", 1.0, 1.5, 1, 0.005, 0.05,
               ("MCF_KP_ID", "MCF_KI_ID")),
    "iq": Loop("iq", "q-axis current", "ctl.piQ", "ctl.idqRef.q", "meas.idq.q", "A", 1.0, 1.5, 1, 0.005, 0.05,
               ("MCF_KP_IQ", "MCF_KI_IQ")),
    "speed": Loop("speed", "speed", "ctl.piW", "ctl.omegaCmd", "qei.omega", "rpm", 200.0, 500.0, 20, 0.5, 0.10,
                  ("MCF_KP_W", "MCF_KI_W")),
}
SPEED_BASE_RPM = 600.0


class Aborted(Exception):
    pass


# --------------------------------------------------------------------------------------------------
# evaluation and search
# --------------------------------------------------------------------------------------------------
@dataclass
class Response:
    t: List[float]
    ref: List[float]            # in A or rpm
    meas: List[float]
    cost: float
    overshoot: float
    rise_ms: float
    error: float                # steady state error, fraction of the step
    noise: float

    @property
    def usable(self) -> bool:
        return self.overshoot <= 0.4 and self.noise <= 0.2 and abs(self.error) <= 0.3

    def text(self) -> str:
        rise = f"{self.rise_ms:.2f} ms" if math.isfinite(self.rise_ms) else "not reached"
        return f"overshoot {100 * self.overshoot:.1f} %, rise {rise}, error {100 * self.error:+.1f} %"


def analyse(loop: Loop, ref: List[float], meas: List[float], dt: float) -> Response:
    """ref / meas: one record around the step, in raw target units."""
    r0 = sum(ref[:3]) / 3.0
    r1 = max(ref)
    if len(ref) < 20 or r1 - r0 <= 1e-6:
        raise RuntimeError("no reference step in the record")
    i0 = next(i for i, r in enumerate(ref) if r - r0 > 0.05 * (r1 - r0))
    n = int(round(loop.analyse_s / dt))
    r, y = ref[i0:i0 + n], meas[i0:i0 + n]
    if len(y) < 0.8 * n:
        raise RuntimeError("record too short after the step (trigger position)")
    final = sorted(r)[len(r) // 2]
    span = final - r0
    pre = meas[max(0, i0 - 10):i0] or [meas[0]]
    y0 = sum(pre) / len(pre)
    base = y0 if abs(y0 - r0) < 0.2 * span else r0
    rn = [(v - base) / (final - base) for v in r]
    yn = [(v - base) / (final - base) for v in y]
    tail = yn[int(0.8 * len(yn)):]
    mean = sum(tail) / len(tail)
    noise = math.sqrt(sum((v - mean) ** 2 for v in tail) / len(tail))
    peak = max(sum(yn[i:i + 3]) / len(yn[i:i + 3]) for i in range(len(yn)))
    overshoot = max(0.0, peak - 1.0)
    t90 = next((i for i, v in enumerate(yn) if v >= 0.9), None)
    iae = sum(abs(a - b) for a, b in zip(rn, yn)) / len(yn)
    cost = iae + 2.0 * max(0.0, overshoot - loop.overshoot) + abs(mean - 1.0) + 0.5 * noise
    k = loop.raw_per_unit
    first = max(0, i0 - 10)
    last = i0 + len(y)
    return Response([(i - i0) * dt for i in range(first, last)], [v / k for v in ref[first:last]],
                    [v / k for v in meas[first:last]], cost, overshoot,
                    t90 * dt * 1000.0 if t90 is not None else float("inf"), mean - 1.0, noise)


def pattern_search(evaluate: Callable[[float, float], Response], kp0: float, ki0: float, max_trials: int,
                   lo: float = 0.25, hi: float = 3.0):
    """Coordinate search on the scale factors of kp / ki.  Returns (kp, ki, response, baseline response)."""
    base = evaluate(kp0, ki0)
    best, at, step, trials = base, (1.0, 1.0), 1.4, 1
    tried = {at}
    while trials < max_trials and step > 1.05:
        improved = False
        for dim, factor in ((0, step), (0, 1 / step), (1, step), (1, 1 / step)):
            c = list(at)
            c[dim] = min(hi, max(lo, c[dim] * factor))
            c = (round(c[0], 4), round(c[1], 4))
            if c in tried or trials >= max_trials:
                continue
            tried.add(c)
            trials += 1
            r = evaluate(kp0 * c[0], ki0 * c[1])
            # from an unusable start (too much overshoot) any step that lowers the overshoot counts as progress
            acceptable = r.usable or (not best.usable and r.overshoot <= best.overshoot)
            if acceptable and r.cost < 0.98 * best.cost:
                best, at, improved = r, c, True
                break
        if not improved:
            step = math.sqrt(step)
    return kp0 * at[0], ki0 * at[1], best, base


@dataclass
class Result:
    loop: Loop
    kp0: float
    ki0: float
    kp: float
    ki: float
    before: Response
    after: Response


def tune(backend, keys: List[str], steps: Dict[str, float], max_trials: int = 20,
         log: Callable[[str], None] = lambda s: None,
         result: Callable[[Result], None] = lambda r: None) -> List[Result]:
    """Tune the loops in the given order; later loops run with the already tuned gains of the earlier ones.
    The motor is stopped and the original gains are restored in every case."""
    original: Dict[str, Tuple[float, float]] = {}
    out: List[Result] = []
    try:
        for key in keys:
            loop = LOOPS[key]
            step = min(abs(steps.get(key, loop.step)), loop.step_max)
            log(f"{loop.label}: starting the motor, step {step:g} {loop.unit}")
            backend.start(loop)
            kp0, ki0 = original[key] = backend.read_gains(loop)
            if not (kp0 > 0 and ki0 > 0):
                raise RuntimeError(f"{loop.label}: present gains must be positive (kp={kp0}, ki={ki0})")
            keep = [kp0, ki0, float("inf")]

            def evaluate(kp, ki):
                backend.write_gains(loop, kp, ki)
                try:
                    rs = [analyse(loop, *backend.capture(loop, step)) for _ in range(2)]
                finally:
                    backend.write_gains(loop, keep[0], keep[1])         # never stay on untested gains
                r = rs[0] if rs[0].cost >= rs[1].cost else rs[1]        # the worse of two records counts
                if r.usable and r.cost < keep[2]:
                    keep[:] = kp, ki, r.cost
                log(f"{loop.label}: kp={kp:.5g} ki={ki:.5g}  {r.text()}  cost {r.cost:.4f}")
                return r

            kp, ki, after, before = pattern_search(evaluate, kp0, ki0, max_trials)
            backend.write_gains(loop, kp, ki)
            backend.stop()
            out.append(Result(loop, kp0, ki0, kp, ki, before, after))
            result(out[-1])
    finally:
        try:
            backend.stop()
        finally:
            for key, gains in original.items():
                backend.write_gains(LOOPS[key], *gains)
    return out


# --------------------------------------------------------------------------------------------------
# backend: real target
# --------------------------------------------------------------------------------------------------
class HilBackend:
    """Runs the trials on the target of a connected DynoLink.  Nothing else may use the link meanwhile."""
    HB_TIMEOUT_MS = 3000        # reading a scope record takes up to about 1 s
    STATE_STOPPED, STATE_RUNNING, STATE_FAULT = 1, 3, 5

    def __init__(self, link, cancelled: Callable[[], bool] = lambda: False):
        self.link = link
        self.cancelled = cancelled
        self._started = False

    def check(self, keys: List[str]) -> None:
        """Raise before anything is written if the target cannot be tuned."""
        for key in keys:
            loop = LOOPS[key]
            for name in (loop.pi + ".kp", loop.pi + ".ki", loop.ref, loop.meas):
                try:
                    self.link.var(name)
                except KeyError:
                    if name == "dyno.idTestA":
                        raise RuntimeError("this firmware has no d-axis test input (dyno.idTestA): build and flash the "
                                           "current firmware, or deselect the d-axis loop") from None
                    raise
        if int(self.link.read("sys.state")) != self.STATE_STOPPED or int(self.link.read("sys.faults")):
            raise RuntimeError("the drive must be STOPPED and without faults")

    def read_gains(self, loop: Loop) -> Tuple[float, float]:
        return float(self.link.read(loop.pi + ".kp")), float(self.link.read(loop.pi + ".ki"))

    def write_gains(self, loop: Loop, kp: float, ki: float) -> None:
        self.link.write(loop.pi + ".kp", kp)
        self.link.write(loop.pi + ".ki", ki)

    def _beat(self) -> None:
        self.link.write("dyno.hb", self.link._next_hb())

    def _wait(self, seconds: float) -> None:
        end = time.time() + seconds
        while True:
            if self.cancelled():
                raise Aborted()
            self._beat()
            left = end - time.time()
            if left <= 0:
                return
            time.sleep(min(0.1, left))

    def _check_running(self) -> None:
        state, fault = int(self.link.read("sys.state")), int(self.link.read("dyno.fault"))
        if state != self.STATE_RUNNING or fault:
            raise RuntimeError(f"drive left RUNNING (state {state}, sys.faults 0x{int(self.link.read('sys.faults')):04X}, "
                               f"dyno.fault {fault})")

    def start(self, loop: Loop) -> None:
        self.stop()
        w = self.link.write
        t_end = time.time() + 10
        while int(self.link.read("sys.state")) != self.STATE_STOPPED:    # coasting down after the previous loop
            if time.time() > t_end:
                raise RuntimeError("drive does not reach STOPPED")
            self._wait(0.2)
        speed = loop.key == "speed"
        self._started = True
        w("cmd.remote", 1)
        w("cmd.torqueSlewNmps", 0.0)
        w("cmd.torqueLimitNm", 0.2 if speed else 0.17)
        w("dyno.profile", 1)                                            # constant reference
        w("dyno.target", 0 if speed else 1)
        w("dyno.level", SPEED_BASE_RPM if speed else 0.0)
        w("dyno.speedLimitRpm", 2000.0 if speed else 1500.0)
        w("dyno.activeRpm", 0.0)                                        # no activation gate: the free shaft is driven
        w("dyno.activeRampS", 0.0)                                      # steps, not ramps
        w("cmd.speedRampRpmps", 0.0)                                    # no speed ramp left from motor operation
        w("dyno.fault", 0)
        self._beat()
        w("dyno.hbTimeoutMs", self.HB_TIMEOUT_MS)
        w("dyno.enable", 1)
        w("cmd.runRemote", 1)
        w("dyno.run", 1)
        t_end = time.time() + 10                                        # the first start aligns the rotor
        while int(self.link.read("sys.state")) != self.STATE_RUNNING:
            if int(self.link.read("sys.state")) == self.STATE_FAULT or time.time() > t_end:
                self._check_running()
            self._wait(0.1)
        self._wait(1.5 if speed else 0.5)

    def capture(self, loop: Loop, step: float):
        from pyx2cscope.x2cscope import TriggerConfig
        x = self.link.x2c
        ref, meas = self.link.var(loop.ref), self.link.var(loop.meas)
        if loop.key == "speed":
            var, idle, active = "dyno.level", SPEED_BASE_RPM, SPEED_BASE_RPM + step
            level = (SPEED_BASE_RPM + 0.5 * step) * RAD_EL_PER_RPM
        elif loop.key == "iq":
            var, idle, active, level = "dyno.level", 0.0, step * KT_NM_PER_A, 0.5 * step
        else:
            var, idle, active, level = "dyno.idTestA", 0.0, step, 0.5 * step
        if loop.key == "iq":                                            # let the rotor coast down
            t_end = time.time() + 6
            while abs(self.link.read("dyno.speedRpm")) > 150 and time.time() < t_end:
                self._wait(0.2)
        else:
            self._wait(1.0 if loop.key == "speed" else 0.05)
        self._check_running()
        x.clear_all_scope_channel()
        x.add_scope_channel(ref)
        x.add_scope_channel(meas)
        x.set_sample_time(loop.prescaler)
        x.set_scope_trigger(TriggerConfig(variable=ref, trigger_level=level, trigger_mode=1, trigger_delay=20,
                                          trigger_edge=1))
        self._beat()
        x.request_scope_data()
        try:
            self.link.write(var, active)
            self._wait(loop.analyse_s + (0.15 if loop.key == "speed" else 0.02))
        finally:
            self.link.write(var, idle)
        t_end = time.time() + 3
        while not x.is_scope_data_ready():
            if time.time() > t_end:
                raise RuntimeError("the scope did not trigger")
            self._wait(0.05)
        self._beat()
        data = x.get_scope_channel_data()
        self._beat()
        self._check_running()
        values = list(data.values())
        return values[0], values[1], ISR_PERIOD_S * loop.prescaler

    def stop(self) -> None:
        if not self._started:
            return
        for name in ("dyno.idTestA", "dyno.level"):
            try:
                self.link.write(name, 0.0)
            except Exception:  # noqa: BLE001 - old firmware has no idTestA; the stop below counts
                pass
        self.link.stop()


# --------------------------------------------------------------------------------------------------
# backend: simulated motor (--sim), to try the feature without hardware
# --------------------------------------------------------------------------------------------------
class SimBackend:
    R, L, J = 0.241, 96e-6, 7e-5

    def __init__(self, cancelled: Callable[[], bool] = lambda: False, seed: int = 1):
        self.cancelled = cancelled
        self.rnd = random.Random(seed)
        self.gains = {"id": (0.2535, 633.7), "iq": (0.2535, 633.7), "speed": (0.0141, 0.235)}

    def check(self, keys):
        pass

    def start(self, loop):
        pass

    def stop(self):
        pass

    def read_gains(self, loop):
        return self.gains[loop.key]

    def write_gains(self, loop, kp, ki):
        self.gains[loop.key] = (kp, ki)

    def capture(self, loop: Loop, step: float):
        if self.cancelled():
            raise Aborted()
        kp, ki = self.gains[loop.key]
        ts = ISR_PERIOD_S
        ref, meas = [], []
        if loop.key != "speed":
            i = integ = v = 0.0
            for k in range(300):
                r = step if k >= 20 else 0.0
                y = i + self.rnd.gauss(0.0, 0.005)
                i += ts / self.L * (v - self.R * i)         # v was computed one period earlier
                integ += ki * ts * (r - y)
                v = max(-13.0, min(13.0, kp * (r - y) + integ))
                ref.append(r)
                meas.append(y)
            return ref, meas, ts
        base = SPEED_BASE_RPM * RAD_EL_PER_RPM
        target = base + step * RAD_EL_PER_RPM
        w, cmd, fb, acc, integ, iq, iq_ref = base, base, base, 0.0, 0.0, 0.0, 0.0
        for k in range(612 * loop.prescaler):
            if k % 20 == 0:                                 # 1 kHz speed loop
                goal = target if k >= 20 * loop.prescaler else base
                cmd += max(-10.0, min(10.0, goal - cmd))
                integ = max(-2.9, min(2.9, integ + ki * 1e-3 * (cmd - fb)))
                iq_ref = max(-2.9, min(2.9, kp * (cmd - fb) + integ))
            iq += 0.12 * (iq_ref - iq)
            w += ts * POLE_PAIRS * KT_NM_PER_A * iq / self.J
            acc += w
            if k % 100 == 99:                               # encoder speed: 5 ms window and low-pass
                fb += 0.4 * (acc / 100.0 - fb)
                acc = 0.0
            if k % loop.prescaler == 0:
                ref.append(cmd)
                meas.append(fb + self.rnd.gauss(0.0, 0.3))
        return ref, meas, ts * loop.prescaler


def config_lines(r: Result) -> str:
    return f"#define {r.loop.defines[0]:<22}{r.kp:.5g}f\n#define {r.loop.defines[1]:<22}{r.ki:.5g}f"
