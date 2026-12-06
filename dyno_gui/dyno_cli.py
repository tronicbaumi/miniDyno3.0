#!/usr/bin/env python
"""dyno_cli.py -- command line interface of the miniDyno (same engine as dyno_gui.py).

Examples
  python dyno_cli.py --port COM5 --elf ../dyno_hurst300.X/out/dyno_hurst300/dyno_hurst300.elf status
  python dyno_cli.py --sim run --profile trap --mode torque --low 0 --high 0.1 --rise 2 --hold-high 3 --fall 2 --hold-low 3 --repeat 3 --log t.csv
  python dyno_cli.py --port COM5 --elf x.elf run --profile fan --fan-k 0.01 --duration 60
  python dyno_cli.py --port COM5 --elf x.elf run --profile-file my_profile.json
  python dyno_cli.py --port COM5 --elf x.elf stop

Exit code: 0 finished / stopped by user, 1 error, 2 drive or dyno fault.
Torque sign: machine torque, + accelerates in the positive direction.  Loads (fan, constload, angle) always oppose the rotation.
DUT torque / power in the output = minus the dyno machine's.
"""
import argparse
import json
import sys
import time

from dyno_core import PROFILE_IDS, CsvLog, Profile, open_link


def _floats(s: str, n: int):
    v = [float(x) for x in s.split(",")]
    if len(v) > n:
        raise argparse.ArgumentTypeError(f"at most {n} values")
    return v + [0.0] * (n - len(v))


def add_connection_args(ap: argparse.ArgumentParser) -> None:
    g = ap.add_argument_group("connection")
    g.add_argument("--port", help="serial port of X2Cscope (UART1), e.g. COM5")
    g.add_argument("--elf", help="ELF file of the firmware (symbols)")
    g.add_argument("--baud", type=int, default=115200, help="baud rate (default 115200: check uart1.c / bootloader)")
    g.add_argument("--motor", type=int, default=0, help="motor index (mcf.motor[k])")
    g.add_argument("--sim", action="store_true", help="no hardware: built-in simulator")


def add_profile_args(ap: argparse.ArgumentParser) -> None:
    g = ap.add_argument_group("profile (or --profile-file; command line values override the file)")
    g.add_argument("--profile-file", help="JSON profile (as written by --save-profile or the GUI)")
    g.add_argument("--save-profile", help="write the resulting profile to this JSON file")
    g.add_argument("--profile", dest="kind", choices=[k for k in PROFILE_IDS if k != "idle"], help="profile kind")
    g.add_argument("--mode", choices=("speed", "torque"), help="const / trap: speed [rpm] or machine torque [Nm] reference")
    g.add_argument("--level", type=float, help="const reference / constant load")
    g.add_argument("--low", type=float)
    g.add_argument("--high", type=float)
    g.add_argument("--delay", type=float, dest="t_delay", help="trap: s at 'low' before the first ramp")
    g.add_argument("--rise", type=float, dest="t_rise", help="trap: rising ramp time [s]")
    g.add_argument("--hold-high", type=float, dest="t_high", help="trap: time at 'high' [s]")
    g.add_argument("--fall", type=float, dest="t_fall", help="trap: falling ramp time [s]")
    g.add_argument("--hold-low", type=float, dest="t_low", help="trap: time at 'low' [s]")
    g.add_argument("--repeat", type=int, help="trap: number of cycles, 0 = forever")
    g.add_argument("--t0", type=float, help="fan / angle: constant load part [Nm]")
    g.add_argument("--fan-k", type=float, dest="fan_k", help="fan: load at 1000 rpm [Nm]")
    g.add_argument("--amp", type=lambda s: _floats(s, 3), help="angle: harmonic amplitudes a1,a2,a3 [Nm]")
    g.add_argument("--phase", type=lambda s: _floats(s, 3), dest="ph", help="angle: phases p1,p2,p3 [rad]")
    g.add_argument("--angle-offset", type=float, dest="angle_offset_deg", help="angle: offset [deg]")
    g.add_argument("--blend-rpm", type=float, dest="blend_rpm", help="load models: sign of the speed fades in over +-this [rpm]")
    g.add_argument("--load-max", type=float, dest="load_max_nm", help="load models: |load| limit [Nm]")
    g.add_argument("--torque-limit", type=float, dest="torque_limit_nm", help="torque limit, both modes [Nm]")
    g.add_argument("--torque-slew", type=float, dest="torque_slew_nmps", help="torque reference slew [Nm/s], 0 = none")
    g.add_argument("--speed-limit", type=float, dest="speed_limit_rpm", help="torque mode: torque fades out above this speed [rpm]")


def build_profile(a: argparse.Namespace) -> Profile:
    p = Profile.load(a.profile_file) if a.profile_file else Profile()
    for k in ("kind", "mode", "level", "low", "high", "t_delay", "t_rise", "t_high", "t_fall", "t_low", "repeat",
              "t0", "fan_k", "amp", "ph", "angle_offset_deg", "blend_rpm", "load_max_nm", "torque_limit_nm",
              "torque_slew_nmps", "speed_limit_rpm"):
        v = getattr(a, k, None)
        if v is not None:
            setattr(p, k, v)
    p.validate()
    if a.save_profile:
        p.save(a.save_profile)
    return p


def fmt_line(d: dict, p: Profile) -> str:
    return (f"t={d['t']:7.2f}s  ref={d['dyno.refOut']:9.3f}  speed={d['dyno.speedRpm']:8.1f}rpm  "
            f"dutT={d['dut_torque']:8.4f}Nm  dutP={d['dut_power']:8.2f}W  elec={d['dyno.elecPowerW']:8.2f}W  "
            f"Q{int(d.get('dyno.quadrant', 0))}  {d.get('state_name', '?')}")


def cmd_run(a, link) -> int:
    p = build_profile(a)
    log = CsvLog(a.log) if a.log else None
    rc = 0
    try:
        link.apply(p)
        link.start()
        t0 = time.time()
        period = 1.0 / a.rate
        next_print = 0.0
        while True:
            t_loop = time.time()
            d = link.sample()
            if log:
                log.add(d)
            if not a.quiet and (d["t"] >= next_print):
                print(json.dumps({k: d[k] for k in ("t", "dyno.refOut", "dyno.speedRpm", "dut_torque", "dut_power",
                                                    "dyno.elecPowerW")}) if a.json else fmt_line(d, p), flush=True)
                next_print = d["t"] + 1.0 / a.print_rate
            if link.faulted(d):
                print(f"FAULT: state={d.get('state_name')} sys.faults=0x{int(d.get('sys.faults', 0)):04X} "
                      f"dyno.fault={int(d.get('dyno.fault', 0))}", file=sys.stderr)
                rc = 2
                break
            if a.duration and (time.time() - t0) >= a.duration:
                break
            if p.kind == "trap" and p.repeat and link.done(d):
                break
            time.sleep(max(0.0, period - (time.time() - t_loop)))
    except KeyboardInterrupt:
        print("stopped by user", file=sys.stderr)
    finally:
        link.stop()
        if log:
            log.close()
    return rc


def cmd_status(a, link) -> int:
    d = link.sample()
    for _ in range(5):                      # fill the slow values too
        d = link.sample()
    print(json.dumps({k: v for k, v in d.items()}, indent=2))
    return 2 if link.faulted(d) else 0


def cmd_stop(a, link) -> int:
    link.stop()
    print("stopped (profile off, motor coasts)")
    return 0


def cmd_clear(a, link) -> int:
    link.clear_fault()
    print("fault clear requested")
    return 0


def cmd_vars(a, link) -> int:
    for n in sorted(v for v in link.x2c.list_variables() if ".dyno." in v or v.endswith(".cmd.mode")):
        print(n)
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="miniDyno command line", formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__)
    add_connection_args(ap)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="apply a profile, start, print live values, stop at the end")
    add_profile_args(r)
    r.add_argument("--duration", type=float, default=0.0, help="stop after this many seconds (0 = until the profile is done / Ctrl-C)")
    r.add_argument("--rate", type=float, default=20.0, help="polling rate [Hz]")
    r.add_argument("--print-rate", type=float, default=2.0, help="console lines per second")
    r.add_argument("--log", help="CSV file")
    r.add_argument("--json", action="store_true", help="one JSON object per line instead of text")
    r.add_argument("--quiet", action="store_true", help="no live output")
    r.set_defaults(fn=cmd_run)
    s = sub.add_parser("status", help="print all monitor values once")
    s.set_defaults(fn=cmd_status)
    s = sub.add_parser("stop", help="profile off, motor coasts")
    s.set_defaults(fn=cmd_stop)
    s = sub.add_parser("clear-fault", help="acknowledge a fault")
    s.set_defaults(fn=cmd_clear)
    s = sub.add_parser("vars", help="list the dyno variables found in the ELF")
    s.set_defaults(fn=cmd_vars)
    a = ap.parse_args(argv)
    try:
        link = open_link(a.port, a.elf, a.baud, a.motor, a.sim)
    except Exception as e:  # noqa: BLE001
        print(f"connection failed: {e}", file=sys.stderr)
        return 1
    try:
        return a.fn(a, link)
    except (ValueError, KeyError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
