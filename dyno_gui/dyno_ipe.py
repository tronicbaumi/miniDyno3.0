"""dyno_ipe.py -- first installation / recovery of the dsPIC33AK512MC510: the MDFU boot loader (bootloader.X) programmed
with a programmer through MPLAB X IPE's command line tool ipecmd (PKoB4 on the MCLV-48V-300W board, or PICkit / ICD / Snap).

Normally the boot loader is programmed once; the dyno firmware is then loaded over the X2Cscope UART (dyno_boot.py,
File > Firmware update).  This is for a new / erased chip, or one whose boot loader is gone.

  * boot loader + dyno firmware (default): one unified hex = boot loader hex (0x800000 ... 0x805FFF + configuration
    words) + the update image dyno_hurst300.bin at 0x806000 (the same bytes the boot loader would write), so the board
    starts the dyno firmware right away
  * boot loader only: the board stays in the boot loader (LED1, no valid application) - then File > Firmware update

The chip is erased first (-E).  Do NOT program the application hex (dyno_hurst300.hex) with a programmer on its own: its
reset vector at 0x800000 would replace the boot loader's.

ipecmd: -P<part> -TP<tool> [-TS<serial>] -F<hex> -E -M -OL [-OWD<dfp>] [-OWT<tool pack>]; "... Succeeded" + exit code 0.
"""
from __future__ import annotations

import glob
import os
import re
import subprocess
from typing import Callable, Dict, List, Optional, Tuple

HERE = os.path.dirname(os.path.abspath(__file__))
DEVICE = "33AK512MC510"                      # ipecmd part name (dsPIC33AK512MC510, dyno_hurst300.X)
DFP_NAME = "dsPIC33AK-MC_DFP"
DFP_DEFAULT = "1.6.272"                      # the DFP of dyno_hurst300.X / bootloader.X
# ipecmd tool name -> (label, tool pack directory)
TOOLS = {"PKOB4": ("PKoB4 (on the MCLV-48V-300W board)", "PKOB4_TP"), "PK5": ("MPLAB PICkit 5", "PICkit5_TP"),
         "PK4": ("MPLAB PICkit 4", "PICkit4_TP"), "ICD5": ("MPLAB ICD 5", "ICD5_TP"), "ICD4": ("MPLAB ICD 4", "ICD4_TP"),
         "SNAP": ("MPLAB Snap", "Snap_TP")}
TOOLPACK_DEFAULT = {"PKOB4": "2.0.1881"}     # known to program the dsPIC33AK (MC_tuner); else the newest installed
BOOT_HEX_CANDIDATES = [os.path.normpath(os.path.join(HERE, *p, "bootloader.X", "out", "bootloader", "bootloader.hex"))
                       for p in (("..",), ("..", "..", "mb_float"))]     # this repository's, else the MC tuner's
DEFAULT_BOOT_HEX = next((p for p in BOOT_HEX_CANDIDATES if os.path.isfile(p)), BOOT_HEX_CANDIDATES[0])
BOOT_ORIGIN, EXEC_ORIGIN, EXEC_END = 0x800000, 0x806000, 0x820000   # boot loader | application (mdfu_config.h)

Log = Callable[[str], None]


class IpeError(RuntimeError):
    pass


# ------------------------------------------------------------------------------------------------------------------
# MPLAB X installation
# ------------------------------------------------------------------------------------------------------------------
def _vkey(v: str) -> Tuple[int, ...]:
    return tuple(int(x) for x in re.findall(r"\d+", v))


def find_ipecmd() -> Optional[str]:
    """ipecmd.exe of the newest MPLAB X installation"""
    found = []
    for root in ("C:/Program Files/Microchip/MPLABX", "C:/Program Files (x86)/Microchip/MPLABX"):
        found += glob.glob(f"{root}/*/mplab_platform/mplab_ipe/ipecmd.exe")
    found.sort(key=lambda p: _vkey(os.path.basename(os.path.dirname(os.path.dirname(os.path.dirname(p))))))
    return os.path.normpath(found[-1]) if found else None


def pack_versions(name: str) -> List[str]:
    """installed versions of a device / tool pack (user packs ~/.mchp_packs and the MPLAB X packs), oldest first"""
    roots = [os.path.join(os.path.expanduser("~"), ".mchp_packs", "Microchip", name)]
    roots += glob.glob(f"C:/Program Files/Microchip/MPLABX/*/packs/Microchip/{name}")
    vers = {os.path.basename(d) for r in roots for d in glob.glob(os.path.join(r, "*")) if os.path.isdir(d)}
    return sorted((v for v in vers if re.fullmatch(r"\d+(\.\d+)*", v)), key=_vkey)


def default_toolpack(tool: str) -> str:
    vers = pack_versions(TOOLS[tool][1]) if tool in TOOLS else []
    pref = TOOLPACK_DEFAULT.get(tool)
    return pref if pref in vers else (vers[-1] if vers else "")


# ------------------------------------------------------------------------------------------------------------------
# hex files
# ------------------------------------------------------------------------------------------------------------------
def read_hex(path: str) -> Dict[int, int]:
    """Intel hex -> {byte address: value} (dsPIC33A hex files carry byte addresses)"""
    mem: Dict[int, int] = {}
    upper = 0
    with open(path, "r", encoding="ascii", errors="replace") as fh:
        for ln, line in enumerate(fh, 1):
            line = line.strip()
            if not line:
                continue
            try:
                if line[0] != ":":
                    raise ValueError
                raw = bytes.fromhex(line[1:])
            except ValueError:
                raise IpeError(f"{os.path.basename(path)}:{ln}: not an Intel hex record") from None
            if len(raw) < 5 or len(raw) != raw[0] + 5 or (sum(raw) & 0xFF) != 0:
                raise IpeError(f"{os.path.basename(path)}:{ln}: record length / checksum error")
            n, addr, rt, data = raw[0], (raw[1] << 8) | raw[2], raw[3], raw[4:4 + raw[0]]
            if rt == 0:
                for i, b in enumerate(data):
                    mem[upper + addr + i] = b
            elif rt == 1:
                break
            elif rt == 4:
                upper = ((data[0] << 8) | data[1]) << 16
            elif rt == 2:
                upper = ((data[0] << 8) | data[1]) << 4
    return mem


def write_hex(path: str, mem: Dict[int, int]) -> None:
    """{byte address: value} -> Intel hex (16 bytes per record, extended linear address records)"""
    lines, upper, addrs, i = [], None, sorted(mem), 0

    def rec(body: bytes) -> str:
        return ":" + (body + bytes([(-sum(body)) & 0xFF])).hex().upper()

    while i < len(addrs):
        a = addrs[i]
        run = [mem[a]]
        while (len(run) < 16 and i + len(run) < len(addrs) and addrs[i + len(run)] == a + len(run)
               and ((a + len(run)) >> 16) == (a >> 16)):
            run.append(mem[a + len(run)])
        if (a >> 16) != upper:
            upper = a >> 16
            lines.append(rec(bytes([2, 0, 0, 4, upper >> 8, upper & 0xFF])))
        lines.append(rec(bytes([len(run), (a >> 8) & 0xFF, a & 0xFF, 0]) + bytes(run)))
        i += len(run)
    lines.append(":00000001FF")
    with open(path, "w", encoding="ascii", newline="\n") as fh:
        fh.write("\n".join(lines) + "\n")


def check_boot_hex(path: str) -> str:
    """the boot loader hex: code at 0x800000 ... 0x805FFF, nothing in the application region; summary, IpeError if not"""
    if os.path.splitext(path)[1].lower() != ".hex":
        raise IpeError("not a .hex file")
    mem = read_hex(path)
    boot = [a for a in mem if BOOT_ORIGIN <= a < EXEC_ORIGIN]
    app = [a for a in mem if EXEC_ORIGIN <= a < EXEC_END]
    if app:
        raise IpeError(f"data in the application region 0x{EXEC_ORIGIN:06X} ... 0x{EXEC_END - 1:06X} (at 0x{min(app):06X}): "
                       "not the boot loader alone - is it an application or an already unified hex?")
    if BOOT_ORIGIN not in mem or not boot:
        raise IpeError(f"no code at the reset address 0x{BOOT_ORIGIN:06X}: not the boot loader (bootloader.X)")
    other = len(mem) - len(boot)
    return (f"boot loader: {len(boot)} bytes at 0x{min(boot):06X} ... 0x{max(boot):06X}"
            + (f", {other} bytes elsewhere (configuration words)" if other else ""))


def unified_hex(boot_hex: str, image: Optional[bytes], out_path: str) -> None:
    """boot loader hex (+ the application update image at 0x806000) -> one hex for the programmer"""
    check_boot_hex(boot_hex)
    mem = read_hex(boot_hex)
    if image is not None:
        if len(image) != EXEC_END - EXEC_ORIGIN:
            raise IpeError(f"application image has {len(image)} bytes, expected {EXEC_END - EXEC_ORIGIN}")
        for i, b in enumerate(image):
            mem[EXEC_ORIGIN + i] = b
    write_hex(out_path, mem)


# ------------------------------------------------------------------------------------------------------------------
# programming
# ------------------------------------------------------------------------------------------------------------------
def ipecmd_command(ipecmd: str, hex_path: str, device: str = DEVICE, tool: str = "PKOB4", serial: str = "",
                   dfp: str = DFP_DEFAULT, toolpack: str = "") -> List[str]:
    cmd = [ipecmd, f"-P{device}", f"-TP{tool}"]
    if serial:
        cmd.append(f"-TS{serial}")
    cmd += [f"-F{hex_path}", "-E", "-M", "-OL"]                 # erase, program everything (verified), release reset
    if dfp:
        cmd.append(f"-OWD{DFP_NAME},{dfp},Microchip")
    if toolpack:
        cmd.append(f"-OWT{toolpack}")
    return cmd


def run_ipecmd(cmd: List[str], cwd: str, log: Log = print, timeout_s: float = 300.0) -> Tuple[bool, str]:
    """run ipecmd, its output line by line to log; (ok, last lines).  ipecmd writes its log files into cwd."""
    log("> " + " ".join(f'"{c}"' if " " in c else c for c in cmd))
    try:
        p = subprocess.Popen(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                             encoding="utf-8", errors="replace", creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    except OSError as e:
        raise IpeError(f"ipecmd not started: {e}") from e
    out = []
    try:
        for line in p.stdout:
            line = line.rstrip()
            if line.strip():
                out.append(line)
                log(line)
        rc = p.wait(timeout=timeout_s)
    except subprocess.TimeoutExpired:
        p.kill()
        raise IpeError(f"ipecmd did not finish within {timeout_s:.0f} s") from None
    text = "\n".join(out)
    ok = rc == 0 and "succeeded" in text.lower()                 # as MC_tuner (boot_update.program_icsp)
    return ok, (text[-800:] if not ok else f"exit code {rc}")
