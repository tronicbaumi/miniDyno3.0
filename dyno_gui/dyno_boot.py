"""dyno_boot.py -- firmware update of the dyno (dyno_hurst300.X) over the X2Cscope UART: MDFU boot loader (bootloader.X).

Used by the GUI (File > Firmware update...) and the CLI (dyno_cli.py update).  Steps:

  1. check the update image <name>.bin (dyno_hurst300.X/mdfu/postBuild): size, TLV header, CRC-32Q of the header and of
     the executable - the boot loader refuses a damaged image too, this check just reports it before anything happens
  2. put the running application into the boot loader (the motor must be stopped):
       a) boot entry key MDFU_BOOT_ENTRY_KEY written straight to its FIXED address MDFU_BOOT_ENTRY_KEY_ADDRESS
          (mdfu_config.h, shared with the boot loader): the firmware (MCF_MainLoop) resets into the boot loader.  The
          address is the same in every build, so this needs no ELF file of the firmware that runs (e.g. after a rebuild)
       b) firmware without (a): mcf.sys.bootRequest = 0xB007 - only with an ELF that passed the ELF check
     A board that is already in the boot loader (LED1 on, e.g. after a failed update) is found by asking it directly.
  3. transfer the image with pymdfu (MDFU protocol, same UART and baud rate); the boot loader verifies the CRC and
     starts the new application
  4. the caller reconnects with the ELF next to the image and runs the ELF check (DynoLink.check_firmware)
"""
from __future__ import annotations

import os
import struct
import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional

# dyno_hurst300.X/mdfu/mdfu_config.h and mcf/mcf_app.h
BOOT_ENTRY_KEY = 0x5AC3F013
BOOT_ENTRY_KEY_ADDRESS = 0x4000
BOOT_REQUEST_KEY = 0xB007                    # mcf.sys.bootRequest (every build, needs its ELF)
IMAGE_LENGTH = 0x01A000                      # MDFU_CONFIG_EXECUTABLE_LENGTH: 0x806000 ... 0x81FFFF
IMAGE_HEADER_END = 0x80                      # signature (CRC) 0x806000, header 0x806004 ... 0x80607F, code from 0x806080
DEFAULT_IMAGE = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "dyno_hurst300.X",
                                              "out", "dyno_hurst300", "dyno_hurst300.bin"))
IDLE_STATES = (0, 1, 5)                      # INIT, STOPPED, FAULT: the firmware honours the request only then

Log = Callable[[str], None]


# ------------------------------------------------------------------------------------------------------------------
# update image
# ------------------------------------------------------------------------------------------------------------------
def _crc_table(poly: int = 0x814141AB) -> List[int]:
    t = []
    for i in range(256):
        c = i << 24
        for _ in range(8):
            c = ((c << 1) ^ poly) & 0xFFFFFFFF if c & 0x80000000 else (c << 1) & 0xFFFFFFFF
        t.append(c)
    return t


_CRC_TABLE = _crc_table()


def crc32q(data: bytes) -> int:
    """CRC-32Q (polynomial 0x814141AB, init 0, not reflected, no final xor) - hexmate -CK...g5p814141AB of postBuild"""
    c = 0
    for b in data:
        c = ((c << 8) & 0xFFFFFFFF) ^ _CRC_TABLE[((c >> 24) ^ b) & 0xFF]
    return c


@dataclass
class ImageInfo:
    path: str
    size: int
    version: str
    crc_header: int
    crc_code: int
    built: float                             # file time
    elf: str = ""                            # the ELF of the same build (next to the image), "" if there is none
    warnings: List[str] = field(default_factory=list)

    def summary(self) -> str:
        lines = [f"{os.path.basename(self.path)}: version {self.version}, {self.size} bytes, CRC header "
                 f"0x{self.crc_header:08X} / code 0x{self.crc_code:08X} ok",
                 f"built {time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(self.built))}",
                 f"ELF: {self.elf}" if self.elf else "no ELF next to the image (the GUI keeps its ELF after the update)"]
        return "\n".join(lines + [f"WARNING: {w}" for w in self.warnings])


def check_image(path: str) -> ImageInfo:
    """Read and check an MDFU update image; ValueError with the reason if it cannot be used."""
    if os.path.splitext(path)[1].lower() != ".bin":
        raise ValueError(f"not an update image (.bin): {os.path.basename(path)} - the .hex / .elf cannot be loaded "
                         "over the boot loader")
    with open(path, "rb") as f:
        b = f.read()
    if len(b) != IMAGE_LENGTH:
        raise ValueError(f"{len(b)} bytes, an image of dyno_hurst300.X has {IMAGE_LENGTH} (0x806000 ... 0x81FFFF)")
    word = lambda o: struct.unpack_from("<I", b, o)[0]                     # noqa: E731
    # header TLVs (mdfu/src/application_header.c): version (type 2), integrity (3), data size (1)
    if (word(4), word(8)) != (2, 4) or (word(16), word(20)) != (3, 4) or word(28) != 1:
        raise ValueError("no MDFU application header at the start (is it an update image of dyno_hurst300.X?)")
    v = word(12)
    crc_h, crc_c = crc32q(b[4:IMAGE_HEADER_END]), crc32q(b[IMAGE_HEADER_END:])
    if crc_h != word(0):
        raise ValueError(f"header CRC 0x{crc_h:08X} does not match the stored 0x{word(0):08X} (damaged image)")
    if crc_c != word(24):
        raise ValueError(f"code CRC 0x{crc_c:08X} does not match the stored 0x{word(24):08X} (damaged image)")
    info = ImageInfo(path, len(b), f"{(v >> 16) & 0xFF}.{(v >> 8) & 0xFF}.{v & 0xFF}", crc_h, crc_c,
                     os.path.getmtime(path))
    elf = os.path.splitext(path)[0] + ".elf"
    if os.path.isfile(elf):
        info.elf = elf
        if os.path.getmtime(elf) > info.built + 60:
            info.warnings.append("the ELF next to it is newer than the image: the image may be from an older build "
                                 "(a debug build writes no .bin) - build in production mode")
    return info


# ------------------------------------------------------------------------------------------------------------------
# boot loader
# ------------------------------------------------------------------------------------------------------------------
def _alive(link) -> bool:
    """the application still answers X2Cscope (a read takes up to 1 s when it does not)"""
    try:
        link.read("sys.state")
        return True
    except Exception:  # noqa: BLE001 - no reply: reset
        return False


def request_boot_loader(link, log: Log = print) -> None:
    """The running application (connected DynoLink) resets into the boot loader; the link is unusable afterwards.
    RuntimeError if the motor runs or the firmware does not follow.  Only reads go through the ELF's addresses unless
    the ELF check passed (the firmware itself refuses the request while a motor runs)."""
    try:
        bad = link.check_firmware()
    except Exception as e:  # noqa: BLE001
        bad = f"check failed: {e}"
    if not bad:
        state = int(link.read("sys.state"))
        if state not in IDLE_STATES:
            raise RuntimeError("the motor runs: stop it first (the firmware enters the boot loader only when stopped)")
    else:
        log(f"ELF does not match the running firmware ({bad}): boot entry key only")
    lnet = link.x2c.lnet
    # (a) the boot entry key at its fixed address: no ELF needed
    log(f"boot request: key 0x{BOOT_ENTRY_KEY:08X} to 0x{BOOT_ENTRY_KEY_ADDRESS:04X}")
    lnet.put_ram(BOOT_ENTRY_KEY_ADDRESS, 4, bytearray(struct.pack("<I", BOOT_ENTRY_KEY)))
    time.sleep(0.3)
    if not _alive(link):
        log("the firmware reset into the boot loader")
        return
    # (b) older firmware: the key is not polled - remove it (it would act at the next reset) and use mcf.sys.bootRequest
    lnet.put_ram(BOOT_ENTRY_KEY_ADDRESS, 4, bytearray(4))
    if bad:
        raise RuntimeError(f"the firmware did not react to the boot entry key: a motor runs, or it is an older build that "
                           f"only knows mcf.sys.bootRequest - and the ELF does not match it ({bad}). Stop the motor, or "
                           "select the ELF of the firmware that runs on the board (Settings > Connection settings)")
    log("this firmware does not poll the boot entry key: mcf.sys.bootRequest")
    v = link.x2c.get_variable("mcf.sys.bootRequest")
    if v is None:
        raise RuntimeError("mcf.sys.bootRequest is not in the ELF")
    v.set_value(BOOT_REQUEST_KEY)
    time.sleep(0.3)
    if _alive(link):
        raise RuntimeError("the firmware did not enter the boot loader (motor running?)")
    log("the firmware reset into the boot loader")


def _mdfu(port: str, baud: int, retries: int):
    from pymdfu.mdfu import Mdfu                        # imported late: the GUI starts without pymdfu
    from pymdfu.tools.tools import ToolFactory
    tool = ToolFactory.get_tool("serial", tool_args=["--port", port, "--baudrate", str(baud)])
    return Mdfu(tool, retries=retries)


def boot_loader_present(port: str, baud: int = 460800) -> Optional[str]:
    """The MDFU client information when the boot loader answers on the port, else None"""
    try:
        m = _mdfu(port, baud, retries=1)
        m.open()
        try:
            info = m.get_client_info()
        finally:
            m.close()
        return str(info).strip() or "MDFU client"
    except Exception:  # noqa: BLE001 - no boot loader (application running, other device, port busy)
        return None


def wait_boot_loader(port: str, baud: int, timeout_s: float = 5.0) -> Optional[str]:
    t_end = time.time() + timeout_s
    while True:
        info = boot_loader_present(port, baud)
        if info or time.time() > t_end:
            return info
        time.sleep(0.3)


def transfer(port: str, baud: int, image: bytes, progress: Callable[[float], None] = lambda f: None,
             retries: int = 5) -> None:
    """MDFU transfer of the image to the boot loader (it verifies the CRC and starts the application).
    progress: 0 ... 1.  RuntimeError on failure."""
    from pymdfu.mdfu import MdfuUpdateError, ProgressNotifier

    class Notifier(ProgressNotifier):
        def __init__(self):
            super().__init__()
            self.n = 0

        def update(self, increment):
            self.n += increment
            progress(min(1.0, self.n / max(1, self.total)))

        def update_total(self, new_total):
            self._total = new_total

        def finalize(self):
            progress(1.0)

        def close(self):
            pass

    try:
        _mdfu(port, baud, retries).run_upgrade(image, notifier=Notifier())
    except MdfuUpdateError as e:
        raise RuntimeError(f"update failed: {e}") from e


def update_firmware(image_path: str, port: str, baud: int = 460800, link=None, elf: str = "",
                    log: Log = print, progress: Callable[[float], None] = lambda f: None) -> ImageInfo:
    """The whole update: check, boot loader (through 'link' if given - it is closed -, else a link opened with 'elf',
    else a board already in the boot loader), transfer.  The application starts by itself afterwards."""
    info = check_image(image_path)
    log(info.summary())
    with open(image_path, "rb") as f:
        image = f.read()
    own = False
    if link is None:
        try:
            from dyno_core import DynoLink
            link = DynoLink(port, elf or info.elf, baud=baud)
            own = True
        except Exception as e:  # noqa: BLE001 - no X2Cscope answer: maybe the boot loader runs already
            log(f"no X2Cscope answer on {port} ({type(e).__name__}): is the boot loader active?")
            link = None
    if link is not None:
        try:
            request_boot_loader(link, log)
        finally:
            try:
                link.close()                                # the port is needed for the transfer
            except Exception:  # noqa: BLE001
                pass
        if own:
            time.sleep(0.2)
    client = wait_boot_loader(port, baud, timeout_s=5.0)
    if not client:
        raise RuntimeError(f"no boot loader answers on {port} - power the board (LED1 shows the boot loader) and retry")
    log(f"boot loader: {' '.join(client.split())}")
    t = time.time()
    transfer(port, baud, image, progress)
    log(f"transferred and verified in {time.time() - t:.1f} s - the new firmware starts")
    return info
