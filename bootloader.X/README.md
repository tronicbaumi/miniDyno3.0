# bootloader.X - MDFU boot loader of the miniDyno (dsPIC33AK512MC510 / MCLV-48V-300W)

Firmware update of the dyno firmware `../dyno_hurst300.X` over the X2Cscope UART, without a programmer: `dyno_gui`
*File > Firmware update*, `dyno_cli.py --port COMx update`, or `pymdfu`.

Copied from `mb_float/bootloader.X` (commit 00a44fc, 2026-12-14), the boot loader of the MC tuner firmware; MPLAB X
leftovers (`nbproject/`, `dist/`, `_build/`) were left out. It is Microchip's *dsPIC Bootloader MDFU*, example "dsPIC33A
single image CRC UART boot demo" (MDFU protocol v1.3, CRC-32Q, UART), adapted to the MCLV-48V-300W board. The demo is an
engineering release "for reference only, not for production" - read its *Production concerns* section before using this
in a product.

## Memory map

| region | address | content |
|---|---|---|
| boot loader | 0x800000 - 0x805FFF | reset vector (0x800000), boot loader IVT (0x800004), code; flash protection region 0 = **IRT**: executable, write protected |
| application | 0x806000 - 0x81FFFF | flash protection region 1: write protected and non-executable until the boot loader has verified the image |
| | 0x806000 | CRC-32Q of the header |
| | 0x806004 | header (TLV: version, integrity = code CRC, data size) |
| | 0x806080 | the application's own reset vector + interrupt vector table (`--ivt=0x806080`), then the code |
| boot key | RAM 0x004000 | `MDFU_BOOT_ENTRY_KEY` 0x5AC3F013 (persistent): set by the application, read by the boot loader after the reset |

The application side lives in `../dyno_hurst300.X/mdfu/` (header, boot entry, post build step) and
`../dyno_hurst300.X/p33AK512MC510.gld`. `mdfu/mdfu_config.h` and `mcc_generated_files/system/src/config_bits.c` are
identical in both projects - keep them so.

## What differs from the demo

| | demo | here |
|---|---|---|
| UART1 pins | RD1 / RD3 (Curiosity board) | **RC10 TX / RC11 RX**: the pins of X2Cscope on the MCLV board (PKoB4 virtual COM port), 460800 baud |
| enter the boot loader | button S3 at power-up | the application writes the key and resets (`MDFU_BootEntry()`), triggered over X2Cscope: the key written to 0x4000 directly, or `mcf.sys.bootRequest = 0xB007`; also when no valid application is present |
| indication | LED0 | LED1 (RD5) |
| pins in boot mode | board LEDs / buttons | the power stage pins are low outputs as in the application (gate drivers off) |
| configuration words | watchdog hardware enabled | watchdog **software** controlled, as in the application; flash protection regions as in the demo |
| key variable | plain `static` | `volatile`: the application is built optimised and the compiler removes the store otherwise (the demo builds at `-O0`) |

The application's `config_bits.c` is identical to the boot loader's. It is not used when updating over the UART (only the
executable region is transferred); it keeps a unified programming consistent.

## First installation / recovery

The boot loader is programmed once with a programmer (PKoB4 of the MCLV board, MPLAB X IPE), normally together with the
dyno firmware: `dyno_gui` **Settings > Program boot loader (MPLAB IPE)...** (uses `out/bootloader/bootloader.hex`, builds
the unified hex boot loader + `dyno_hurst300.bin`, erases the chip, runs `ipecmd`; see `../dyno_gui/README.md`).

**Never program an application hex alone with a programmer**: it contains the application's reset vector for 0x800000 and
would replace the boot loader's.

Programming only the boot loader leaves a board without application; it stays in the boot loader (LED1 on) and accepts an
image (*File > Firmware update*, which finds a board already in the boot loader).

## Build

MPLAB VS Code project `.vscode/bootloader.mplab.json` (XC-DSC v4.00, dsPIC33AK-MC_DFP 1.6.272): open the folder
`bootloader.X` in VS Code and make a **production** build, or headless `python ../mb_float/MC_tuner/mplab_project.py
bootloader.X`. The result is `out/bootloader/bootloader.hex` (about 13 kB of the 24 kB region). The hex here is such a
headless production build (a VS Code debug build defines `__DEBUG` and differs in a few bytes).

## Changing the memory map

The executable region (origin 0x806000, length 0x1A000) is defined in `mdfu/mdfu_config.h` (boot loader and application),
the linker scripts `p33AK512MC510.gld` (boot loader and application), `--ivt=` of the application, the post build step
`../dyno_hurst300.X/mdfu/postBuild.*`, `../dyno_gui/dyno_boot.py` (`IMAGE_LENGTH`) and `../dyno_gui/dyno_ipe.py`
(`EXEC_ORIGIN`, `EXEC_END`) - all of them have to agree.
