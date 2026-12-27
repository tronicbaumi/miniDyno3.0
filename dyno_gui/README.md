# miniDyno 3.0 – dyno GUI and CLI

Controls the dyno (load) machine `dyno_hurst300.X` through X2Cscope (pyx2cscope). The profile engine runs **in the firmware**
(1 kHz, `mcf/mcf_dyno.c`); the host only writes parameters, starts/stops and plots.

    pip install -r requirements.txt
    python dyno_gui.py                       # or: --sim for an offline demo, --port COM5 --elf <elf> --autostart
    python dyno_cli.py --port COM5 --elf ../dyno_hurst300.X/out/dyno_hurst300/dyno_hurst300.elf run --profile trap \
        --mode torque --low 0 --high 0.1 --rise 2 --hold-high 3 --fall 2 --hold-low 3 --repeat 5 --log run.csv

GUI connection: **Settings > Connection settings** selects the COM port (or auto-detect). Auto-connect (at startup, can be
switched off, or from the Settings menu) probes every port at 460800 / 115200 baud for a dsPIC33A X2Cscope target with
application version `0x0800` (`X2C_APP_VERSION`). Other boards with the same two values are not distinguished.

**ELF check** (GUI and CLI, at every connect): the ELF must be the one of the firmware *running* on the board - after a
rebuild that was not loaded (`pymdfu update ...`, see `dyno_hurst300.X/README.md`) the variables sit at other addresses,
every value read is wrong and every write changes some other variable. The check (`mcf.sys.mainCount` counts, `qei.enable`
/ `qei.dir` / `qei.cpr` / `sys.state` plausible) warns: GUI *Disconnect* / *Continue anyway*, CLI exit code 1.

**Firmware update** (File > Firmware update (boot loader)..., CLI `dyno_cli.py --port COM5 update [--image x.bin]`): loads a
new dyno firmware over the X2Cscope UART into the MDFU boot loader (`../bootloader.X`), no programmer needed (`dyno_boot.py`).
1. The update image `dyno_hurst300.X/out/dyno_hurst300/dyno_hurst300.bin` (written by a **production** build; a debug build
   writes no .bin - the dialog warns when the ELF next to it is newer) is checked: size, header, both CRC-32Q.
2. The motor must be stopped. The running firmware is put into the boot loader by writing the boot entry key
   `0x5AC3F013` to its fixed address `0x4000` (`mdfu_config.h`, the same in every build - so this works also when the ELF
   on disk is already the one of a newer build); a firmware that does not poll the key yet gets `mcf.sys.bootRequest` =
   `0xB007` instead, only with an ELF that passed the ELF check. A board already in the boot loader (LED1) is found too.
3. pymdfu transfers the image (about 5 s, progress bar); the boot loader verifies it and starts the new firmware, which
   aligns the encoder (**the motor turns one revolution**).
4. The GUI connects again with the ELF next to the image and runs the ELF check. The ELF-mismatch warning at connect
   offers *Firmware update...* directly.

**Boot loader with a programmer** (Settings > Program boot loader (MPLAB IPE)..., `dyno_ipe.py`): first installation on a
new / erased dsPIC33AK512MC510, or recovery when the boot loader is gone. Needs MPLAB X IPE (`ipecmd.exe`, the newest
installation is found) and a programmer: the PKoB4 of the MCLV-48V-300W (default), PICkit 4 / 5, ICD 4 / 5 or Snap.
1. Boot loader hex: `../bootloader.X/out/bootloader/bootloader.hex` of this repository by default (boot loader project
   `bootloader.X`, see its README; prebuilt, production build); checked: code at 0x800000, nothing in the application
   region 0x806000 ... 0x81FFFF.
2. *Program the dyno firmware too* (default): the update image `dyno_hurst300.bin` is put at 0x806000 into one unified hex
   with the boot loader (byte-identical to MC_tuner's `boot_image.unified_hex`), so the board starts the firmware right
   away (encoder alignment: **the motor turns**) and the GUI connects again. Unticked: only the boot loader - the board
   waits in the boot loader (LED1) for *File > Firmware update*.
3. *Program*: **the chip is erased**, then `ipecmd -P33AK512MC510 -TPPKOB4 [-TS<serial>] -F<hex> -E -M -OL
   -OWDdsPIC33AK-MC_DFP,1.6.272,Microchip -OWT2.0.1881` (device pack and tool pack selectable, the PKoB4 tool pack
   2.0.1881 by default as in MC_tuner); the output is shown live. The unified hex and the IPE log files go to a temp folder.

Never program `dyno_hurst300.hex` on its own with a programmer: its reset vector at 0x800000 would replace the boot
loader's.

Window: the input panel is never narrower than its texts need (drag the splitter to widen it, the position is kept);
a window smaller than panel + displays gets a horizontal scroll bar, a panel taller than the window a vertical one.
Each display is a small round meter with the value in the middle: torque / speed scaled to the limits (±, filled from
0 at the top), power to their product, Iq to torque / Kt, bus voltage 0 ... 56 V (overvoltage threshold), torque
sensor to its rated torque; red fill outside the scale, dark ticks at the min / max. Quadrant: the active one of the
four filled; State: the ring in the colour of the state (green running, red fault).
Under each display the min / max since the last *Reset min / max*.

`dyno_cli.py --help` / `run --help` list all options; GUI accepts the same ones. Profiles are JSON (GUI File menu, CLI `--save-profile`/`--profile-file`).
CLI exit code: 0 ok, 1 error, 2 fault.

## Touch GUI for a Raspberry Pi 4 (`dyno_touch.py`, 1024x600)
Simplified front end for a Pi 4 with a 1024x600 touch screen: same engine (`dyno_core.py`) and firmware, full screen,
large buttons, numbers typed on an on-screen key pad. STOP stays on every page. Needs Raspberry Pi OS (64 bit) with
desktop, Bookworm or newer (pyx2cscope needs Python 3.10+).

    sh install_pi.sh               # packages, .venv, serial port permission, menu entry
    sh install_pi.sh --autostart   # also start it at every login
    ./.venv/bin/python dyno_touch.py               # or --sim --windowed for a demo without hardware

Copy the ELF of the firmware **running on the board** (`dyno_hurst300.X/out/dyno_hurst300/dyno_hurst300.elf`, not in
git) next to `dyno_touch.py`, and again after every firmware change; a mismatch refuses the connection. Log out and in
once after the installation (group `dialout`). CSV recordings go to `~/dyno_logs`.

| page | content |
|---|---|
| Control | DYNO: constant, trapezoid, fan, constant load, angle load (the preset loads only), 4 presets (*Save*, then tap a preset to overwrite it), *Limits*. MOTOR: speed or torque control with the constant setpoint. Live values |
| Graph | torque, speed, power and reference of the last run |
| Setup | port, ELF file, simulator, DUT convention, CSV recording, encoder re-align, quit |

Only in the desktop GUI: firmware update / boot loader programming, Magtrol torque sensor, controller auto tuning, angle
load editor and CSV import, motor profiles, profile and limits files (the touch GUI reads `limits.json`).

## Operating mode (switch at the top of the main screen)
* **DYNO**: the firmware profile engine drives the machine (profiles below); torque / power optionally in the DUT convention.
  **While the profile runs, every value can be changed live** (levels / torques, times, repeat count, load model, the CSV
  profile of the angle load, torque limit and slew, speed limit): a field is written to the firmware when the value is complete (Enter,
  arrows, focus out) and acts at the next 1 ms tick; the status line confirms it. A time shortened below the time already
  spent in the present phase ends that phase now and the next one starts from its beginning (no ramp is skipped); a ramp
  time changed during that ramp is recomputed from the elapsed time, so the reference steps onto the new ramp line (in
  torque control smoothed by the torque slew, in speed control by the acceleration limit). Profile kind, speed / torque target and File > Load are locked while running.
  **Sliders**: *Constant reference* has a horizontal slider under *Level*, *Fan load* one under *Fan load at 1000 rpm*
  (range = the limits of the field, 0.0005 Nm / 5 rpm per step, a scale with numbers under it, 0 marked in blue on the
  groove and the scale). They set the value immediately - while running, a drag is written live every 50 ms, a click /
  arrow / Page key at once; dragging within ±3 % of the range around 0 snaps to 0; double click = 0. Slider and field
  always show the same value.
* **Activation speed / ramp** (torque control): after START all transistors of the dyno stay **off** while |speed| is below
  the *activation speed*; when the DUT turns the shaft faster (or already does at START) the dyno switches on and the
  torque setpoint ramps from 0 over the *torque ramp at activation* (default 1 s). Below 80 % of the activation speed for
  0.2 s it switches off again. Activation speed 0 = on right at START (torque profiles that drive the machine themselves).
  The status line shows "waiting for the DUT" / "torque ramp nn %".
* **Graph**: records only between START and STOP (t = 0 at START); after STOP the last run stays on the screen.
* **Presets**: 4 buttons per profile kind (const, trap, fan, constload, angle) in the Profile box. Each preset is a
  **complete load profile**: kind, speed / torque control and every setting (levels, times, load model, limits, slew,
  speed limit, activation speed and ramp). *Click*: everything goes into the fields; while the profile runs it is applied
  live in one go - a preset with the other target (speed vs torque) needs a stop first. *Right click*: save all present
  settings to this preset (and name it), rename, or reset to the default. The tooltip lists all settings. Stored with the
  GUI settings (QSettings `miniDyno/dyno_gui`, key `presets/<kind>/<slot>`); defaults in `dyno_core.PRESET_DEFAULTS`.

## Limits (File > Import / Export limits)
Every setting has a min / max from a **limits JSON file**; the input fields cannot leave them, and a preset, a profile
file or a CLI profile outside them is refused (presets outside are marked "(!)"). The file can only narrow the
hardware range (torque +-0.31 Nm, speed +-6000 rpm, ...): a value beyond it rejects the whole file.

* `limits.json` next to the program is used at the start (or the file imported last); *File > Import limits* loads and
  remembers another one, *Export limits* writes the present ones, *Show limits* lists them, *Limits: hardware range* drops the file.
* CLI: `--limits <file>` (default: `limits.json` next to `dyno_cli.py`).
* Format: `{"format": "miniDyno limits", "version": 1, "limits": {"<key>": {"min": .., "max": ..}, ...}}`; missing keys keep
  the hardware range. Keys: `torque_nm` (torque references: const / trap torque, constant load, motor torque), `speed_rpm`
  (speed references), `time_s` (trapezoid times), `repeat`, `load_t0_nm`, `fan_k_nm`, `angle_load_nm` (values of the
  angle load CSV profile), `blend_rpm`, `load_max_nm`, `torque_limit_nm`, `torque_slew_nmps`, `speed_limit_rpm`,
  `speed_ramp_rpmps`, `active_rpm`, `active_ramp_s` (unit and description are written into the exported file). The keys of
  the former harmonic angle load (`angle_amp_nm`, `angle_phase_rad`, `angle_offset_deg`) are ignored when reading.
* **MOTOR**: plain drive, no profile engine. *Speed control*: setpoint [rpm] and ramp [rpm/s]; *torque control*:
  setpoint [Nm], ramp [Nm/s] and a speed limit above which the torque fades out. START runs the motor right away on the
  encoder (closed loop from standstill) and ramps the reference from 0 to the setpoint; setpoint, ramp and limits apply
  live while running. Torque / power are always the machine's own. The heartbeat stops the motor here as well.
  The switch and the control type are locked while the motor runs.

**Motor profiles** (MOTOR mode, *Profile* selector in the Motor box). *Constant setpoint (live)* is the plain speed / torque
setpoint above. The other profiles run on the firmware profile engine like the dyno profiles, but the machine **drives**
(`dyno.drive` = 1, no activation gate; the *torque ramp at the start* still applies, the speed limit fades the torque out so a
free shaft cannot run away). Their settings, presets (4 per kind, separate from the dyno presets), live changes and limits
work as in dyno mode:

| motor profile | meaning |
|---|---|
| Trapezoid | speed or torque cycles: delay, ramp up, hold, ramp down, hold, repeat N / forever |
| Pulsating torque | drive torque over the shaft angle θ from a CSV profile (as the angle load below), e.g. to emulate an engine driving the DUT |
| Torque-speed curve | T = T_standstill · (1 − n / n_no-load), n in the torque direction: full torque at standstill, 0 at the no-load speed (DC motor / engine-like characteristic, the drive counterpart of the fan load) |

The fan load and the constant load are not offered in motor mode: they only brake, and without something else turning the
shaft they do nothing (a constant drive torque is the torque setpoint).

**Encoder (QEI)** box: result of the alignment / check the firmware does by itself after power-up (counts per revolution
measured, count after one revolution back, largest angle error) or the encoder error. *Re-align encoder* (motor
stopped) repeats it - the rotor is held and turns one revolution forward and back, about 3 s.

## Controller auto tuning (Settings > Auto-tune controllers)
Tunes the d / q current PIs and the speed PI on the hardware: each trial writes kp / ki, applies a step, records it with the
X2Cscope scope and scores overshoot, rise, error and noise; gains stay within 0.25x ... 3x of the present ones.

* d current: step on `dyno.idTestA` (no torque; **needs firmware built from the current sources**).
* q current: torque pulses; the free shaft spins up briefly (speed limited to 1500 rpm).
* speed: steps from 600 rpm.

The DUT must be unpowered and free to turn. The tuned gains are written only on "Apply", to RAM: they are lost at reset.
To keep them, copy the shown `#define` lines into `mcf/mcf_config_m1.h`, rebuild and flash.

## Torque sensor (Settings > Torque sensor..., Ctrl+T)
A Magtrol **TS105** in-line torque sensor (2 Nm rated, 200 % peak, 300 % static without damage; data sheet / manual in
`support/doc`) measures the shaft torque between DUT and dyno. It has its own USB port (virtual COM, USB id 2BCF:0030,
921600 baud, Mag.NET ASCII commands; `dyno_torque.py`). **The USB does not power it: 12 ... 32 V DC (24 V) on the M12
8-pole connector** - without that the COM port is there but takes no data ("is it powered?").

* Connect: at startup the port used last or the first Magtrol USB port (*Connect torque sensor at startup*, `--ts-port
  COMx`, `--ts-port none`); with `--sim` a simulated TS105. The dyno port search skips Magtrol ports.
* Baud rate: in the dialog next to the port (list or typed in, applies at the next connect, kept in the settings;
  `--ts-baud`). Default 921600 as in the manual.
* Display: tile *Torque sensor* (torque meter with min / max; red above the rated torque, red background above
  200 %; speed, encoder angle, power and errors in its tool tip), teal curves "torque sensor" in the torque and speed graphs, CSV columns `ts.torqueNm`, `ts.speedRpm`,
  `ts.angleDeg`, `ts.powerW`. Torque / power follow the *DUT convention* checkbox like the dyno values.
* **Torque sign** (dialog, kept in the GUI settings, not written to the sensor): set it so that the sensor and the dyno
  estimate (Kt x iq, shown next to it) agree in sign - it depends on which shaft end of the sensor faces the dyno.
* Written to the sensor: torque filter (2 Hz ... 1.5 kHz, factory 50 Hz), speed method, gate time, speed sign (factory:
  absolute value - set *signed* for the direction of rotation). The GUI sets `CONF:MEAS TORQUE,SPEED,QUADPOS` at connect.
* Functions: *Tare* (RAM), *Save tare* (NVM), *Reset tare* (calibrated zero), *B.I.T.E.* (10.5 s: output 0, then +60 %
  of the rated torque - the values are left out of graph / CSV / min-max meanwhile; only without torque), encoder angle 0
  here / at the index.

## Profiles
| kind | meaning |
|---|---|
| const | constant speed [rpm] or machine torque [Nm] reference |
| trap | delay → rising ramp → high → falling ramp → low, repeat N / forever; speed or torque reference, may cross zero (quadrant change) |
| fan | load = T0 + k·(rpm/1000)², opposes rotation (torque control) |
| constload | constant load, opposes rotation |
| angle | load over the shaft angle θ from a **CSV file** (θ = encoder position, 0 = the electrical zero found by the power-up alignment); evaluated every control cycle from a 128 point table |

**Angle dependent load (CSV only).** Profile box: *Load CSV...* (only `.csv` files) and *CSV profile* (a column of the file).
The file needs an angle column (`angle_deg`, mechanical degrees) and one column per profile in Nm, or the long form
`profile,angle_deg,load_nm`; `;` `,` or tab, decimal comma allowed, an optional `time_s` column is ignored
(`angle_load_example.csv`). The points are taken modulo 360 deg, sorted and linearly interpolated **periodically** (the last
point joins the first one of the next revolution) onto 128 points (2.8 deg) - that table is what the firmware uses
(`dyno.angTbl`, clamped to the load limit) and what the preview shows. While running, another CSV profile is applied
live. Presets and profile files store the points themselves (they work without the CSV file). CLI: `--profile angle
--angle-csv <file.csv> [--angle-profile <column>]`. The former harmonics / phases / angle offset / T0 of the angle load
are gone; older profile files and presets still load (those keys are ignored).

**Angle load profile editor** (*File > Angle load profile editor...*, Ctrl+E, or *Edit...* next to *Load CSV...*, which
opens the CSV profile in use). Draw the load in a 0 ... 360 deg graph: **left click** = new point (snapped to the
*Snap angle* / *Snap load* grid, clipped to the `angle_load_nm` limits; a point at an existing angle replaces it),
**drag** a point = move it, **right click / double click** on a point = delete it, **Ctrl+Z** = undo. The curve through
the points wraps around (359 deg joins 0 deg; points near 0 / 360 deg are shown at both edges): *Linear* or *Smooth*
(periodic cubic, may overshoot between the points, clipped to the limits). *Save CSV* writes **360 rows, one per degree
0 ... 359 deg** (`angle_deg;<profile name>`, `;`, decimal point) - the format above, so *Load CSV...* and the CLI read
it; a `# editor:` comment line keeps the points and the curve type, so the file opens again in the editor with the same
points. *Load CSV...* in the editor opens any angle load CSV (several profiles: choose one; a file not made by the
editor: its points, the linear corners only). *Use in profile* saves and loads the file into the Profile box (Kind
*Angle dependent load* when nothing runs; while running a new profile is applied live).

Sign: machine torque + accelerates in the positive direction. Loads are specified as magnitudes opposing the rotation.
Displayed DUT torque/power = minus the machine's (checkbox in the GUI). Quadrant is that of the dyno machine
(1: w>0,T>0 · 2: w<0,T>0 · 3: w<0,T<0 · 4: w>0,T<0). Torque = Kt·iq estimate, power = torque·speed; the measured shaft torque is the torque sensor's (above).

## Firmware additions
`mcf.motor[0].cmd.mode` (0 speed / 1 torque), `cmd.torqueRefNm`, `cmd.torqueSlewNmps`, `cmd.torqueLimitNm`, and `mcf.motor[0].dyno.*`.
Braking/regeneration limits no longer depend on the direction latched at start (true 4-quadrant). The 120 rpm minimum speed
reference is gone in remote mode. `regenBlock` (bus voltage above supply + margin) still cuts braking torque: **the supply must absorb
regenerated power (or use a brake chopper)** – `dyno.regenLimited` shows when that happens.

## Safety / notes
* Heartbeat: the host changes `dyno.hb` while polling; if it stops for 1 s the motor is stopped (coasts). STOP and closing the GUI stop the motor.
* Torque fades out above `dyno.speedLimitRpm` (default 6000 rpm) in the torque direction; the 7800 rpm overspeed fault remains.
* Encoder stuck check (>50 % current, no counts) and bus voltage faults stay active – a locked rotor at high torque will fault.
* **Right after power-up** (and after clearing an encoder fault) the firmware aligns the rotor with ~3 A and turns it one
  revolution forward and back, without a command: keep the shaft free / the DUT not driving at power-up.
* At 24 V the machine reaches about 2800 rpm (voltage limit); higher setpoints are not reached.
* Baud rate: 460800 (firmware `uart1.c`, U1BRG 217, same as the boot loader) – default here is 460800 (`--baud`).
* Firmware is flashed through the MDFU bootloader (`pymdfu`), not with a programmer.
* Torque range of this machine ≈ ±0.31 Nm (4.53 A · 0.0696 Nm/A).
