# miniDyno 3.0 – dyno GUI and CLI

Controls the dyno (load) machine `dyno_hurst300.X` through X2Cscope (pyx2cscope). The profile engine runs **in the firmware**
(1 kHz, `mcf/mcf_dyno.c`); the host only writes parameters, starts/stops and plots.

    pip install -r requirements.txt
    python dyno_gui.py                       # or: --sim for an offline demo, --port COM5 --elf <elf> --autostart
    python dyno_cli.py --port COM5 --elf ../dyno_hurst300.X/out/dyno_hurst300/dyno_hurst300.elf run --profile trap \
        --mode torque --low 0 --high 0.1 --rise 2 --hold-high 3 --fall 2 --hold-low 3 --repeat 5 --log run.csv

GUI connection: **Settings > Connection settings** selects the COM port (or auto-detect). Auto-connect (at startup, can be
switched off, or from the Settings menu) probes every port at 115200 / 460800 baud for a dsPIC33A X2Cscope target with
application version `0x0800` (`X2C_APP_VERSION`). Other boards with the same two values are not distinguished.

`dyno_cli.py --help` / `run --help` list all options; GUI accepts the same ones. Profiles are JSON (GUI File menu, CLI `--save-profile`/`--profile-file`).
CLI exit code: 0 ok, 1 error, 2 fault.

## Controller auto tuning (Settings > Auto-tune controllers)
Tunes the d / q current PIs and the speed PI on the hardware: each trial writes kp / ki, applies a step, records it with the
X2Cscope scope and scores overshoot, rise, error and noise; gains stay within 0.25x ... 3x of the present ones.

* d current: step on `dyno.idTestA` (no torque; **needs firmware built from the current sources**).
* q current: torque pulses; the free shaft spins up briefly (speed limited to 1500 rpm).
* speed: steps from 600 rpm.

The DUT must be unpowered and free to turn. The tuned gains are written only on "Apply", to RAM: they are lost at reset.
To keep them, copy the shown `#define` lines into `mcf/mcf_config_m1.h`, rebuild and flash.

## Profiles
| kind | meaning |
|---|---|
| const | constant speed [rpm] or machine torque [Nm] reference |
| trap | delay → rising ramp → high → falling ramp → low, repeat N / forever; speed or torque reference, may cross zero (quadrant change) |
| fan | load = T0 + k·(rpm/1000)², opposes rotation (torque control) |
| constload | constant load, opposes rotation |
| angle | load = T0 + Σ A_h·sin(h·θ + φ_h), h = 1..3, θ = encoder position (0 at the power-up position + offset); evaluated every control cycle from a 128 point table |

Sign: machine torque + accelerates in the positive direction. Loads are specified as magnitudes opposing the rotation.
Displayed DUT torque/power = minus the machine's (checkbox in the GUI). Quadrant is that of the dyno machine
(1: w>0,T>0 · 2: w<0,T>0 · 3: w<0,T<0 · 4: w>0,T<0). Torque = Kt·iq estimate (no torque sensor), power = torque·speed.

## Firmware additions
`mcf.motor[0].cmd.mode` (0 speed / 1 torque), `cmd.torqueRefNm`, `cmd.torqueSlewNmps`, `cmd.torqueLimitNm`, and `mcf.motor[0].dyno.*`.
Braking/regeneration limits no longer depend on the direction latched at start (true 4-quadrant). The 120 rpm minimum speed
reference is gone in remote mode. `regenBlock` (bus voltage above supply + margin) still cuts braking torque: **the supply must absorb
regenerated power (or use a brake chopper)** – `dyno.regenLimited` shows when that happens.

## Safety / notes
* Heartbeat: the host changes `dyno.hb` while polling; if it stops for 1 s the motor is stopped (coasts). STOP and closing the GUI stop the motor.
* Torque fades out above `dyno.speedLimitRpm` (default 6000 rpm) in the torque direction; the 7800 rpm overspeed fault remains.
* Encoder stuck check (>50 % current, no counts) and bus voltage faults stay active – a locked rotor at high torque will fault.
* The first start after power-up aligns the rotor with ~3 A: do it with the DUT not driving, coupling may move.
* Baud rate: README of the firmware says 460800, generated `uart1.c` gives about 115200 – default here is 115200 (`--baud`).
* Firmware is flashed through the MDFU bootloader (`pymdfu`), not with a programmer.
* Torque range of this machine ≈ ±0.31 Nm (4.53 A · 0.0696 Nm/A).
