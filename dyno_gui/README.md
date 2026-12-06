# miniDyno 3.0 – dyno GUI and CLI

Controls the dyno (load) machine `dyno_hurst300.X` through X2Cscope (pyx2cscope). The profile engine runs **in the firmware**
(1 kHz, `mcf/mcf_dyno.c`); the host only writes parameters, starts/stops and plots.

    pip install -r requirements.txt
    python dyno_gui.py                       # or: --sim for an offline demo, --port COM5 --elf <elf> --autostart
    python dyno_cli.py --port COM5 --elf ../dyno_hurst300.X/out/dyno_hurst300/dyno_hurst300.elf run --profile trap \
        --mode torque --low 0 --high 0.1 --rise 2 --hold-high 3 --fall 2 --hold-low 3 --repeat 5 --log run.csv

`dyno_cli.py --help` / `run --help` list all options; GUI accepts the same ones. Profiles are JSON (GUI Save/Load, CLI `--save-profile`/`--profile-file`).
CLI exit code: 0 ok, 1 error, 2 fault.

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
