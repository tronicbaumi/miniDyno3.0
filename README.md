# miniDyno3.0
Dynamometer for motor testing, 4 quadrant support

| folder | content |
|---|---|
| `dyno_hurst300.X` | dyno firmware (dsPIC33AK512MC510, MCLV-48V-300W), an application behind the boot loader |
| `bootloader.X` | MDFU boot loader (programmed once with a programmer: `dyno_gui` *Settings > Program boot loader*) |
| `dyno_gui` | control GUI and CLI (X2Cscope), firmware update, torque sensor; simplified touch GUI for a Raspberry Pi 4 (`dyno_touch.py`) |
| `support/doc` | documentation of the Magtrol TS 100 torque sensor |
