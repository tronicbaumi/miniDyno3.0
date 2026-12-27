#!/bin/sh
# Install the miniDyno touch GUI (dyno_touch.py) on a Raspberry Pi 4, Raspberry Pi OS 64 bit (Bookworm or newer).
#   sh install_pi.sh               packages, virtual environment, serial port permission, menu entry
#   sh install_pi.sh --autostart   also start the GUI at every login
# Run it as the desktop user (not with sudo): it asks for sudo where needed.
set -e

if [ "$(id -u)" = 0 ]; then
    echo "run without sudo" >&2
    exit 1
fi
DIR=$(cd "$(dirname "$0")" && pwd)
USER_NAME=$(id -un)

# Qt, pyqtgraph and numpy from Raspberry Pi OS: pip would have to build PyQt5 from source on ARM
sudo apt-get update
sudo apt-get install -y python3-venv python3-pyqt5 python3-pyqtgraph python3-numpy python3-serial

python3 -m venv --system-site-packages "$DIR/.venv"
"$DIR/.venv/bin/pip" install "pyx2cscope>=0.7.1"

sudo usermod -aG dialout "$USER_NAME"

ENTRY="[Desktop Entry]
Type=Application
Name=miniDyno
Comment=miniDyno touch control
Exec=\"$DIR/.venv/bin/python\" \"$DIR/dyno_touch.py\"
Terminal=false"

mkdir -p "$HOME/.local/share/applications"
printf '%s\n' "$ENTRY" > "$HOME/.local/share/applications/minidyno-touch.desktop"
if [ "$1" = "--autostart" ]; then
    mkdir -p "$HOME/.config/autostart"
    printf '%s\n' "$ENTRY" > "$HOME/.config/autostart/minidyno-touch.desktop"
fi

[ -f "$DIR/dyno_hurst300.elf" ] || echo "Next: copy dyno_hurst300.elf of the firmware on the board to $DIR"
echo "Done. Log out and in once (serial port permission)."
