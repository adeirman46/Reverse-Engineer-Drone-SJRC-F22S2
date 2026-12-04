#!/usr/bin/env bash
# Load the bridge firmware (build/teensy41.ino.hex, made by build.sh) into the Teensy 4.1 with PJRC's Teensy Loader.
#
#   1. Unplug the Teensy from the remote and plug it into a DGX USB-C port (the same USB-C to micro-USB cable).
#   2. ./flash.sh      the Teensy Loader window opens with the firmware
#   3. Press the button on the Teensy: the loader writes the firmware and restarts the board.
#   4. Unplug it from the DGX and plug it back into the remote.
#
# The bridge firmware has no USB serial port the loader could restart it with, hence the button.
# The loader needs /etc/udev/rules.d/00-teensy.rules (it comes with Teensyduino; our DGX has it).
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
tools="${TEENSY_TOOLS:-$HOME/drone-re/tools/arduino/data/packages/teensy/tools/teensy-tools/1.62.0}"

[ -f "$here/build/teensy41.ino.hex" ] || { echo "No firmware yet: run ./build.sh first." >&2; exit 1; }
if [ ! -f /etc/udev/rules.d/00-teensy.rules ]; then
    echo "The Teensy Loader needs PJRC's udev rule. Install it once (type it yourself):" >&2
    echo "  sudo cp $tools/00-teensy.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules" >&2
    exit 1
fi
if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
    # Started outside the desktop (e.g. over SSH): use the first local X display.
    x="$(ls /tmp/.X11-unix 2>/dev/null | head -n 1)"
    export DISPLAY=":${x#X}"
    [ "$DISPLAY" != ":" ] || { echo "No desktop display found: run this on the DGX's desktop." >&2; exit 1; }
fi

"$tools/teensy_post_compile" -file=teensy41.ino "-path=$here/build" "-tools=$tools" -board=TEENSY41 -reboot
echo "The Teensy Loader has the firmware: press the button on the Teensy to load it."
