#!/usr/bin/env bash
# Build the Teensy 4.1 bridge firmware (build/teensy41.ino.hex) with arduino-cli and Teensyduino 1.62.
#
# The Teensy core's own USB stack is switched off (build.usbtype=USB_DISABLED): the micro-USB port belongs to the
# bridge (TinyUSB, libraries/tinyusb). core_fix.h goes in front of every file (the core misses a declaration in that
# mode). The core's post-build hook, which opens the Teensy Loader window after every build, is switched off too:
# flash.sh opens it when you want to load the firmware.
#
#   ARDUINO_CLI     arduino-cli binary   (default ~/drone-re/tools/arduino/arduino-cli)
#   ARDUINO_CONFIG  its configuration    (default ~/drone-re/tools/arduino/arduino-cli.yaml)
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cli="${ARDUINO_CLI:-$HOME/drone-re/tools/arduino/arduino-cli}"
cfg="${ARDUINO_CONFIG:-$HOME/drone-re/tools/arduino/arduino-cli.yaml}"

"$cli" --config-file "$cfg" compile \
    --fqbn teensy:avr:teensy41:speed=600,opt=o2std \
    --build-property "build.usbtype=USB_DISABLED -include $here/core_fix.h" \
    --build-property "recipe.hooks.postbuild.1.pattern=true" \
    --libraries "$here/libraries" \
    --build-path "$here/build" \
    --warnings default \
    "$here" "$@"
echo "Firmware: $here/build/teensy41.ino.hex  (load it with ./flash.sh)"
