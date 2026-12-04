#!/usr/bin/env bash
# Build the ESP32-P4 bridge firmware (high-speed USB build) and load it into the board.
#
#   1. Plug the board's USB-C "UART" port into the DGX (the same cable that powers it).
#   2. ./flash.sh        builds build-hs/ and loads it; the board restarts with the new firmware
#      ./flash.sh build  only builds
#
# Never during a flight: loading restarts the board, and so does opening its serial port (DTR/RTS on open).
# The high-speed build (sdkconfig.hs) is the one to use: the remote goes into the bottom-left USB-A, jumper H3
# removed. The plain build (sdkconfig.defaults alone, full-speed port) is too slow for the video.
#
#   IDF_PATH        ESP-IDF v6.1.1   (default ~/drone-re/tools/esp-idf-v6.1.1)
#   IDF_TOOLS_PATH  its tools        (default ~/drone-re/tools/espressif)
#   ESPPORT         serial port      (default: the board's CH343 UART, found by its USB ID 1a86)
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export IDF_PATH="${IDF_PATH:-$HOME/drone-re/tools/esp-idf-v6.1.1}"
export IDF_TOOLS_PATH="${IDF_TOOLS_PATH:-$HOME/drone-re/tools/espressif}"
action="${1:-flash}"
case "$action" in build|flash) ;; *) echo "usage: ./flash.sh [build|flash]" >&2; exit 2 ;; esac

port="${ESPPORT:-$(ls /dev/serial/by-id/*1a86* 2>/dev/null | head -n 1 || true)}"
if [ "$action" = flash ]; then
    [ -n "$port" ] || { echo "No board found: plug its USB-C \"UART\" port into this computer (or set ESPPORT)." >&2; exit 1; }
    if [ ! -w "$port" ] && [ -z "${PINDAD_SG:-}" ]; then
        # Serial ports belong to the dialout group. Member, but not in this login yet: run once more through sg.
        if getent group dialout | grep -qw "$(id -un)"; then
            exec sg dialout -c "PINDAD_SG=1 ESPPORT='$port' bash '$here/flash.sh' flash"
        fi
        echo "No access to $port. Join the dialout group once (type it yourself), then log in again:" >&2
        echo "  sudo usermod -aG dialout $(id -un)" >&2
        exit 1
    fi
fi

[ -f "$IDF_PATH/export.sh" ] || { echo "ESP-IDF not found at $IDF_PATH (set IDF_PATH)." >&2; exit 1; }
# shellcheck disable=SC1091
. "$IDF_PATH/export.sh" >/dev/null
cd "$here"
idf=(idf.py -B build-hs -D SDKCONFIG=sdkconfig.hs-out -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.hs")
case "$action" in
    build) "${idf[@]}" build ;;
    flash) "${idf[@]}" -p "$port" -b 2000000 flash
           echo "Loaded. The log line \"USB link to the remote: high speed.\" shows the remote is on the right port." ;;
esac
