#!/usr/bin/env bash
# Build the ESP32-P4 bridge firmware (high-speed USB build) and load it into the board.
#
#   1. Plug the board's USB-C "UART" port into this computer (the same cable that powers it).
#   2. ./flash.sh              builds build-hs/ (board 1, drone 1: 192.168.50.2) and loads it
#      ./flash.sh flash 2      board 2, drone 2: build-hs-2/ with sdkconfig.board2 (192.168.50.4)
#      ./flash.sh build [1|2]  only builds
#      ./flash.sh list         the boards plugged in, with their serial ports
#
# ESP32-P4 chips of revision v1.x (older boards) need their own build (sdkconfig.rev1): flash finds out the chip's
# revision and builds the right one (build-hs*-rev1/). For a build only: REV1=1 ./flash.sh build 2
#
# With two boards plugged in, say which port to load: ESPPORT=/dev/serial/by-id/usb-1a86_..._5B61037712-if00
#
# Never during a flight: loading restarts the board, and so does opening its serial port (DTR/RTS on open).
# The high-speed build (sdkconfig.hs) is the one to use: the remote goes into the bottom-left USB-A, jumper H3
# removed. The plain build (sdkconfig.defaults alone, full-speed port) is too slow for the video.
#
#   IDF_PATH        ESP-IDF v6.1.1   (default ~/drone-re/tools/esp-idf-v6.1.1)
#   IDF_TOOLS_PATH  its tools        (default ~/drone-re/tools/espressif)
#   ESPPORT         serial port      (default: the board's CH343 UART, found by its USB ID 1a86, if only one)
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export IDF_PATH="${IDF_PATH:-$HOME/drone-re/tools/esp-idf-v6.1.1}"
export IDF_TOOLS_PATH="${IDF_TOOLS_PATH:-$HOME/drone-re/tools/espressif}"
action="${1:-flash}"
board="${2:-1}"
case "$action" in build|flash|list) ;; *) echo "usage: ./flash.sh [build|flash|list] [1|2]" >&2; exit 2 ;; esac
case "$board" in 1|2) ;; *) echo "Board number 1 (drone 1, 192.168.50.2) or 2 (drone 2, 192.168.50.4)." >&2; exit 2 ;; esac

mapfile -t boards < <(ls /dev/serial/by-id/*1a86* 2>/dev/null || true)
if [ "$action" = list ]; then
    [ "${#boards[@]}" -gt 0 ] || { echo "No board plugged in."; exit 0; }
    for b in "${boards[@]}"; do echo "$b -> $(readlink -f "$b")"; done
    exit 0
fi

port="${ESPPORT:-}"
if [ "$action" = flash ] && [ -z "$port" ]; then
    if [ "${#boards[@]}" -eq 0 ]; then
        echo "No board found: plug its USB-C \"UART\" port into this computer (or set ESPPORT)." >&2; exit 1
    elif [ "${#boards[@]}" -gt 1 ]; then
        echo "${#boards[@]} boards are plugged in. Say which one gets board $board's firmware, for example:" >&2
        for b in "${boards[@]}"; do echo "  ESPPORT=$b ./flash.sh flash $board" >&2; done
        exit 1
    fi
    port="${boards[0]}"
fi
if [ "$action" = flash ] && [ ! -w "$port" ] && [ -z "${PINDAD_SG:-}" ]; then
    # Serial ports belong to the dialout group. Member, but not in this login yet: run once more through sg.
    if getent group dialout | grep -qw "$(id -un)"; then
        exec sg dialout -c "PINDAD_SG=1 ESPPORT='$port' bash '$here/flash.sh' flash $board"
    fi
    echo "No access to $port. Join the dialout group once (type it yourself), then log in again:" >&2
    echo "  sudo usermod -aG dialout $(id -un)" >&2
    exit 1
fi

[ -f "$IDF_PATH/export.sh" ] || { echo "ESP-IDF not found at $IDF_PATH (set IDF_PATH)." >&2; exit 1; }
# shellcheck disable=SC1091
. "$IDF_PATH/export.sh" >/dev/null
cd "$here"

rev1="${REV1:-}"
if [ "$action" = flash ] && [ -z "$rev1" ]; then
    chip="$(python -m esptool --chip esp32p4 -p "$port" chip-id 2>&1 | grep -m1 "Chip type" || true)"
    echo "${chip:-Chip type: unknown}"
    if echo "$chip" | grep -q "revision v[01]\."; then rev1=1; fi
fi
name=build-hs; defaults="sdkconfig.defaults;sdkconfig.hs"; addr=192.168.50.2
if [ "$board" = 2 ]; then
    name=build-hs-2; defaults="$defaults;sdkconfig.board2"; addr=192.168.50.4
fi
if [ -n "$rev1" ]; then
    name="$name-rev1"; defaults="$defaults;sdkconfig.rev1"
    echo "ESP32-P4 revision v1.x: building $name with sdkconfig.rev1."
fi
idf=(idf.py -B "$name" -D "SDKCONFIG=sdkconfig.${name#build-}-out" -D "SDKCONFIG_DEFAULTS=$defaults")
case "$action" in
    build) "${idf[@]}" build ;;
    flash) "${idf[@]}" -p "$port" -b 2000000 flash
           echo "Loaded board $board ($addr when no router answers) through $port."
           echo "The log line \"USB link to the remote: high speed.\" shows the remote is on the right port." ;;
esac
