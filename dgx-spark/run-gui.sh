#!/usr/bin/env bash
# Start the Pindad UGV - UAV ground station window (Qt) on this computer.
#
#   ./run-gui.sh                           both drones in one window (the same as --swarm): Drone 1 / Drone 2
#                                          switch and the Swarm view, through the two ESP32-P4 boards (.2 and .4)
#   ./run-gui.sh --swarm tcp://A tcp://B   both drones through two other links (e.g. tcp://192.168.50.2 tcp://192.168.50.3)
#   ./run-gui.sh --swarm sim               two simulated drones (no hardware: to try it out)
#   ./run-gui.sh --esp32p4                 one drone only: drone 1, the ESP32-P4 bridge (192.168.50.2)
#   ./run-gui.sh --esp32p4-2               one drone only: drone 2 on the second ESP32-P4 board (192.168.50.4)
#   ./run-gui.sh --teensy                  one drone only: the Teensy 4.1 bridge (192.168.50.3)
#   ./run-gui.sh tcp://auto                search the local networks for a bridge (ESP32-P4, Teensy, phone app)
#   ./run-gui.sh tcp://192.168.8.20:9000   a bridge at a known address
#   ./run-gui.sh replay:capture.bin        play a recorded capture (no drone needed)
#   ./run-gui.sh tcp://auto --fullscreen   anything after the link goes to the app (python3 -m pindad_gcs -h)
#
# Uses, when present, what was set up without root on the DGX Spark:
#   ~/drone-re/venv-qt                     Python with PySide6 + Qt WebEngine        (override: PINDAD_PYTHON)
#   ~/drone-re/tools/qt-libs               libsnappy + libminizip for Qt WebEngine   (override: PINDAD_LIBS)
#   ~/drone-re/tools/gst-local             H.265/H.264 parser and decoder plugins    (override: PINDAD_GST)
# Otherwise it runs with the system's python3 and libraries (see README.md for the packages).
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
py="${PINDAD_PYTHON:-$HOME/drone-re/venv-qt/bin/python}"
[ -x "$py" ] || py=python3
libs="${PINDAD_LIBS:-$HOME/drone-re/tools/qt-libs}/root/usr/lib/aarch64-linux-gnu"
gst="${PINDAD_GST:-$HOME/drone-re/tools/gst-local}"

if [ -d "$libs" ]; then
    export LD_LIBRARY_PATH="$libs${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
if [ -d "$gst/plugins" ]; then
    export GST_PLUGIN_PATH="$gst/plugins${GST_PLUGIN_PATH:+:$GST_PLUGIN_PATH}"
    export LD_LIBRARY_PATH="$gst/root/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
    # Started outside the desktop (e.g. over SSH): use the first local X display.
    x="$(ls /tmp/.X11-unix 2>/dev/null | head -n 1)"
    export DISPLAY=":${x#X}"
    [ "$DISPLAY" != ":" ] || { echo "No desktop display found: run this on the DGX's desktop." >&2; exit 1; }
fi

# One window per bridge, that is per drone. A second window on the same bridge gets nothing: the ESP32-P4 and Teensy
# bridges refuse a second ground station, and on others the two would keep taking the link from each other.
in_use() {
    local link=$1 pid
    [[ "$link" == sim* ]] && return 1
    if pid="$(pgrep -f -- "[p]indad_gcs .*$link( |$)" | head -n 1)" && [ -n "$pid" ]; then
        echo "A ground station for $link is already running (process $pid). Close its window first, or: kill $pid" >&2
        return 0
    fi
    return 1
}
check_qt() {
    if ! "$py" -c "import PySide6.QtWebEngineWidgets" 2>/dev/null && ! "$py" -c "import PyQt5.QtWebEngineWidgets" 2>/dev/null; then
        echo "Qt WebEngine does not load with $py. Install PySide6 (pip) or python3-pyqt5.qtwebengine (apt)," >&2
        echo "or point PINDAD_PYTHON at a Python that has it. See dgx-spark/README.md." >&2
        exit 1
    fi
}

# No link and no single-drone flag: both drones in one window.
case "${1:-}" in
    --esp32p4|--esp32p4-2|--teensy|--swarm) ;;
    ""|-*) set -- --swarm "$@" ;;
esac

if [ "${1:-}" = "--swarm" ]; then
    shift
    links=()
    while [ $# -gt 0 ] && [[ "$1" != -* ]]; do
        case "$1" in tcp://*:*|sim*) links+=("$1") ;; tcp://*) links+=("$1:9000") ;; *) links+=("$1") ;; esac
        shift
    done
    [ "${#links[@]}" -gt 0 ] || links=(tcp://192.168.50.2:9000 tcp://192.168.50.4:9000)
    for l in "${links[@]}"; do
        if in_use "$l"; then exit 1; fi
    done
    check_qt
    cd "$here"
    echo "Swarm ground station: ${links[*]}, Python $py"
    exec "$py" -m pindad_gcs --swarm "${links[@]}" "$@"
fi

link="tcp://192.168.50.2:9000"
case "${1:-}" in
    --esp32p4)   link="tcp://192.168.50.2:9000"; shift ;;
    --esp32p4-2) link="tcp://192.168.50.4:9000"; shift ;;
    --teensy)    link="tcp://192.168.50.3:9000"; shift ;;
    -*|"") ;;
    *) link="$1"; shift ;;
esac
if in_use "$link"; then exit 1; fi

# Each window needs its own local ports (the video for the window, RTSP): the first free ones, unless given.
free_port() {
    local p=$1
    while ss -Hltn "sport = :$p" | grep -q .; do
        p=$((p + 1))
    done
    echo "$p"
}
ports=()
[[ " $* " == *" --preview-port"* ]] || ports+=(--preview-port "$(free_port 8081)")
[[ " $* " == *" --rtsp-port"* || " $* " == *" --no-rtsp "* ]] || ports+=(--rtsp-port "$(free_port 8554)")

check_qt
cd "$here"
echo "Ground station: link $link, Python $py"
exec "$py" -m pindad_gcs --link "$link" "${ports[@]}" "$@"
