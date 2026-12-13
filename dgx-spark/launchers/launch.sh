#!/usr/bin/env bash
# What the desktop icons run (install them with ../install-launchers.sh): the ground-station window for one drone.
#
#   launch.sh esp32p4    drone 1, the ESP32-P4 bridge (192.168.50.2)
#   launch.sh teensy     drone 2, the Teensy 4.1 bridge (192.168.50.3)
#   launch.sh swarm      both drones together: the two ESP32-P4 bridges (192.168.50.2 and .4) in one window
#
# The window's messages go to ~/.cache/pindad-gcs/<bridge>.log. If the window does not start, for example because
# one for this drone is already open, the reason shows as a desktop notification.
set -uo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case "${1:-}" in
    esp32p4) title="Drone 1 · ESP32-P4" ;;
    teensy)  title="Drone 2 · Teensy" ;;
    swarm)   title="Drone swarm · 1 + 2" ;;
    *) echo "usage: launch.sh esp32p4|teensy|swarm" >&2; exit 2 ;;
esac
bridge="$1"

logdir="${XDG_CACHE_HOME:-$HOME/.cache}/pindad-gcs"
mkdir -p "$logdir"
log="$logdir/$bridge.log"
start=0
if [ -f "$log" ]; then
    if [ "$(wc -l < "$log")" -gt 4000 ]; then
        tail -n 2000 "$log" > "$log.tmp" && mv "$log.tmp" "$log"  # keep the last runs only
    fi
    start="$(wc -l < "$log")"
fi
echo "=== $(date '+%F %T') $title" >> "$log"

began=$SECONDS
"$here/../run-gui.sh" "--$bridge" >> "$log" 2>&1
status=$?
if [ "$status" -ne 0 ]; then
    why="$(tail -n +"$((start + 2))" "$log" | grep -v '^[[:space:]]*$' | tail -n 3)"
    if [ $((SECONDS - began)) -lt 20 ]; then what="did not start"; else what="closed unexpectedly"; fi
    notify-send -a "Pindad UGV - UAV" -i dialog-warning "$title $what" "${why:-See $log}" 2>/dev/null || true
fi
exit "$status"
