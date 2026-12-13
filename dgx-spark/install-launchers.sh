#!/usr/bin/env bash
# Desktop icons for the ground station: one per drone, "Drone 1 · ESP32-P4" and "Drone 2 · Teensy", and
# "Drone swarm · 1 + 2" for both drones together (the two ESP32-P4 boards, ./run-gui.sh --swarm).
# They go into the app grid (search "drone") and onto the desktop. A double-click opens the window, like
# ./run-gui.sh --esp32p4 or --teensy; its messages go to ~/.cache/pindad-gcs/.
#
#   ./install-launchers.sh            add the icons (again after moving this folder: they hold its path)
#   ./install-launchers.sh --remove   take them away
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
apps="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
desktop="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
if [ -z "$desktop" ] || [ "$desktop" = "$HOME" ]; then
    desktop="$HOME/Desktop"
fi
if [ -z "${DBUS_SESSION_BUS_ADDRESS:-}" ] && [ -S "/run/user/$(id -u)/bus" ]; then
    export DBUS_SESSION_BUS_ADDRESS="unix:path=/run/user/$(id -u)/bus"  # gio needs the desktop's bus (SSH has none)
fi
ids=(pindad-drone1-esp32p4 pindad-drone2-teensy pindad-drone-swarm)

if [ "${1:-}" = "--remove" ]; then
    for id in "${ids[@]}"; do
        rm -f "$apps/$id.desktop" "$desktop/$id.desktop"
    done
    echo "Desktop icons removed."
    exit 0
fi

entry() {  # bridge-arg name board address icon
    cat <<EOF
[Desktop Entry]
Type=Application
Name=$2
GenericName=Pindad UGV - UAV ground station
Comment=Ground-station window for this drone, through the $3 bridge at $4
Exec="$here/launchers/launch.sh" $1
Icon=$here/launchers/$5
Terminal=false
StartupNotify=false
Categories=Utility;
Keywords=drone;pindad;uav;ground station;
EOF
}

mkdir -p "$apps"
chmod +x "$here/run-gui.sh" "$here/launchers/launch.sh"
entry esp32p4 "Drone 1 · ESP32-P4" "ESP32-P4" 192.168.50.2 drone1-esp32p4.png > "$apps/pindad-drone1-esp32p4.desktop"
entry teensy "Drone 2 · Teensy" "Teensy 4.1" 192.168.50.3 drone2-teensy.png > "$apps/pindad-drone2-teensy.desktop"
entry swarm "Drone swarm · 1 + 2" "two ESP32-P4" "192.168.50.2 and .4" drone-swarm.png > "$apps/pindad-drone-swarm.desktop"
for id in "${ids[@]}"; do
    chmod +x "$apps/$id.desktop"
    if [ -d "$desktop" ]; then
        cp "$apps/$id.desktop" "$desktop/$id.desktop"
        chmod +x "$desktop/$id.desktop"
        gio set "$desktop/$id.desktop" metadata::trusted true 2>/dev/null || true  # GNOME: allowed to launch
    fi
done
if command -v update-desktop-database > /dev/null; then
    update-desktop-database "$apps" 2>/dev/null || true
fi
echo "Added \"Drone 1 · ESP32-P4\", \"Drone 2 · Teensy\" and \"Drone swarm · 1 + 2\" to the app grid and to $desktop."
